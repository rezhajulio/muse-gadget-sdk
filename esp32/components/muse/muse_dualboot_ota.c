/*
 * Copyright (c) 2026 Rezha Julio
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "muse_dualboot_ota.h"

#if CONFIG_MUSE_STICKY_SD

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>

#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "psa/crypto.h"
#include "muse_board.h"
#include "muse_dualboot.h"
#include "muse_state.h"

static const char *TAG = "muse_dbota";

#ifndef MUSE_BUILD_COMMIT
#define MUSE_BUILD_COMMIT "unknown"
#endif
#ifndef MUSE_BUILD_DATE
#define MUSE_BUILD_DATE "unknown"
#endif
const char *muse_build_commit(void) { return MUSE_BUILD_COMMIT; }
const char *muse_build_date(void) { return MUSE_BUILD_DATE; }

#define OTA_DIR "/sdcard/.dualboot-ota"
#define MANIFEST_PATH OTA_DIR "/manifest.json"
#define MANIFEST_TMP_PATH OTA_DIR "/manifest.json.tmp"
#define MANIFEST_MAX 16384
#define CHUNK 4096

typedef struct {
    int schema;
    char project[32];
    char asset[97];
    char commit[65];
    char commit_short[16];
    char built_at[32];
    char slot[16];
    char min_table[16];
    char state[16];
    char sha256[65];
    char reason[128];
    uint32_t size;
    int attempts;
} manifest_t;

static muse_dbota_status_t s_status = {.state = MUSE_DBOTA_NONE};
static SemaphoreHandle_t s_lock;
static bool s_screen_open;
static bool s_screen_ref;   /* screen's SD mount reference is held */
static bool s_worker;       /* check or apply worker running */
static uint32_t s_check_gen;        /* increments per screen-enter check */
static uint32_t s_check_timed_out;  /* generation the watchdog gave up on */

static void lock(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
}
static void unlock(void)
{
    if (s_lock) xSemaphoreGive(s_lock);
}

static void set_status(muse_dbota_state_t state, const char *message)
{
    lock();
    s_status.state = state;
    if (message) strlcpy(s_status.message, message, sizeof(s_status.message));
    unlock();
}

static void set_progress(int pct)
{
    lock();
    s_status.progress_pct = pct;
    unlock();
}

void muse_dualboot_ota_status(muse_dbota_status_t *out)
{
    if (!out) return;
    lock();
    *out = s_status;
    unlock();
}

bool muse_dualboot_ota_busy(void)
{
    lock();
    /* A timed-out check no longer blocks switching away: it writes
     * nothing, and leaving is the user's escape hatch. An apply in
     * progress (state BUSY) always blocks. */
    bool busy = s_worker && !(s_check_timed_out == s_check_gen &&
                              s_status.state == MUSE_DBOTA_UNAVAILABLE);
    unlock();
    return busy;
}

/* The SD card shares the panel's SPI bus. Panel refreshes and SD
 * traffic running concurrently garble the panel and wedge the UI on
 * hardware, so SD work runs with the display paused (pause waits for
 * any in-flight refresh to finish). The screen keeps showing the last
 * frame; unpausing redraws with a full refresh. */
static void display_pause_for_sd(void)
{
    if (muse_board->display_pause) muse_board->display_pause(true);
}
static void display_resume(void)
{
    if (muse_board->display_pause) muse_board->display_pause(false);
}

/* ─── Manifest ──────────────────────────────────────────────────────────── */

static bool json_str(const cJSON *root, const char *key, char *dst, size_t cap)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!cJSON_IsString(v) || !v->valuestring || strlen(v->valuestring) >= cap) return false;
    strlcpy(dst, v->valuestring, cap);
    return true;
}

/* Read + parse the manifest. Read-only: never modifies the card. */
static bool read_manifest(manifest_t *m)
{
    memset(m, 0, sizeof(*m));
    FILE *f = fopen(MANIFEST_PATH, "rb");
    if (!f) return false;
    char *buf = malloc(MANIFEST_MAX + 1);
    if (!buf) {
        fclose(f);
        return false;
    }
    size_t n = fread(buf, 1, MANIFEST_MAX + 1, f);
    fclose(f);
    bool ok = false;
    cJSON *root = NULL;
    if (n > 0 && n <= MANIFEST_MAX) {
        buf[n] = 0;
        root = cJSON_Parse(buf);
    }
    free(buf);
    if (!root) return false;
    const cJSON *schema = cJSON_GetObjectItemCaseSensitive(root, "schema");
    const cJSON *size = cJSON_GetObjectItemCaseSensitive(root, "size");
    const cJSON *attempts = cJSON_GetObjectItemCaseSensitive(root, "attempts");
    m->schema = cJSON_IsNumber(schema) ? schema->valueint : 0;
    m->size = cJSON_IsNumber(size) && size->valuedouble > 0 ? (uint32_t)size->valuedouble : 0;
    m->attempts = cJSON_IsNumber(attempts) ? attempts->valueint : 0;
    ok = m->schema == 1 && m->size > 0 &&
         json_str(root, "project", m->project, sizeof(m->project)) &&
         json_str(root, "asset", m->asset, sizeof(m->asset)) &&
         json_str(root, "slot", m->slot, sizeof(m->slot)) &&
         json_str(root, "min_table", m->min_table, sizeof(m->min_table)) &&
         json_str(root, "state", m->state, sizeof(m->state)) &&
         json_str(root, "sha256", m->sha256, sizeof(m->sha256)) &&
         strlen(m->sha256) == 64 &&
         muse_dualboot_ota_asset_name_ok(m->asset);
    /* Display-only fields: absence is not a refusal by itself. */
    json_str(root, "commit", m->commit, sizeof(m->commit));
    json_str(root, "short", m->commit_short, sizeof(m->commit_short));
    json_str(root, "built_at", m->built_at, sizeof(m->built_at));
    json_str(root, "reason", m->reason, sizeof(m->reason));
    if (!m->commit_short[0] && m->commit[0]) {
        strlcpy(m->commit_short, m->commit, sizeof(m->commit_short));
    }
    cJSON_Delete(root);
    return ok;
}

/* Persist state/attempts/reason, preserving every other manifest field.
 * Writes only manifest.json.tmp + manifest.json inside .dualboot-ota/;
 * FAT rename cannot replace, so the old manifest is unlinked between
 * fsync of the temp and the rename. A power cut in that window loses
 * the manifest (safe: no update is acted on without one; re-stage). */
static bool write_manifest_state(const char *state, int attempts, const char *reason)
{
    FILE *f = fopen(MANIFEST_PATH, "rb");
    if (!f) return false;
    char *buf = malloc(MANIFEST_MAX + 1);
    if (!buf) {
        fclose(f);
        return false;
    }
    size_t n = fread(buf, 1, MANIFEST_MAX + 1, f);
    fclose(f);
    cJSON *root = NULL;
    if (n > 0 && n <= MANIFEST_MAX) {
        buf[n] = 0;
        root = cJSON_Parse(buf);
    }
    free(buf);
    if (!root) return false;
    cJSON_ReplaceItemInObjectCaseSensitive(root, "state", cJSON_CreateString(state));
    if (cJSON_GetObjectItemCaseSensitive(root, "attempts")) {
        cJSON_ReplaceItemInObjectCaseSensitive(root, "attempts", cJSON_CreateNumber(attempts));
    } else {
        cJSON_AddNumberToObject(root, "attempts", attempts);
    }
    if (reason) {
        if (cJSON_GetObjectItemCaseSensitive(root, "reason")) {
            cJSON_ReplaceItemInObjectCaseSensitive(root, "reason", cJSON_CreateString(reason));
        } else {
            cJSON_AddStringToObject(root, "reason", reason);
        }
    } else {
        cJSON_DeleteItemFromObjectCaseSensitive(root, "reason");
    }
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!out) return false;
    bool ok = false;
    f = fopen(MANIFEST_TMP_PATH, "wb");
    if (f) {
        size_t len = strlen(out);
        ok = fwrite(out, 1, len, f) == len && fflush(f) == 0 && fsync(fileno(f)) == 0;
        fclose(f);
    }
    free(out);
    if (!ok) return false;
    unlink(MANIFEST_PATH);
    return rename(MANIFEST_TMP_PATH, MANIFEST_PATH) == 0;
}

/* ─── Staged file verification ──────────────────────────────────────────── */

static uint8_t s_chunk[CHUNK];   /* internal BSS: safe across flash writes */

/* Streaming SHA-256 via PSA (IDF 6 exposes no mbedtls/sha256.h here). */
typedef struct {
    psa_hash_operation_t op;
    bool ok;
} sha256_stream_t;

static void sha256_begin(sha256_stream_t *s)
{
    s->op = (psa_hash_operation_t)PSA_HASH_OPERATION_INIT;
    s->ok = psa_crypto_init() == PSA_SUCCESS &&
            psa_hash_setup(&s->op, PSA_ALG_SHA_256) == PSA_SUCCESS;
}
static void sha256_add(sha256_stream_t *s, const uint8_t *data, size_t len)
{
    if (s->ok) s->ok = psa_hash_update(&s->op, data, len) == PSA_SUCCESS;
}
static bool sha256_done(sha256_stream_t *s, uint8_t digest[32])
{
    size_t got = 0;
    bool ok = s->ok && psa_hash_finish(&s->op, digest, 32, &got) == PSA_SUCCESS && got == 32;
    if (!ok) psa_hash_abort(&s->op);
    return ok;
}

static bool sha256_file(const char *path, uint32_t expect_size, char hex_out[65],
                        int progress_lo, int progress_hi)
{
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    sha256_stream_t ctx;
    sha256_begin(&ctx);
    uint32_t done = 0;
    size_t n;
    bool ok = true;
    while ((n = fread(s_chunk, 1, sizeof(s_chunk), f)) > 0) {
        sha256_add(&ctx, s_chunk, n);
        done += (uint32_t)n;
        if (done > expect_size) { ok = false; break; }
        if (progress_hi > progress_lo && expect_size) {
            set_progress(progress_lo +
                         (int)((uint64_t)(progress_hi - progress_lo) * done / expect_size));
        }
    }
    if (ferror(f)) ok = false;
    fclose(f);
    uint8_t digest[32];
    if (!sha256_done(&ctx, digest)) ok = false;
    if (!ok || done != expect_size) return false;
    static const char hex[] = "0123456789abcdef";
    for (int i = 0; i < 32; i++) {
        hex_out[i * 2] = hex[digest[i] >> 4];
        hex_out[i * 2 + 1] = hex[digest[i] & 0xf];
    }
    hex_out[64] = 0;
    return true;
}

/* Image header + descriptor project from the staged file's first bytes:
 * magic 0xE9, chip_id at 12, descriptor magic at 0x20, project_name at
 * 0x20+48. Read-only. */
static bool image_header(const char *path, uint16_t *chip_id, char *project, size_t cap)
{
    uint8_t head[0x70];
    FILE *f = fopen(path, "rb");
    if (!f) return false;
    size_t n = fread(head, 1, sizeof(head), f);
    fclose(f);
    if (n != sizeof(head) || head[0] != 0xE9) return false;
    uint32_t desc_magic;
    memcpy(&desc_magic, head + 0x20, sizeof(desc_magic));
    if (desc_magic != 0xABCD5432u) return false;
    memcpy(chip_id, head + 12, sizeof(*chip_id));
    if (!memchr(head + 0x50, 0, 32)) return false;
    strlcpy(project, (const char *)head + 0x50, cap);
    return project[0] != 0;
}

static void staged_path(const manifest_t *m, char *dst, size_t cap)
{
    snprintf(dst, cap, OTA_DIR "/%s", m->asset);
}

/* Is this manifest a staged update for the neighbour slot (not for us,
 * not already finished)? Fills the display status either way. */
static bool classify(const manifest_t *m, const esp_partition_t *foreign,
                     const char *slot_project)
{
    lock();
    strlcpy(s_status.project, m->project, sizeof(s_status.project));
    strlcpy(s_status.commit_short, m->commit_short, sizeof(s_status.commit_short));
    strlcpy(s_status.built_at, m->built_at, sizeof(s_status.built_at));
    s_status.size = m->size;
    s_status.attempts = m->attempts;
    unlock();
    if (!foreign || strcmp(m->project, slot_project) != 0 ||
        strcmp(m->slot, foreign->label) != 0) {
        set_status(MUSE_DBOTA_NONE, "No staged update for the other firmware.");
        return false;
    }
    if (strcmp(m->state, "written") == 0) {
        set_status(MUSE_DBOTA_WRITTEN, "Update written. Switch firmware to finish.");
        return false;
    }
    if (strcmp(m->state, "failed") == 0) {
        char msg[160];
        snprintf(msg, sizeof(msg), "Staged update failed: %s",
                 m->reason[0] ? m->reason : "unknown reason");
        set_status(MUSE_DBOTA_FAILED, msg);
        return false;
    }
    if (strcmp(m->state, "staged") != 0 && strcmp(m->state, "writing") != 0) {
        set_status(MUSE_DBOTA_NONE, "No staged update for the other firmware.");
        return false;
    }
    return true;
}

/* ─── Check (screen enter) ──────────────────────────────────────────────── */

/* The check must never wedge the screen: if SD mount/read has not
 * finished in 20 s, say so, resume the display, and let the worker
 * finish (or hang) in the background without overwriting the status.
 * The staged update is untouched either way; backing out and
 * re-entering retries. Touch/back stay live throughout (display pause
 * only suppresses panel presents). */
#define CHECK_TIMEOUT_US (20 * 1000000)
static void check_watchdog(void *arg)
{
    (void)arg;
    lock();
    uint32_t gen = s_check_gen;
    bool stale = s_worker && s_check_timed_out != gen && s_status.state == MUSE_DBOTA_CHECKING;
    if (stale) s_check_timed_out = gen;
    unlock();
    if (!stale) return;
    ESP_LOGW(TAG, "SD check gen %lu timed out after 20 s; resuming display, "
                  "staged update untouched", (unsigned long)gen);
    set_status(MUSE_DBOTA_UNAVAILABLE,
               "SD check timed out. Staged update untouched; back out and reopen "
               "to retry, or switch firmware / restart if it persists.");
    display_resume();
}

static void check_worker(void *arg)
{
    uint32_t gen = (uint32_t)(uintptr_t)arg;
    int64_t t0 = esp_timer_get_time();
    vTaskDelay(pdMS_TO_TICKS(400));   /* let "Checking..." draw first */
    ESP_LOGI(TAG, "SD check gen %lu: pausing display", (unsigned long)gen);
    display_pause_for_sd();
    ESP_LOGI(TAG, "SD check gen %lu: mounting SD", (unsigned long)gen);
    esp_err_t mount_err = muse_board->sd_mount ? muse_board->sd_mount() : ESP_ERR_NOT_SUPPORTED;
    bool mounted = mount_err == ESP_OK;
    ESP_LOGI(TAG, "SD check gen %lu: mount %s at %d ms", (unsigned long)gen,
             mounted ? "ok" : esp_err_to_name(mount_err),
             (int)((esp_timer_get_time() - t0) / 1000));
    if (!mounted) {
        /* Surface the real failure, not "no card": the card answered on
         * hardware (R1 to the SDIO probe) and the mount still failed. */
        char msg[160];
        snprintf(msg, sizeof(msg),
                 "SD mount failed (%s). Staged update untouched; back out and "
                 "reopen to retry.", esp_err_to_name(mount_err));
        set_status(MUSE_DBOTA_UNAVAILABLE, msg);
    } else {
        manifest_t m;
        char slot_project[32] = "";
        const esp_partition_t *foreign =
            muse_dualboot_foreign_slot(slot_project, sizeof(slot_project));
        if (!read_manifest(&m)) {
            set_status(MUSE_DBOTA_UNAVAILABLE, "No staged update on the SD card.");
        } else if (classify(&m, foreign, slot_project)) {
            /* Plausibility for the prompt only (size + header project);
             * the full SHA-256 re-verify runs after confirmation,
             * before any erase. Nothing on the card is modified here. */
            char path[160];
            staged_path(&m, path, sizeof(path));
            struct stat st;
            uint16_t chip = 0;
            char image_project[32] = "";
            if (stat(path, &st) != 0 || (uint32_t)st.st_size != m.size ||
                !image_header(path, &chip, image_project, sizeof(image_project)) ||
                strcmp(image_project, m.project) != 0) {
                set_status(MUSE_DBOTA_FAILED,
                           "Staged update does not match its manifest; not applying.");
            } else {
                char msg[160];
                snprintf(msg, sizeof(msg),
                         "Staged %s update %s (%s, %lu bytes) is ready to apply.",
                         m.project, m.commit_short[0] ? m.commit_short : "?",
                         m.built_at[0] ? m.built_at : "unknown date",
                         (unsigned long)m.size);
                set_status(MUSE_DBOTA_STAGED, msg);
            }
        }
        /* Hand the mount to the screen, or release it if already closed. */
        lock();
        if (s_screen_open) {
            s_screen_ref = true;
            mounted = false;   /* screen owns the reference now */
        }
        unlock();
        if (mounted && muse_board->sd_unmount) muse_board->sd_unmount();
    }
    display_resume();
    lock();
    s_worker = false;
    unlock();
    ESP_LOGI(TAG, "SD check gen %lu done in %d ms, state %d", (unsigned long)gen,
             (int)((esp_timer_get_time() - t0) / 1000), (int)s_status.state);
    vTaskDelete(NULL);
}

void muse_dualboot_ota_screen_enter(void)
{
    lock();
    if (s_screen_open) {
        unlock();
        return;
    }
    s_screen_open = true;
    bool spawn = !s_worker;
    uint32_t gen = s_check_gen;
    if (spawn) {
        s_worker = true;
        gen = ++s_check_gen;
    }
    unlock();
    ESP_LOGI(TAG, "update screen: Muse %s built %s; checking SD for a staged update",
             muse_build_commit(), muse_build_date());
    if (spawn) {
        set_status(MUSE_DBOTA_CHECKING, "Checking SD card for a staged update...");
        static esp_timer_handle_t watchdog;
        if (!watchdog) {
            const esp_timer_create_args_t wargs = {
                .callback = check_watchdog,
                .name = "dbota_wdog",
            };
            esp_timer_create(&wargs, &watchdog);
        }
        if (watchdog) {
            /* The callback reads the generation from s_check_gen state,
             * not its arg, so one reused timer serves every check. */
            esp_timer_stop(watchdog);
            esp_timer_start_once(watchdog, CHECK_TIMEOUT_US);
        }
        if (xTaskCreate(check_worker, "dbota_check", 12288, (void *)(uintptr_t)gen, 4, NULL) != pdPASS) {
            lock();
            s_worker = false;
            unlock();
            set_status(MUSE_DBOTA_UNAVAILABLE, "Could not check the SD card.");
        }
    }
}

void muse_dualboot_ota_screen_exit(void)
{
    lock();
    s_screen_open = false;
    bool release = s_screen_ref;
    s_screen_ref = false;
    unlock();
    /* Refcounted at the board: a running writer keeps the card mounted
     * until it finishes, then the rail powers down. */
    if (release && muse_board->sd_unmount) muse_board->sd_unmount();
}

/* ─── Apply (confirmed) ─────────────────────────────────────────────────── */

static bool readback_matches(const esp_partition_t *part, uint32_t size, const char *sha_hex)
{
    sha256_stream_t ctx;
    sha256_begin(&ctx);
    uint32_t done = 0;
    bool ok = true;
    while (done < size) {
        size_t want = size - done < sizeof(s_chunk) ? size - done : sizeof(s_chunk);
        if (esp_partition_read(part, done, s_chunk, want) != ESP_OK) { ok = false; break; }
        sha256_add(&ctx, s_chunk, want);
        done += (uint32_t)want;
        set_progress(90 + (int)(10ull * done / size));
    }
    uint8_t digest[32];
    if (!sha256_done(&ctx, digest)) ok = false;
    if (!ok) return false;
    char hex[65];
    static const char digits[] = "0123456789abcdef";
    for (int i = 0; i < 32; i++) {
        hex[i * 2] = digits[digest[i] >> 4];
        hex[i * 2 + 1] = digits[digest[i] & 0xf];
    }
    hex[64] = 0;
    return strcasecmp(hex, sha_hex) == 0;
}

static void fail_apply(const char *reason, int attempts)
{
    ESP_LOGW(TAG, "staged update not applied: %s", reason);
    write_manifest_state("failed", attempts, reason);
    char msg[160];
    snprintf(msg, sizeof(msg), "Not applied: %s. Nothing was erased.", reason);
    /* Pre-erase refusals only; post-erase failures word their own message. */
    set_status(MUSE_DBOTA_FAILED, msg);
}

static void apply_worker(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(600));   /* let the busy note draw first */
    ESP_LOGI(TAG, "apply: pausing display, mounting SD");
    display_pause_for_sd();
    esp_err_t mount_err = muse_board->sd_mount ? muse_board->sd_mount() : ESP_ERR_NOT_SUPPORTED;
    bool mounted = mount_err == ESP_OK;
    ESP_LOGI(TAG, "apply: mount %s", mounted ? "ok" : esp_err_to_name(mount_err));
    if (!mounted) {
        char msg[160];
        snprintf(msg, sizeof(msg), "SD mount failed (%s); nothing was erased.",
                 esp_err_to_name(mount_err));
        set_status(MUSE_DBOTA_UNAVAILABLE, msg);
        goto done;
    }
    {
        manifest_t m;
        char slot_project[32] = "";
        const esp_partition_t *foreign =
            muse_dualboot_foreign_slot(slot_project, sizeof(slot_project));
        const esp_partition_t *running = esp_ota_get_running_partition();
        if (!foreign || !running || !read_manifest(&m) ||
            !classify(&m, foreign, slot_project)) {
            set_status(MUSE_DBOTA_FAILED, "Staged update changed; reopen this screen.");
            goto unmount;
        }
        char path[160];
        staged_path(&m, path, sizeof(path));

        /* Re-verify everything before any erase: size, SHA-256, header. */
        set_status(MUSE_DBOTA_BUSY, "Verifying staged update...");
        set_progress(0);
        struct stat st;
        bool size_ok = stat(path, &st) == 0 && (uint32_t)st.st_size == m.size;
        char file_sha[65] = "";
        bool sha_ok = size_ok && sha256_file(path, m.size, file_sha, 0, 30) &&
                      strcasecmp(file_sha, m.sha256) == 0;
        uint16_t chip = 0;
        char image_project[32] = "";
        bool header_ok = image_header(path, &chip, image_project, sizeof(image_project));
        muse_power_t power = muse_state_power();
        muse_dualboot_staged_check_t check = {
            .state = m.state,
            .attempts = m.attempts,
            .manifest_project = m.project,
            .image_project = header_ok ? image_project : "",
            .slot_project = slot_project,
            .running_project = esp_app_get_description()->project_name,
            .manifest_slot = m.slot,
            .target_label = foreign->label,
            .running_label = running->label,
            .chip_id = chip,
            .image_size = m.size,
            .slot_size = foreign->size,
            .min_table = m.min_table,
            .live_table_v3 = muse_dualboot_live_table_v3(),
            .size_matches = size_ok,
            .sha256_matches = sha_ok,
            .battery_pct = power.battery_pct,
            .usb_power = power.usb,
        };
        const char *reason = NULL;
        if (!muse_dualboot_staged_update_allowed(&check, &reason)) {
            bool battery = reason && strstr(reason, "battery") != NULL;
            if (battery) {
                /* Not a failure: stay staged, retry once plugged in. */
                char msg[160];
                snprintf(msg, sizeof(msg),
                         "Battery below 30%%. Plug in USB, then apply again. "
                         "Staged %s update %s is untouched.",
                         m.project, m.commit_short);
                set_status(MUSE_DBOTA_STAGED, msg);
            } else {
                fail_apply(reason ? reason : "verification failed", m.attempts);
            }
            goto unmount;
        }

        /* Write the neighbour slot only, at most twice in total across
         * boots (attempts persisted before each erase). otadata is not
         * touched: Muse stays the boot target until the user switches
         * back after a verified write. */
        bool written = false;
        const char *write_reason = "write failed";
        while (m.attempts < MUSE_DUALBOOT_OTA_MAX_ATTEMPTS && !written) {
            power = muse_state_power();
            if (!muse_dualboot_ota_battery_ok(power.battery_pct, power.usb)) {
                write_reason = "battery below 30%; plug in USB and retry";
                break;
            }
            m.attempts++;
            if (!write_manifest_state("writing", m.attempts, NULL)) {
                write_reason = "could not update the manifest on SD";
                m.attempts--;
                break;
            }
            lock();
            s_status.attempts = m.attempts;
            unlock();
            set_status(MUSE_DBOTA_BUSY, "Writing the other firmware slot. Do not power off.");
            set_progress(30);
            esp_ota_handle_t handle = 0;
            esp_err_t err = esp_ota_begin(foreign, m.size, &handle);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "esp_ota_begin('%s'): %s", foreign->label, esp_err_to_name(err));
                write_reason = "could not start writing the slot";
                continue;
            }
            FILE *f = fopen(path, "rb");
            uint32_t done = 0;
            bool io_ok = f != NULL;
            while (io_ok && done < m.size) {
                size_t want = m.size - done < sizeof(s_chunk) ? m.size - done : sizeof(s_chunk);
                size_t n = fread(s_chunk, 1, want, f);
                if (n == 0 || esp_ota_write(handle, s_chunk, n) != ESP_OK) {
                    io_ok = false;
                    break;
                }
                done += (uint32_t)n;
                set_progress(30 + (int)(60ull * done / m.size));
            }
            if (f) fclose(f);
            if (!io_ok || done != m.size) {
                esp_ota_abort(handle);
                write_reason = "SD read or flash write failed";
                continue;
            }
            err = esp_ota_end(handle);   /* verifies the image in flash */
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "esp_ota_end: %s", esp_err_to_name(err));
                write_reason = "written image failed verification";
                continue;
            }
            set_status(MUSE_DBOTA_BUSY, "Verifying the written slot...");
            set_progress(90);
            if (!readback_matches(foreign, m.size, m.sha256)) {
                write_reason = "readback SHA-256 mismatch";
                continue;
            }
            written = true;
        }
        if (!written) {
            /* The neighbour slot may be partly written; Muse is intact
             * and still boots. The staged file is kept for a retry or
             * manual USB flash. */
            write_manifest_state("failed", m.attempts, write_reason);
            char msg[160];
            snprintf(msg, sizeof(msg),
                     "Update failed: %s. Muse is unaffected; the staged file is "
                     "kept on SD. Retry or flash manually via USB.", write_reason);
            set_status(MUSE_DBOTA_FAILED, msg);
            goto unmount;
        }
        if (!write_manifest_state("written", m.attempts, NULL)) {
            ESP_LOGW(TAG, "slot written+verified but manifest state update failed");
        }
        set_progress(100);
        char msg[160];
        snprintf(msg, sizeof(msg),
                 "%s update %s written and verified. Switch firmware to finish; "
                 "your books, settings and pairing were not touched.",
                 m.project, m.commit_short);
        set_status(MUSE_DBOTA_WRITTEN, msg);
        ESP_LOGI(TAG, "staged %s %s written to '%s' and readback-verified",
                 m.project, m.commit, foreign->label);
    }
unmount:
    if (muse_board->sd_unmount) muse_board->sd_unmount();
done:
    display_resume();
    lock();
    s_worker = false;
    unlock();
    vTaskDelete(NULL);
}

bool muse_dualboot_ota_apply(void)
{
    lock();
    bool ok = !s_worker && s_status.state == MUSE_DBOTA_STAGED;
    if (ok) s_worker = true;
    unlock();
    if (!ok) return false;
    set_status(MUSE_DBOTA_BUSY, "Verifying staged update...");
    set_progress(0);
    if (xTaskCreate(apply_worker, "dbota_apply", 12288, NULL, 4, NULL) != pdPASS) {
        lock();
        s_worker = false;
        unlock();
        set_status(MUSE_DBOTA_FAILED, "Could not start the update.");
        return false;
    }
    return true;
}

#endif /* CONFIG_MUSE_STICKY_SD */
