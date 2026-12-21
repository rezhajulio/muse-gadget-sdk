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

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "cJSON.h"
#include "esp_app_desc.h"
#include "muse_ed25519.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "psa/crypto.h"
#include "muse_board.h"
#include "muse_exfat.h"
#include "nvs.h"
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
    char repo[64];
    char branch[32];
    char asset[97];
    char commit[65];
    char commit_short[16];
    char built_at[32];
    char slot[16];
    char min_table[16];
    char state[16];
    char sha256[65];
    char signature[128];   /* base64 Ed25519, empty when unsigned */
    char staged_at[32];
    char reason[128];
    uint32_t size;
    int attempts;
} manifest_t;

/* Ed25519 public key for manifest signatures, shared with
 * CrossPlay. The private seed lives only in CI secrets. */
static const uint8_t OTA_PUBKEY[32] = {
    0x9b, 0x70, 0xc7, 0xca, 0x3a, 0x3b, 0x31, 0x92,
    0x7e, 0x77, 0x26, 0xc6, 0x7e, 0x7a, 0x10, 0xc6,
    0x3e, 0x67, 0xf4, 0x1a, 0xf8, 0x7b, 0x3e, 0xd5,
    0x16, 0xe7, 0xc5, 0x67, 0x06, 0xdf, 0x47, 0x10,
};

/* A manifest for this project was staged by CrossPlay (which now
 * downloads Muse updates); Muse never downloads or stages its own. */
#define MUSE_PROJECT "muse-gadget"

static muse_dbota_status_t s_status = {.state = MUSE_DBOTA_NONE};
static SemaphoreHandle_t s_lock;
static bool s_screen_open;
static bool s_screen_ref;   /* screen's SD mount reference is held */
static bool s_worker;       /* check or apply worker running */
static uint32_t s_check_gen;        /* increments per screen-enter check */
static uint32_t s_check_timed_out;  /* generation the watchdog gave up on */
static bool s_exfat;                /* staged files read via muse_exfat (read-only) */
static muse_dbota_muse_status_t s_muse_status = {.state = MUSE_DBOTA_MUSE_NONE};
static bool s_discardable;          /* FAT staged/failed manifest present */
static muse_exfat_t s_fs;
static muse_exfat_file_t s_ota_dir;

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

/* ─── Staged source: FAT via VFS, or exFAT read-only ─────────────────────
 * IDF FatFs cannot mount exFAT (FF_FS_EXFAT=0), so on SDXC cards the
 * board hands us the raw card and muse_exfat reads .dualboot-ota/.
 * That path never writes the card: state/attempts/reason persist in
 * muse_nvs keyed by the staged image SHA-256 instead of the manifest. */

static bool exfat_read(void *ctx, uint64_t lba, uint32_t count, uint8_t *dst)
{
    (void)ctx;
    return muse_board->sd_read_sectors &&
           muse_board->sd_read_sectors(lba, count, dst) == ESP_OK;
}

/* After sd_mount: decide which source the staged files come from.
 * False only when the raw card is not readable exFAT either. */
static bool open_source(void)
{
    s_exfat = false;
    if (!muse_board->sd_raw_ready || !muse_board->sd_raw_ready()) {
        return true;
    }
    if (!muse_exfat_open(&s_fs, exfat_read, NULL)) {
        ESP_LOGW(TAG, "raw card is not exFAT; staged update unreadable");
        return false;
    }
    if (!muse_exfat_find(&s_fs, s_fs.root_cluster, ".dualboot-ota", &s_ota_dir) ||
        !s_ota_dir.is_dir) {
        ESP_LOGI(TAG, "exFAT card: no .dualboot-ota directory");
        /* Still a readable source: read_manifest reports none staged. */
        memset(&s_ota_dir, 0, sizeof(s_ota_dir));
    }
    s_exfat = true;
    ESP_LOGI(TAG, "staged source: exFAT read-only");
    return true;
}

static void nvs_key(const char *sha256, char *dst, size_t cap)
{
    snprintf(dst, cap, "%.15s", sha256);
}

/* Overlay muse_nvs state (exFAT path) onto a parsed manifest. */
static void nvs_state_overlay(manifest_t *m)
{
    if (!s_exfat) return;
    char key[16], val[192];
    nvs_key(m->sha256, key, sizeof(key));
    nvs_handle_t h;
    if (nvs_open("dbota", NVS_READONLY, &h) != ESP_OK) return;
    size_t n = sizeof(val);
    esp_err_t err = nvs_get_str(h, key, val, &n);
    nvs_close(h);
    if (err != ESP_OK) return;
    char *bar1 = strchr(val, '|');
    if (!bar1) return;
    *bar1 = 0;
    char *bar2 = strchr(bar1 + 1, '|');
    if (!bar2) return;
    *bar2 = 0;
    strlcpy(m->state, val, sizeof(m->state));
    m->attempts = atoi(bar1 + 1);
    strlcpy(m->reason, bar2 + 1, sizeof(m->reason));
}

static bool nvs_state_write(const manifest_t *m, const char *state, int attempts,
                            const char *reason)
{
    char key[16], val[192];
    nvs_key(m->sha256, key, sizeof(key));
    snprintf(val, sizeof(val), "%s|%d|%s", state, attempts, reason ? reason : "");
    nvs_handle_t h;
    if (nvs_open("dbota", NVS_READWRITE, &h) != ESP_OK) return false;
    esp_err_t err = nvs_set_str(h, key, val);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err == ESP_OK;
}

/* ─── Manifest ──────────────────────────────────────────────────────────── */

static bool json_str(const cJSON *root, const char *key, char *dst, size_t cap)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!cJSON_IsString(v) || !v->valuestring || strlen(v->valuestring) >= cap) return false;
    strlcpy(dst, v->valuestring, cap);
    return true;
}

/* Parse a staged manifest from memory (state is required: only
 * manifests staged on SD by CrossPlay are read here). */
static bool parse_manifest_buf(const char *buf, size_t n, manifest_t *m)
{
    memset(m, 0, sizeof(*m));
    if (n == 0 || n > MANIFEST_MAX) return false;
    char *copy = malloc(n + 1);
    if (!copy) return false;
    memcpy(copy, buf, n);
    copy[n] = 0;
    cJSON *root = cJSON_Parse(copy);
    free(copy);
    if (!root) return false;
    const cJSON *schema = cJSON_GetObjectItemCaseSensitive(root, "schema");
    const cJSON *size = cJSON_GetObjectItemCaseSensitive(root, "size");
    const cJSON *attempts = cJSON_GetObjectItemCaseSensitive(root, "attempts");
    m->schema = cJSON_IsNumber(schema) ? schema->valueint : 0;
    m->size = cJSON_IsNumber(size) && size->valuedouble > 0 ? (uint32_t)size->valuedouble : 0;
    m->attempts = cJSON_IsNumber(attempts) ? attempts->valueint : 0;
    bool ok = m->schema == 1 && m->size > 0 &&
              json_str(root, "project", m->project, sizeof(m->project)) &&
              json_str(root, "asset", m->asset, sizeof(m->asset)) &&
              json_str(root, "slot", m->slot, sizeof(m->slot)) &&
              json_str(root, "min_table", m->min_table, sizeof(m->min_table)) &&
              json_str(root, "sha256", m->sha256, sizeof(m->sha256)) &&
              strlen(m->sha256) == 64 &&
              muse_dualboot_ota_asset_name_ok(m->asset);
    ok = ok && json_str(root, "state", m->state, sizeof(m->state));
    json_str(root, "repo", m->repo, sizeof(m->repo));
    json_str(root, "branch", m->branch, sizeof(m->branch));
    json_str(root, "commit", m->commit, sizeof(m->commit));
    json_str(root, "short", m->commit_short, sizeof(m->commit_short));
    json_str(root, "built_at", m->built_at, sizeof(m->built_at));
    json_str(root, "reason", m->reason, sizeof(m->reason));
    json_str(root, "staged_at", m->staged_at, sizeof(m->staged_at));
    /* signature may be null (unsigned release) or a base64 string. */
    json_str(root, "signature", m->signature, sizeof(m->signature));
    if (!m->commit_short[0] && m->commit[0]) {
        strlcpy(m->commit_short, m->commit, sizeof(m->commit_short));
    }
    cJSON_Delete(root);
    return ok;
}

static void psa_sha512(void *ctx, const uint8_t *data, size_t len,
                       uint8_t out[64])
{
    (void)ctx;
    size_t got = 0;
    memset(out, 0, 64);
    if (psa_crypto_init() == PSA_SUCCESS) {
        psa_hash_compute(PSA_ALG_SHA_512, data, len, out, 64, &got);
    }
}

typedef enum { SIG_ABSENT, SIG_VALID, SIG_INVALID } sig_result_t;

/* Present-but-invalid signature refuses; absent allowed + logged. */
static sig_result_t verify_signature(const manifest_t *m)
{
    if (!m->signature[0]) {
        ESP_LOGW(TAG, "manifest for %s %s is unsigned; accepting "
                      "(signature not yet required)",
                 m->project, m->commit_short);
        return SIG_ABSENT;
    }
    muse_dbota_manifest_fields_t f = {
        .schema = m->schema, .project = m->project, .repo = m->repo,
        .branch = m->branch, .commit = m->commit, .short_ = m->commit_short,
        .built_at = m->built_at, .asset = m->asset, .size = m->size,
        .sha256 = m->sha256, .slot = m->slot, .min_table = m->min_table,
    };
    /* The canonical short is the manifest "short" field; when it was
     * absent we derived it from commit, which would not match a real
     * signature - correctly invalid. */
    char canonical[640];
    int n = muse_dbota_canonical(&f, canonical, sizeof(canonical));
    uint8_t sig[64];
    if (n < 0 || muse_dbota_b64_decode(m->signature, sig, sizeof(sig)) != 64) {
        ESP_LOGW(TAG, "manifest signature malformed; refusing");
        return SIG_INVALID;
    }
    bool ok = muse_ed25519_verify(OTA_PUBKEY, sig,
                                  (const uint8_t *)canonical, (size_t)n,
                                  psa_sha512, NULL);
    ESP_LOGI(TAG, "manifest signature %s for %s %s",
             ok ? "valid" : "INVALID", m->project, m->commit_short);
    return ok ? SIG_VALID : SIG_INVALID;
}

/* last_applied_commit in muse_nvs dbota: recorded on health
 * confirmation of a Muse update CrossPlay wrote. */
static void last_applied_set(const char *commit)
{
    if (!commit || !commit[0]) return;
    nvs_handle_t h;
    if (nvs_open("dbota", NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_str(h, "last_applied", commit) == ESP_OK) nvs_commit(h);
    nvs_close(h);
}

static void set_muse_status(muse_dbota_muse_state_t state, const char *message)
{
    lock();
    s_muse_status.state = state;
    if (message) strlcpy(s_muse_status.message, message,
                         sizeof(s_muse_status.message));
    unlock();
}

void muse_dualboot_ota_muse_status(muse_dbota_muse_status_t *out)
{
    if (!out) return;
    lock();
    *out = s_muse_status;
    unlock();
}

bool muse_dualboot_ota_discardable(void)
{
    lock();
    bool d = s_discardable && !s_worker;
    unlock();
    return d;
}

/* Read + parse the manifest. Read-only: never modifies the card. */
static bool read_manifest(manifest_t *m)
{
    memset(m, 0, sizeof(*m));
    char *buf = malloc(MANIFEST_MAX + 1);
    if (!buf) return false;
    size_t n = 0;
    if (s_exfat) {
        muse_exfat_file_t mf;
        if (!s_ota_dir.first_cluster ||
            !muse_exfat_find_in(&s_fs, &s_ota_dir, "manifest.json", &mf) ||
            mf.size > MANIFEST_MAX) {
            free(buf);
            return false;
        }
        int64_t got = muse_exfat_read_head(&s_fs, &mf, (uint8_t *)buf, MANIFEST_MAX + 1);
        if (got < 0) {
            free(buf);
            return false;
        }
        n = (size_t)got;
    } else {
        FILE *f = fopen(MANIFEST_PATH, "rb");
        if (!f) {
            free(buf);
            return false;
        }
        n = fread(buf, 1, MANIFEST_MAX + 1, f);
        fclose(f);
    }
    bool ok = parse_manifest_buf(buf, n, m);
    free(buf);
    if (ok) nvs_state_overlay(m);
    return ok;
}

/* Persist state/attempts/reason, preserving every other manifest field.
 * Writes only manifest.json.tmp + manifest.json inside .dualboot-ota/;
 * FAT rename cannot replace, so the old manifest is unlinked between
 * fsync of the temp and the rename. A power cut in that window loses
 * the manifest (safe: no update is acted on without one; re-stage). */
static bool write_manifest_state(const manifest_t *m, const char *state, int attempts,
                                 const char *reason)
{
    if (s_exfat) return nvs_state_write(m, state, attempts, reason);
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

static void staged_path(const manifest_t *m, char *dst, size_t cap)
{
    snprintf(dst, cap, OTA_DIR "/%s", m->asset);
}

static bool staged_asset(const manifest_t *m, muse_exfat_file_t *out)
{
    return s_exfat && s_ota_dir.first_cluster &&
           muse_exfat_find_in(&s_fs, &s_ota_dir, m->asset, out);
}

static bool staged_size(const manifest_t *m, uint32_t *size)
{
    if (s_exfat) {
        muse_exfat_file_t f;
        if (!staged_asset(m, &f) || f.size > UINT32_MAX) return false;
        *size = (uint32_t)f.size;
        return true;
    }
    char path[160];
    staged_path(m, path, sizeof(path));
    struct stat st;
    if (stat(path, &st) != 0) return false;
    *size = (uint32_t)st.st_size;
    return true;
}

/* Stream the staged .bin to a sink; false on any read error or if the
 * sink refuses. Exact byte count is the caller's check. */
static bool staged_stream(const manifest_t *m, muse_exfat_sink_fn sink, void *ctx)
{
    if (s_exfat) {
        muse_exfat_file_t f;
        if (!staged_asset(m, &f)) return false;
        return muse_exfat_stream(&s_fs, &f, s_chunk, sizeof(s_chunk), sink, ctx) ==
               (int64_t)f.size;
    }
    char path[160];
    staged_path(m, path, sizeof(path));
    FILE *fp = fopen(path, "rb");
    if (!fp) return false;
    size_t n;
    bool ok = true;
    while ((n = fread(s_chunk, 1, sizeof(s_chunk), fp)) > 0) {
        if (!sink(ctx, s_chunk, n)) { ok = false; break; }
    }
    if (ferror(fp)) ok = false;
    fclose(fp);
    return ok;
}

static int64_t staged_head(const manifest_t *m, uint8_t *dst, size_t cap)
{
    if (s_exfat) {
        muse_exfat_file_t f;
        if (!staged_asset(m, &f)) return -1;
        return muse_exfat_read_head(&s_fs, &f, dst, cap);
    }
    char path[160];
    staged_path(m, path, sizeof(path));
    FILE *fp = fopen(path, "rb");
    if (!fp) return -1;
    size_t n = fread(dst, 1, cap, fp);
    fclose(fp);
    return (int64_t)n;
}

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

typedef struct {
    sha256_stream_t *ctx;
    uint32_t done;
    uint32_t expect;
    int lo, hi;
} sha_sink_t;

static bool sha_sink(void *vctx, const uint8_t *data, size_t len)
{
    sha_sink_t *c = vctx;
    sha256_add(c->ctx, data, len);
    c->done += (uint32_t)len;
    if (c->done > c->expect) return false;
    if (c->hi > c->lo && c->expect) {
        set_progress(c->lo + (int)((uint64_t)(c->hi - c->lo) * c->done / c->expect));
    }
    return true;
}

static bool sha256_staged(const manifest_t *m, char hex_out[65],
                          int progress_lo, int progress_hi)
{
    sha256_stream_t ctx;
    sha256_begin(&ctx);
    sha_sink_t sink = {.ctx = &ctx, .expect = m->size, .lo = progress_lo, .hi = progress_hi};
    bool ok = staged_stream(m, sha_sink, &sink);
    uint32_t done = sink.done;
    uint32_t expect_size = m->size;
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
static bool image_header(const manifest_t *m, uint16_t *chip_id, char *project, size_t cap)
{
    uint8_t head[0x70];
    int64_t n = staged_head(m, head, sizeof(head));
    if (n < 0) return false;
    if (n != sizeof(head) || head[0] != 0xE9) return false;
    uint32_t desc_magic;
    memcpy(&desc_magic, head + 0x20, sizeof(desc_magic));
    if (desc_magic != 0xABCD5432u) return false;
    memcpy(chip_id, head + 12, sizeof(*chip_id));
    if (!memchr(head + 0x50, 0, 32)) return false;
    strlcpy(project, (const char *)head + 0x50, cap);
    return project[0] != 0;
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
    if (strcmp(m->state, "confirmed") == 0) {
        set_status(MUSE_DBOTA_NONE, "Staged update confirmed by the other firmware.");
        return false;
    }
    if (strcmp(m->state, "discarded") == 0) {
        set_status(MUSE_DBOTA_NONE, "No staged update for the other firmware.");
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

/* Health/stale helpers, defined after the apply worker. */
static bool handle_muse_manifest(manifest_t *m);
static bool manifest_is_stale(const manifest_t *m);

/* ─── Check (screen enter) ──────────────────────────────────────────────── */

/* The check must never wedge the screen: if SD mount/read has not
 * finished in 8 s, say so, resume the display, and let the worker
 * finish (or hang) in the background without overwriting the status.
 * The staged update is untouched either way; backing out and
 * re-entering retries. Touch/back stay live throughout (display pause
 * only suppresses panel presents). */
#define CHECK_TIMEOUT_US (8 * 1000000)
static void check_watchdog(void *arg)
{
    (void)arg;
    lock();
    uint32_t gen = s_check_gen;
    bool stale = s_worker && s_check_timed_out != gen && s_status.state == MUSE_DBOTA_CHECKING;
    if (stale) s_check_timed_out = gen;
    unlock();
    if (!stale) return;
    ESP_LOGW(TAG, "SD check gen %lu timed out after 8 s; resuming display, "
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
    } else if (!open_source()) {
        set_status(MUSE_DBOTA_UNAVAILABLE,
                   "SD card filesystem not readable (not FAT/exFAT). "
                   "Staged update untouched; back out to retry.");
        lock();
        if (s_screen_open) {
            s_screen_ref = true;
            mounted = false;
        }
        unlock();
        if (mounted && muse_board->sd_unmount) muse_board->sd_unmount();
    } else {
        manifest_t m;
        char slot_project[32] = "";
        const esp_partition_t *foreign =
            muse_dualboot_foreign_slot(slot_project, sizeof(slot_project));
        lock();
        s_discardable = false;
        unlock();
        if (!read_manifest(&m)) {
            set_status(MUSE_DBOTA_UNAVAILABLE, "No staged update on the SD card.");
        } else if (strcmp(m.project, MUSE_PROJECT) == 0) {
            /* Muse update manifest (staged by CrossPlay): health
             * confirmation / staged note. Not a neighbour update;
             * classify() would refuse it. */
            handle_muse_manifest(&m);
        } else if (classify(&m, foreign, slot_project)) {
            /* Plausibility for the prompt only (size + header project);
             * the full SHA-256 re-verify runs after confirmation,
             * before any erase. Nothing on the card is modified here. */
            uint32_t asset_size = 0;
            uint16_t chip = 0;
            char image_project[32] = "";
            bool size_found = staged_size(&m, &asset_size);
            bool header_ok = size_found &&
                             image_header(&m, &chip, image_project, sizeof(image_project));
            ESP_LOGI(TAG,
                     "staged check: manifest commit=%s asset=%s size=%lu sha=%.12s "
                     "exfat=%d asset_found=%d asset_size=%lu header_ok=%d chip=%u "
                     "image_project='%s' manifest_project='%s'",
                     m.commit_short, m.asset, (unsigned long)m.size, m.sha256,
                     s_exfat ? 1 : 0, size_found ? 1 : 0,
                     (unsigned long)asset_size, header_ok ? 1 : 0, chip,
                     image_project, m.project);
            if (verify_signature(&m) == SIG_INVALID) {
                set_status(MUSE_DBOTA_FAILED,
                           "Staged update signature is invalid; not applying. "
                           "Re-stage it from CrossPlay.");
            } else if (!size_found || asset_size != m.size || !header_ok ||
                strcmp(image_project, m.project) != 0) {
                ESP_LOGW(TAG,
                         "staged mismatch reason: %s (manifest_size=%lu asset_size=%lu "
                         "image_project='%s' manifest_project='%s'); re-stage from "
                         "CrossPlay to clear a stale staged update",
                         !size_found ? "asset not found"
                         : asset_size != m.size ? "size"
                         : !header_ok ? "image header"
                                      : "project",
                         (unsigned long)m.size, (unsigned long)asset_size,
                         image_project, m.project);
                set_status(MUSE_DBOTA_FAILED,
                           "Staged update does not match its manifest; not applying. "
                           "Re-stage it from CrossPlay.");
            } else {
                char msg[192];
                snprintf(msg, sizeof(msg),
                         "Staged %s update %s (%s, %lu bytes) is ready to apply.%s",
                         m.project, m.commit_short[0] ? m.commit_short : "?",
                         m.built_at[0] ? m.built_at : "unknown date",
                         (unsigned long)m.size,
                         manifest_is_stale(&m)
                             ? " It is over 7 days old; discard it if stale."
                             : "");
                set_status(MUSE_DBOTA_STAGED, msg);
                lock();
                s_discardable = !s_exfat;
                unlock();
            }
        }
        lock();
        if (!s_exfat && s_status.state == MUSE_DBOTA_FAILED &&
            strcmp(m.project, MUSE_PROJECT) != 0 && m.project[0]) {
            s_discardable = true;
        }
        unlock();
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
    /* Backing out during a check is the escape hatch: it must work
     * even if the SD work hangs forever. Mark the check timed out so
     * nothing blocks switching, and resume the display now; the
     * worker's own resume redraws again when it eventually finishes.
     * An apply in progress is never cancelled this way. */
    bool cancel_check = s_worker && s_status.state == MUSE_DBOTA_CHECKING;
    if (cancel_check) s_check_timed_out = s_check_gen;
    unlock();
    if (cancel_check) {
        ESP_LOGW(TAG, "SD check cancelled by back-out; resuming display");
        display_resume();
    }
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

static void fail_apply(const manifest_t *m, const char *reason, int attempts)
{
    ESP_LOGW(TAG, "staged update not applied: %s", reason);
    write_manifest_state(m, "failed", attempts, reason);
    char msg[160];
    snprintf(msg, sizeof(msg), "Not applied: %s. Nothing was erased.", reason);
    /* Pre-erase refusals only; post-erase failures word their own message. */
    set_status(MUSE_DBOTA_FAILED, msg);
}

typedef struct {
    esp_ota_handle_t handle;
    uint32_t done;
    uint32_t size;
} ota_sink_t;

static bool ota_sink(void *vctx, const uint8_t *data, size_t len)
{
    ota_sink_t *c = vctx;
    if (esp_ota_write(c->handle, data, len) != ESP_OK) return false;
    c->done += (uint32_t)len;
    set_progress(30 + (int)(60ull * c->done / c->size));
    return true;
}

static void apply_worker(void *arg)
{
    (void)arg;
    /* Let the busy frame actually reach the panel before pausing it:
     * settings ticks every frame_ms and the clean e-ink refresh takes
     * ~1.7 s on Sticky, so a shorter delay can pause before the
     * "applying" frame is ever presented. */
    vTaskDelay(pdMS_TO_TICKS(2500));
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
    if (!open_source()) {
        set_status(MUSE_DBOTA_UNAVAILABLE,
                   "SD card filesystem not readable (not FAT/exFAT); nothing was erased.");
        goto unmount;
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
        /* Re-verify everything before any erase: size, SHA-256, header. */
        set_status(MUSE_DBOTA_BUSY, "Verifying staged update...");
        set_progress(0);
        uint32_t asset_size = 0;
        bool size_ok = staged_size(&m, &asset_size) && asset_size == m.size;
        char file_sha[65] = "";
        bool sha_ok = size_ok && sha256_staged(&m, file_sha, 0, 30) &&
                      strcasecmp(file_sha, m.sha256) == 0;
        uint16_t chip = 0;
        char image_project[32] = "";
        bool header_ok = image_header(&m, &chip, image_project, sizeof(image_project));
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
        if (verify_signature(&m) == SIG_INVALID) {
            fail_apply(&m, "manifest signature invalid", m.attempts);
            goto unmount;
        }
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
                fail_apply(&m, reason ? reason : "verification failed", m.attempts);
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
            if (!write_manifest_state(&m, "writing", m.attempts, NULL)) {
                write_reason = "could not persist the attempt count";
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
            ota_sink_t sink = {.handle = handle, .size = m.size};
            bool io_ok = staged_stream(&m, ota_sink, &sink);
            if (!io_ok || sink.done != m.size) {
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
            write_manifest_state(&m, "failed", m.attempts, write_reason);
            char msg[160];
            snprintf(msg, sizeof(msg),
                     "Update failed: %s. Muse is unaffected; the staged file is "
                     "kept on SD. Retry or flash manually via USB.", write_reason);
            set_status(MUSE_DBOTA_FAILED, msg);
            goto unmount;
        }
        if (!write_manifest_state(&m, "written", m.attempts, NULL)) {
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
    set_status(MUSE_DBOTA_BUSY,
               "Applying staged update. The screen will stay unchanged until it finishes.");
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

/* ─── Health confirmation, rollback archive, stale ───────────────────── */

static bool iso_now(char *dst, size_t cap)
{
    time_t now = time(NULL);
    if (now < 1700000000) {   /* clock not set yet */
        strlcpy(dst, "unknown", cap);
        return false;
    }
    struct tm tmv;
    gmtime_r(&now, &tmv);
    strftime(dst, cap, "%Y-%m-%dT%H:%M:%SZ", &tmv);
    return true;
}

/* Days since epoch for an ISO date prefix, or -1. */
static int64_t iso_days(const char *s)
{
    int y, mo, d;
    if (!s || sscanf(s, "%4d-%2d-%2d", &y, &mo, &d) != 3) return -1;
    if (mo < 1 || mo > 12 || d < 1 || d > 31) return -1;
    /* Howard Hinnant's days_from_civil. */
    y -= mo <= 2;
    int era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153u * (unsigned)(mo + (mo > 2 ? -3 : 9)) + 2) / 5 + (unsigned)d - 1;
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

static bool manifest_is_stale(const manifest_t *m)
{
    time_t now = time(NULL);
    if (now < 1700000000) return false;   /* no trustworthy clock */
    int64_t staged = iso_days(m->staged_at);
    if (staged < 0) return false;
    return now / 86400 - staged > 7;
}

/* SHA-256 of a FAT file of exactly expect_size bytes, hex out. */
static bool file_sha256_hex(const char *path, uint32_t expect_size,
                            char hex_out[65])
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return false;
    sha256_stream_t ctx;
    sha256_begin(&ctx);
    uint32_t done = 0;
    size_t n;
    bool ok = true;
    while ((n = fread(s_chunk, 1, sizeof(s_chunk), fp)) > 0) {
        sha256_add(&ctx, s_chunk, n);
        done += (uint32_t)n;
        if (done > expect_size) { ok = false; break; }
    }
    if (ferror(fp)) ok = false;
    fclose(fp);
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

/* FAT only: move the applied Muse .bin into rollback/ as
 * muse-<short>.bin, update rollback.json, keep the last 2. Only
 * paths inside .dualboot-ota/ are touched. CrossPlay stages the
 * file at the fixed name muse-sticky-dualboot.bin while the
 * manifest keeps the signed versioned asset name
 * (muse-sticky-dualboot-<short>.bin) verbatim, so try the manifest
 * asset first, then the fixed staging name; whichever is moved
 * must match the manifest size + SHA-256, so a stale fixed-name
 * file from another build is never archived as this commit. */
static bool archive_muse_rollback(const manifest_t *m)
{
    if (s_exfat) return false;
    mkdir(OTA_DIR "/rollback", 0777);
    char ota_asset_path[160], ota_rollback_path[192];
    snprintf(ota_rollback_path, sizeof(ota_rollback_path),
             OTA_DIR "/rollback/muse-%s.bin", m->commit_short);
    const char *candidates[2] = {
        m->asset,
        muse_dbota_muse_archive_fallback_asset(m->asset, m->commit_short),
    };
    struct stat st;
    bool archived = false;
    bool found = false;
    for (int i = 0; i < 2 && !archived; i++) {
        if (!candidates[i] ||
            (i > 0 && strcmp(candidates[i], m->asset) == 0)) {
            continue;
        }
        snprintf(ota_asset_path, sizeof(ota_asset_path), OTA_DIR "/%s",
                 candidates[i]);
        if (stat(ota_asset_path, &st) != 0) continue;
        found = true;
        char hex[65];
        if (st.st_size < 0 || (uint64_t)st.st_size != m->size ||
            !file_sha256_hex(ota_asset_path, m->size, hex) ||
            strcasecmp(hex, m->sha256) != 0) {
            ESP_LOGW(TAG,
                     "rollback archive: %s does not match manifest "
                     "size/SHA-256; not archiving it as %s",
                     candidates[i], m->commit_short);
            continue;
        }
        unlink(ota_rollback_path);
        if (rename(ota_asset_path, ota_rollback_path) != 0) {
            ESP_LOGW(TAG, "rollback archive rename failed");
            return false;
        }
        archived = true;
    }
    if (!archived && (found || stat(ota_rollback_path, &st) != 0)) {
        /* A present-but-mismatched staged file, or no staged file
         * and no earlier archive: keep the manifest so the state
         * stays visible instead of silently dropping it. */
        ESP_LOGW(TAG, "rollback archive: staged .bin %s",
                 found ? "mismatched" : "already gone");
        return false;
    }
    /* rollback.json: merge our entry, preserve the neighbour's. */
    cJSON *root = NULL;
    FILE *f = fopen(OTA_DIR "/rollback/rollback.json", "rb");
    if (f) {
        char buf[2048];
        size_t n = fread(buf, 1, sizeof(buf) - 1, f);
        fclose(f);
        buf[n] = 0;
        root = cJSON_Parse(buf);
    }
    if (!root) root = cJSON_CreateObject();
    cJSON *entry = cJSON_CreateObject();
    char when[32];
    iso_now(when, sizeof(when));
    cJSON_AddStringToObject(entry, "commit", m->commit);
    cJSON_AddStringToObject(entry, "short", m->commit_short);
    cJSON_AddStringToObject(entry, "sha256", m->sha256);
    cJSON_AddStringToObject(entry, "confirmed_at", when);
    if (cJSON_GetObjectItemCaseSensitive(root, "muse-gadget")) {
        cJSON_ReplaceItemInObjectCaseSensitive(root, "muse-gadget", entry);
    } else {
        cJSON_AddItemToObject(root, "muse-gadget", entry);
    }
    char *out = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (out) {
        f = fopen(OTA_DIR "/rollback/rollback.json", "wb");
        if (f) {
            fwrite(out, 1, strlen(out), f);
            fflush(f);
            fsync(fileno(f));
            fclose(f);
        }
        free(out);
    }
    /* Prune muse-*.bin to the newest 2 by mtime. */
    DIR *dir = opendir(OTA_DIR "/rollback");
    if (dir) {
        char names[16][64];
        time_t mtimes[16];
        int count = 0;
        struct dirent *de;
        while ((de = readdir(dir)) != NULL && count < 16) {
            if (strncmp(de->d_name, "muse-", 5) != 0) continue;
            size_t len = strlen(de->d_name);
            if (len < 10 || strcmp(de->d_name + len - 4, ".bin") != 0) continue;
            char ota_prune_path[224];
            snprintf(ota_prune_path, sizeof(ota_prune_path),
                     OTA_DIR "/rollback/%s", de->d_name);
            if (stat(ota_prune_path, &st) != 0) continue;
            strlcpy(names[count], de->d_name, sizeof(names[count]));
            mtimes[count] = st.st_mtime;
            count++;
        }
        closedir(dir);
        while (count > 2) {
            int oldest = 0;
            for (int i = 1; i < count; i++) {
                if (mtimes[i] < mtimes[oldest]) oldest = i;
            }
            char ota_prune_path[224];
            snprintf(ota_prune_path, sizeof(ota_prune_path),
                     OTA_DIR "/rollback/%s", names[oldest]);
            unlink(ota_prune_path);
            memmove(names[oldest], names[count - 1], sizeof(names[0]));
            mtimes[oldest] = mtimes[count - 1];
            count--;
        }
    }
    return true;
}

/* Muse update confirmed healthy: persist confirmed + last_applied,
 * archive on FAT and delete the manifest so the next update can
 * stage. On exFAT the card is never written; state lives in dbota. */
static void confirm_muse_update(manifest_t *m)
{
    last_applied_set(m->commit);
    if (s_exfat) {
        nvs_state_write(m, "confirmed", m->attempts, NULL);
        return;
    }
    write_manifest_state(m, "confirmed", m->attempts, NULL);
    if (archive_muse_rollback(m)) {
        unlink(MANIFEST_PATH);
    }
}

/* A Muse-project manifest on SD (staged by CrossPlay). Sets both
 * statuses; display is paused and the card mounted by the caller
 * (check worker). */
static bool handle_muse_manifest(manifest_t *m)
{
    lock();
    s_discardable = !s_exfat &&
                    (strcmp(m->state, "staged") == 0 ||
                     strcmp(m->state, "failed") == 0);
    unlock();
    set_status(MUSE_DBOTA_NONE, "No staged update for the other firmware.");
    char msg[192];
    switch (muse_dbota_health_decide(m->state, m->commit, muse_build_commit())) {
    case MUSE_DBOTA_HEALTH_CONFIRM:
        confirm_muse_update(m);
        snprintf(msg, sizeof(msg),
                 "Muse update %s confirmed healthy. Pairing and settings "
                 "were not touched.%s",
                 m->commit_short,
                 s_exfat ? " Staged file kept on the exFAT card." : "");
        set_muse_status(MUSE_DBOTA_MUSE_CONFIRMED, msg);
        ESP_LOGI(TAG, "muse update %s health-confirmed", m->commit);
        return true;
    case MUSE_DBOTA_HEALTH_MISMATCH:
        snprintf(msg, sizeof(msg),
                 "Warning: Muse update %s was written but this build is "
                 "%.7s. Manifest left untouched; flash manually via USB "
                 "if this is wrong.",
                 m->commit_short, muse_build_commit());
        set_muse_status(MUSE_DBOTA_MUSE_FAILED, msg);
        ESP_LOGW(TAG, "muse written manifest commit %s != running %s",
                 m->commit, muse_build_commit());
        return true;
    default:
        break;
    }
    if (strcmp(m->state, "staged") == 0 || strcmp(m->state, "writing") == 0) {
        snprintf(msg, sizeof(msg),
                 "Muse update %s is staged on SD. Switch to CrossPlay "
                 "to apply it.%s",
                 m->commit_short,
                 manifest_is_stale(m) ? " It is over 7 days old." : "");
        set_muse_status(MUSE_DBOTA_MUSE_STAGED, msg);
    } else if (strcmp(m->state, "confirmed") == 0) {
        last_applied_set(m->commit);
        if (!s_exfat && archive_muse_rollback(m)) unlink(MANIFEST_PATH);
        snprintf(msg, sizeof(msg), "Muse update %s already confirmed.",
                 m->commit_short);
        set_muse_status(MUSE_DBOTA_MUSE_CONFIRMED, msg);
    } else if (strcmp(m->state, "failed") == 0) {
        snprintf(msg, sizeof(msg), "Muse update %s failed: %s",
                 m->commit_short, m->reason[0] ? m->reason : "unknown reason");
        set_muse_status(MUSE_DBOTA_MUSE_FAILED, msg);
    } else {
        set_muse_status(MUSE_DBOTA_MUSE_NONE, "");
    }
    return true;
}

/* ─── Discard a staged/failed manifest ───────────────────────────────── */

static void discard_worker(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(400));
    display_pause_for_sd();
    esp_err_t mount_err = muse_board->sd_mount ? muse_board->sd_mount()
                                               : ESP_ERR_NOT_SUPPORTED;
    if (mount_err != ESP_OK) {
        set_status(MUSE_DBOTA_UNAVAILABLE, "SD mount failed; nothing discarded.");
        goto resume;
    }
    if (!open_source()) {
        set_status(MUSE_DBOTA_UNAVAILABLE,
                   "SD card filesystem not readable; nothing discarded.");
        goto unmount;
    }
    if (s_exfat) {
        set_status(MUSE_DBOTA_FAILED,
                   "This exFAT card is read-only in Muse; discard the "
                   "staged update from CrossPlay instead.");
        goto unmount;
    }
    {
        manifest_t m;
        if (!read_manifest(&m) ||
            (strcmp(m.state, "staged") != 0 && strcmp(m.state, "failed") != 0)) {
            set_status(MUSE_DBOTA_NONE, "No discardable staged update.");
            goto unmount;
        }
        /* Only the manifest inside .dualboot-ota/ is removed; the
         * staged .bin stays and is overwritten by the next staging. */
        if (unlink(MANIFEST_PATH) != 0) {
            set_status(MUSE_DBOTA_FAILED, "Could not discard the staged update.");
            goto unmount;
        }
        char msg[192];
        snprintf(msg, sizeof(msg),
                 "Discarded the staged %s update %s. Re-stage it from "
                 "the other firmware if you still want it.",
                 m.project, m.commit_short);
        if (strcmp(m.project, MUSE_PROJECT) == 0) {
            set_muse_status(MUSE_DBOTA_MUSE_NONE, msg);
            set_status(MUSE_DBOTA_NONE,
                       "No staged update for the other firmware.");
        } else {
            set_status(MUSE_DBOTA_NONE, msg);
        }
        lock();
        s_discardable = false;
        unlock();
        ESP_LOGI(TAG, "discarded staged %s %s", m.project, m.commit);
    }
unmount:
    if (muse_board->sd_unmount) muse_board->sd_unmount();
resume:
    display_resume();
    lock();
    s_worker = false;
    unlock();
    vTaskDelete(NULL);
}

bool muse_dualboot_ota_discard(void)
{
    lock();
    bool ok = !s_worker && s_discardable;
    if (ok) s_worker = true;
    unlock();
    if (!ok) return false;
    if (xTaskCreate(discard_worker, "dbota_discard", 8192, NULL, 4, NULL) != pdPASS) {
        lock();
        s_worker = false;
        unlock();
        return false;
    }
    return true;
}

#endif /* CONFIG_MUSE_STICKY_SD */
