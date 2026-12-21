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

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/*
 * The staged dual-boot update guard, pure logic (host-tested in
 * tests/test_dualboot_ota.py). Writing the neighbour slot is allowed only
 * when every check here passes; anything else keeps the unconditional
 * foreign-slot refusal. The writer gathers the facts (manifest fields,
 * recomputed size/SHA-256, staged image header, live partition table,
 * battery) and this decides. No data partition is ever a target: the
 * caller writes only the neighbour app slot this check approved.
 */

#define MUSE_DUALBOOT_OTA_CHIP_ESP32S3 0x0009
#define MUSE_DUALBOOT_OTA_MIN_BATTERY_PCT 30
#define MUSE_DUALBOOT_OTA_MAX_ATTEMPTS 2

/* Table v3 (the Sticky dual-boot layout): app0/app1 0x7f0000 each,
 * muse_nvs at the end of the 16 MB the bootloader accepts. */
#define MUSE_DUALBOOT_TABLE_V3_APP0_ADDR 0x010000u
#define MUSE_DUALBOOT_TABLE_V3_APP1_ADDR 0x800000u
#define MUSE_DUALBOOT_TABLE_V3_APP_SIZE  0x7f0000u
#define MUSE_DUALBOOT_TABLE_V3_NVS_ADDR  0xff0000u
#define MUSE_DUALBOOT_TABLE_V3_NVS_SIZE  0x010000u
#define MUSE_DUALBOOT_TABLE_V3_OTADATA_ADDR 0x00e000u

typedef struct {
    const char *state;            /* manifest state: "staged" / "writing" */
    int attempts;                 /* manifest attempts so far */
    const char *manifest_project; /* manifest "project" */
    const char *image_project;    /* staged image descriptor project_name */
    const char *slot_project;     /* descriptor project_name now in target slot */
    const char *running_project;  /* running image descriptor project_name */
    const char *manifest_slot;    /* manifest "slot" ("app0" for CrossPlay) */
    const char *target_label;     /* live target partition label */
    const char *running_label;    /* live running partition label */
    uint16_t chip_id;             /* staged image header chip_id */
    uint32_t image_size;          /* staged file size */
    uint32_t slot_size;           /* live target partition size */
    const char *min_table;        /* manifest "min_table" */
    bool live_table_v3;           /* live table matches v3 geometry */
    bool size_matches;            /* file size == manifest size */
    bool sha256_matches;          /* recomputed SHA-256 == manifest sha256 */
    int battery_pct;              /* -1 unknown */
    bool usb_power;
} muse_dualboot_staged_check_t;

/* A staged asset name is a plain basename inside .dualboot-ota/: no path
 * separators, no dot-files, ".bin" only. Anything else could point the
 * writer at a user file on the card, which it must never touch. */
static inline bool muse_dualboot_ota_asset_name_ok(const char *name)
{
    if (!name || !name[0] || name[0] == '.') return false;
    size_t n = strlen(name);
    if (n < 5 || n > 96) return false;
    if (strcmp(name + n - 4, ".bin") != 0) return false;
    for (size_t i = 0; i < n; i++) {
        char c = name[i];
        bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                  (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.';
        if (!ok) return false;
        if (c == '.' && i + 1 < n && name[i + 1] == '.') return false;
    }
    return true;
}

static inline bool muse_dualboot_ota_battery_ok(int battery_pct, bool usb_power)
{
    if (usb_power) return true;
    return battery_pct >= MUSE_DUALBOOT_OTA_MIN_BATTERY_PCT;
}

/* True only when the staged neighbour update may be written. On false,
 * *reason (when given) names the first failed check, for the screen/log.
 * The battery gate is last so a verification failure is reported as such
 * even on a low battery. */
static inline bool muse_dualboot_staged_check_ok(const muse_dualboot_staged_check_t *c,
                                                 const char **reason)
{
    const char *why = NULL;
    if (!c) why = "no staged update";
    else if (!c->state ||
             (strcmp(c->state, "staged") != 0 && strcmp(c->state, "writing") != 0))
        why = "update is not staged";
    else if (c->attempts < 0 || c->attempts >= MUSE_DUALBOOT_OTA_MAX_ATTEMPTS)
        why = "too many write attempts; flash manually via USB";
    else if (!c->manifest_project || !c->image_project || !c->slot_project ||
             !c->running_project || strcmp(c->manifest_project, c->image_project) != 0 ||
             strcmp(c->manifest_project, c->slot_project) != 0)
        why = "project name mismatch";
    else if (strcmp(c->manifest_project, c->running_project) == 0)
        why = "staged image is for the running firmware, not the neighbour";
    else if (!c->manifest_slot || !c->target_label || !c->running_label ||
             strcmp(c->manifest_slot, c->target_label) != 0 ||
             strcmp(c->target_label, c->running_label) == 0)
        why = "staged image targets the wrong slot";
    else if (c->chip_id != MUSE_DUALBOOT_OTA_CHIP_ESP32S3)
        why = "staged image is not for ESP32-S3";
    else if (!c->size_matches || c->image_size == 0)
        why = "staged file size mismatch";
    else if (!c->sha256_matches)
        why = "staged file SHA-256 mismatch";
    else if (c->image_size > c->slot_size)
        why = "staged image does not fit the slot";
    else if (!c->min_table || strcmp(c->min_table, "v3") != 0 || !c->live_table_v3)
        why = "partition table is not v3";
    else if (!muse_dualboot_ota_battery_ok(c->battery_pct, c->usb_power))
        why = "battery below 30%; plug in USB";
    if (reason) *reason = why;
    return why == NULL;
}

/* ─── Health confirmation and manifest signature ────────────────────────
 * Pure decisions shared by the device code and the host tests. The
 * signature protocol is shared with CrossPlay: Ed25519 over the UTF-8
 * canonical string below, signature base64 in the manifest. A present
 * but invalid signature refuses; an absent one is allowed (and logged
 * by the caller) so releases published before the CI secret existed
 * still stage. Muse updates are downloaded/staged by CrossPlay;
 * Muse only health-confirms one CrossPlay wrote. */

/* Fields of a release manifest, as strings exactly as published.
 * schema/size are rendered decimal. Any NULL/empty field fails. */
typedef struct {
    int schema;
    const char *project;
    const char *repo;
    const char *branch;
    const char *commit;
    const char *short_;
    const char *built_at;
    const char *asset;
    uint32_t size;
    const char *sha256;
    const char *slot;
    const char *min_table;
} muse_dbota_manifest_fields_t;

/* "schema|project|repo|branch|commit|short|built_at|asset|size|sha256|slot|min_table"
 * Returns the length written (excluding NUL), or -1. A '|' inside a
 * field would make the encoding ambiguous, so it is refused. */
static inline int muse_dbota_canonical(const muse_dbota_manifest_fields_t *f,
                                       char *dst, size_t cap)
{
    if (!f || !dst || cap == 0) return -1;
    const char *parts[10] = {f->project, f->repo,    f->branch, f->commit,
                             f->short_,  f->built_at, f->asset,  f->sha256,
                             f->slot,    f->min_table};
    for (int i = 0; i < 10; i++) {
        if (!parts[i] || !parts[i][0] || strchr(parts[i], '|')) return -1;
    }
    int n = snprintf(dst, cap, "%d|%s|%s|%s|%s|%s|%s|%s|%lu|%s|%s|%s",
                     f->schema, f->project, f->repo, f->branch, f->commit,
                     f->short_, f->built_at, f->asset,
                     (unsigned long)f->size, f->sha256, f->slot, f->min_table);
    if (n < 0 || (size_t)n >= cap) return -1;
    return n;
}

/* Strict base64 decode into dst; returns bytes written or -1.
 * Padding required exactly as RFC 4648; no whitespace. */
static inline int muse_dbota_b64_decode(const char *src, uint8_t *dst, size_t cap)
{
    if (!src || !dst) return -1;
    size_t n = strlen(src);
    if (n == 0 || n % 4 != 0) return -1;
    size_t pad = 0;
    if (src[n - 1] == '=') pad++;
    if (n > 1 && src[n - 2] == '=') pad++;
    size_t out_len = n / 4 * 3 - pad;
    if (out_len > cap) return -1;
    size_t o = 0;
    for (size_t i = 0; i < n; i += 4) {
        uint32_t v = 0;
        for (int j = 0; j < 4; j++) {
            char c = src[i + j];
            uint32_t d;
            if (c >= 'A' && c <= 'Z') d = (uint32_t)(c - 'A');
            else if (c >= 'a' && c <= 'z') d = (uint32_t)(c - 'a' + 26);
            else if (c >= '0' && c <= '9') d = (uint32_t)(c - '0' + 52);
            else if (c == '+') d = 62;
            else if (c == '/') d = 63;
            else if (c == '=' && i + j >= n - pad) d = 0;
            else return -1;
            v = (v << 6) | d;
        }
        if (o < out_len) dst[o++] = (uint8_t)(v >> 16);
        if (o < out_len) dst[o++] = (uint8_t)(v >> 8);
        if (o < out_len) dst[o++] = (uint8_t)v;
    }
    return (int)out_len;
}

/* Commit identity: equal, or one is a prefix of the other with at
 * least 7 chars (short SHAs in descriptors vs full in manifests).
 * "unknown"/empty never matches. */
static inline bool muse_dbota_commit_matches(const char *a, const char *b)
{
    if (!a || !b || !a[0] || !b[0]) return false;
    if (strcmp(a, "unknown") == 0 || strcmp(b, "unknown") == 0) return false;
    size_t na = strlen(a), nb = strlen(b);
    size_t n = na < nb ? na : nb;
    if (n < 7) return false;
    return strncmp(a, b, n) == 0;
}

/* CrossPlay stages a Muse update at this fixed SD path, while the
 * SD manifest keeps the signed release asset name verbatim
 * (muse-sticky-dualboot-<short>.bin): rewriting a signed field to
 * the fixed spelling would break the Ed25519 signature. So a
 * written/confirmed Muse manifest may name the versioned asset
 * while the staged file on the card is the fixed name; the
 * health-confirm/archive path must accept both spellings for the
 * same build (the archive still hash-verifies the file it moves). */
#define MUSE_DBOTA_MUSE_FIXED_ASSET "muse-sticky-dualboot.bin"

/* True only for the exact versioned release spelling for this
 * manifest's short commit: muse-sticky-dualboot-<short>.bin with a
 * 7-char lowercase-hex short, matching CrossPlay's staging rule. */
static inline bool muse_dbota_muse_asset_is_versioned(const char *asset,
                                                      const char *short_)
{
    static const char prefix[] = "muse-sticky-dualboot-";
    if (!asset || !short_ || strlen(short_) != 7) return false;
    for (size_t i = 0; i < 7; i++) {
        char c = short_[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    }
    return strncmp(asset, prefix, sizeof(prefix) - 1) == 0 &&
           strncmp(asset + sizeof(prefix) - 1, short_, 7) == 0 &&
           strcmp(asset + sizeof(prefix) - 1 + 7, ".bin") == 0;
}

/* Fallback staged-file name to try when the manifest asset itself
 * is not on the card: the fixed staging name for a versioned
 * manifest asset, NULL otherwise (fixed/other names have no
 * second spelling). */
static inline const char *muse_dbota_muse_archive_fallback_asset(
    const char *asset, const char *short_)
{
    return muse_dbota_muse_asset_is_versioned(asset, short_)
               ? MUSE_DBOTA_MUSE_FIXED_ASSET
               : NULL;
}

typedef enum {
    MUSE_DBOTA_HEALTH_NONE = 0,  /* not a written Muse update */
    MUSE_DBOTA_HEALTH_CONFIRM,   /* written + running commit matches */
    MUSE_DBOTA_HEALTH_MISMATCH   /* written but a different image runs */
} muse_dbota_health_t;

static inline muse_dbota_health_t muse_dbota_health_decide(
    const char *state, const char *manifest_commit, const char *running_commit)
{
    if (!state || strcmp(state, "written") != 0) return MUSE_DBOTA_HEALTH_NONE;
    return muse_dbota_commit_matches(manifest_commit, running_commit)
               ? MUSE_DBOTA_HEALTH_CONFIRM
               : MUSE_DBOTA_HEALTH_MISMATCH;
}
