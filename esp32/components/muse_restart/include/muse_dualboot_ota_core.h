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
#include <stdint.h>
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
