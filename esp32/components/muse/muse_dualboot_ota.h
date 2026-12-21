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
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Staged dual-boot update, only from the Settings > Switch screen,
 * manual only: nothing here runs at boot, on Wi-Fi join, or in the
 * background. The card is mounted on demand.
 *
 * Writer: CrossPlay stages its own update on SD
 * (.dualboot-ota/manifest.json, state=staged) and switches here; on
 * confirmation this module re-verifies (size, SHA-256, image
 * descriptor, Ed25519 manifest signature) and writes the neighbour
 * slot (app0) under muse_dualboot_staged_update_allowed(). Staged
 * files are read via VFS on FAT, or via the exFAT read-only reader
 * on SDXC cards; exFAT sectors are never written (state then
 * persists in muse_nvs dbota instead of the manifest).
 *
 * Muse updates are downloaded and staged by CrossPlay, never by
 * Muse itself: the card is exFAT and Muse has no exFAT writer, so
 * Muse cannot stage its own update. A Muse-project manifest found
 * on SD is only reported (staged: switch to CrossPlay to apply) and,
 * once CrossPlay has written it, health-confirmed here
 * (state written -> confirmed, last_applied in muse_nvs dbota,
 * rollback archive on FAT). Stale-manifest discard is FAT-only.
 *
 * Signature: Ed25519 manifest verification against the embedded
 * public key. Present-but-invalid refuses; absent is allowed and
 * logged (releases before the CI secret, or a secret that does not
 * match the embedded key, publish unsigned).
 *
 * Data safety: the only flash written is the verified neighbour app
 * slot; muse_nvs/nvs/spiffs are never erased (dbota keys only). The
 * only SD files touched are inside .dualboot-ota/; books, settings
 * and reading progress are never deleted or overwritten. Any
 * mismatch aborts before erase.
 */

typedef enum {
    MUSE_DBOTA_NONE = 0,   /* no staged neighbour update */
    MUSE_DBOTA_CHECKING,   /* mounting / reading the manifest */
    MUSE_DBOTA_STAGED,     /* staged update found, awaiting confirmation */
    MUSE_DBOTA_BUSY,       /* verifying / writing / readback */
    MUSE_DBOTA_WRITTEN,    /* written + readback-verified; switch back */
    MUSE_DBOTA_FAILED,     /* refused or failed; message says why */
    MUSE_DBOTA_UNAVAILABLE /* no SD / no card / no manifest */
} muse_dbota_state_t;

typedef struct {
    muse_dbota_state_t state;
    char project[32];      /* neighbour project, e.g. "Crossplay" */
    char commit_short[16];
    char built_at[32];
    uint32_t size;
    int attempts;
    int progress_pct;      /* coarse, e-ink friendly */
    char message[160];
} muse_dbota_status_t;

/* Muse-update note, beside the neighbour staged-update state above:
 * a Muse update CrossPlay staged (or wrote) on SD, as found by the
 * screen-enter check. Muse never downloads or stages its own update. */
typedef enum {
    MUSE_DBOTA_MUSE_NONE = 0,
    MUSE_DBOTA_MUSE_STAGED,     /* staged by CrossPlay; switch there to apply */
    MUSE_DBOTA_MUSE_CONFIRMED,  /* written by CrossPlay, health-confirmed */
    MUSE_DBOTA_MUSE_FAILED      /* written-but-mismatched, or failed */
} muse_dbota_muse_state_t;

typedef struct {
    muse_dbota_muse_state_t state;
    char message[192];
} muse_dbota_muse_status_t;

#if CONFIG_MUSE_STICKY_SD
/* Switch screen opened/closed: mount on demand + check, unmount on exit
 * (deferred past a running write by the board's mount refcount). */
void muse_dualboot_ota_screen_enter(void);
void muse_dualboot_ota_screen_exit(void);
/* User confirmed: verify + write in a worker task. False if not staged. */
bool muse_dualboot_ota_apply(void);
void muse_dualboot_ota_status(muse_dbota_status_t *out);
bool muse_dualboot_ota_busy(void);
/* The Muse-update note from the last screen-enter check. */
void muse_dualboot_ota_muse_status(muse_dbota_muse_status_t *out);
/* Discard a staged/failed manifest (FAT: unlink manifest.json inside
 * .dualboot-ota/ only; the staged .bin is kept). False if not
 * discardable (e.g. exFAT, where Muse cannot write the card). */
bool muse_dualboot_ota_discard(void);
bool muse_dualboot_ota_discardable(void);
/* Full commit + build date embedded at build time, for the
 * update screen and logs. "unknown" outside a git/CI build. */
const char *muse_build_commit(void);
const char *muse_build_date(void);
#else
static inline void muse_dualboot_ota_screen_enter(void) {}
static inline void muse_dualboot_ota_screen_exit(void) {}
static inline bool muse_dualboot_ota_apply(void) { return false; }
static inline void muse_dualboot_ota_status(muse_dbota_status_t *out)
{
    if (out) *out = (muse_dbota_status_t){.state = MUSE_DBOTA_UNAVAILABLE};
}
static inline bool muse_dualboot_ota_busy(void) { return false; }
static inline void muse_dualboot_ota_muse_status(muse_dbota_muse_status_t *out)
{
    if (out) *out = (muse_dbota_muse_status_t){.state = MUSE_DBOTA_MUSE_NONE};
}
static inline bool muse_dualboot_ota_discard(void) { return false; }
static inline bool muse_dualboot_ota_discardable(void) { return false; }
static inline const char *muse_build_commit(void) { return "unknown"; }
static inline const char *muse_build_date(void) { return "unknown"; }
#endif

#ifdef __cplusplus
}
#endif
