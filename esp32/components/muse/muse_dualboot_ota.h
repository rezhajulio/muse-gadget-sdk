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
 * Staged dual-boot update (OTA phases 1-4), only from the Settings >
 * Switch screen, manual only: nothing here runs at boot, on Wi-Fi
 * join, or in the background. The card is mounted on demand.
 *
 * Phase 1 (writer): CrossPlay stages its own update on SD
 * (.dualboot-ota/manifest.json, state=staged) and switches here; on
 * confirmation this module re-verifies and writes the neighbour slot
 * (app0) under muse_dualboot_staged_update_allowed().
 * Phase 2 (own update): check the muse-gadget-sdk dev-latest release
 * manifest, and on confirmation download + stage the new Muse build
 * on SD for CrossPlay to write into app1. Staging needs a writable
 * card: FAT32 works; exFAT is read-only in Muse (no exFAT writer), so
 * on exFAT the check still runs but staging is refused with a clear
 * message - use a FAT32 card or flash via USB. ExFAT sectors are
 * never written.
 * Phase 3: health confirmation of an own update CrossPlay wrote
 * (state written -> confirmed, last_applied_commit in muse_nvs dbota,
 * rollback archive on FAT), downgrade defaults to cancel, battery
 * gate, stale-manifest discard.
 * Phase 4: Ed25519 manifest signature verification against the
 * embedded public key. Present-but-invalid refuses; absent is
 * allowed and logged (releases before the CI secret, or a secret
 * that does not match the embedded key, publish unsigned).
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

/* Own (Muse) update check/download state, beside the neighbour
 * staged-update state above. */
typedef enum {
    MUSE_DBOTA_OWN_NONE = 0,
    MUSE_DBOTA_OWN_CHECKING,     /* fetching the release manifest */
    MUSE_DBOTA_OWN_AVAILABLE,    /* newer build offered */
    MUSE_DBOTA_OWN_OLDER,        /* probable downgrade; default cancel */
    MUSE_DBOTA_OWN_UP_TO_DATE,
    MUSE_DBOTA_OWN_DOWNLOADING,  /* downloading + staging to SD */
    MUSE_DBOTA_OWN_STAGED,       /* staged; switch to CrossPlay to apply */
    MUSE_DBOTA_OWN_EXFAT,        /* available but exFAT card cannot stage */
    MUSE_DBOTA_OWN_FAILED
} muse_dbota_own_state_t;

typedef struct {
    muse_dbota_own_state_t state;
    char commit_short[16];
    char built_at[32];
    uint32_t size;
    int progress_pct;
    bool downgrade;
    char message[192];
} muse_dbota_own_status_t;

#if CONFIG_MUSE_STICKY_SD
/* Switch screen opened/closed: mount on demand + check, unmount on exit
 * (deferred past a running write by the board's mount refcount). */
void muse_dualboot_ota_screen_enter(void);
void muse_dualboot_ota_screen_exit(void);
/* User confirmed: verify + write in a worker task. False if not staged. */
bool muse_dualboot_ota_apply(void);
void muse_dualboot_ota_status(muse_dbota_status_t *out);
bool muse_dualboot_ota_busy(void);
/* Own update: manual check (Wi-Fi fetch of the release manifest),
 * then download + stage on confirmation. False if a worker runs or
 * (download) no checked update is available. */
bool muse_dualboot_ota_own_check(void);
bool muse_dualboot_ota_own_download(void);
void muse_dualboot_ota_own_status(muse_dbota_own_status_t *out);
/* Discard a staged/failed manifest (FAT: unlink manifest.json inside
 * .dualboot-ota/ only; the staged .bin is kept). False if not
 * discardable (e.g. exFAT, where Muse cannot write the card). */
bool muse_dualboot_ota_discard(void);
bool muse_dualboot_ota_discardable(void);
/* Full commit + build date embedded at build time (Phase 0), for the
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
static inline bool muse_dualboot_ota_own_check(void) { return false; }
static inline bool muse_dualboot_ota_own_download(void) { return false; }
static inline void muse_dualboot_ota_own_status(muse_dbota_own_status_t *out)
{
    if (out) *out = (muse_dbota_own_status_t){.state = MUSE_DBOTA_OWN_NONE};
}
static inline bool muse_dualboot_ota_discard(void) { return false; }
static inline bool muse_dualboot_ota_discardable(void) { return false; }
static inline const char *muse_build_commit(void) { return "unknown"; }
static inline const char *muse_build_date(void) { return "unknown"; }
#endif

#ifdef __cplusplus
}
#endif
