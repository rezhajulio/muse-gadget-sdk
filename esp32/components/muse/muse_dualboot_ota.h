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
 * Staged dual-boot update, Muse as writer (OTA Phase 1): CrossPlay stages
 * its own update on SD (/sdcard/.dualboot-ota/manifest.json, state=staged)
 * and switches here; this module, only from the Settings > Switch screen,
 * mounts the card on demand, shows the staged update, and on the user's
 * confirmation re-verifies it and writes the neighbour slot (app0) under
 * muse_dualboot_staged_update_allowed(). Manual only: nothing here runs
 * at boot, on Wi-Fi join, or in the background.
 *
 * Data safety: the only flash written is the verified neighbour app
 * slot; muse_nvs/nvs/spiffs are never erased or written. The only SD
 * files touched are inside .dualboot-ota/ (manifest.json and its .tmp);
 * the staged .bin, rollback binaries, books and settings are never
 * deleted or overwritten. Any mismatch aborts before erase.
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

#if CONFIG_MUSE_STICKY_SD
/* Switch screen opened/closed: mount on demand + check, unmount on exit
 * (deferred past a running write by the board's mount refcount). */
void muse_dualboot_ota_screen_enter(void);
void muse_dualboot_ota_screen_exit(void);
/* User confirmed: verify + write in a worker task. False if not staged. */
bool muse_dualboot_ota_apply(void);
void muse_dualboot_ota_status(muse_dbota_status_t *out);
bool muse_dualboot_ota_busy(void);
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
static inline const char *muse_build_commit(void) { return "unknown"; }
static inline const char *muse_build_date(void) { return "unknown"; }
#endif

#ifdef __cplusplus
}
#endif
