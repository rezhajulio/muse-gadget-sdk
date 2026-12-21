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
#include "esp_err.h"
#include "esp_partition.h"
#include "muse_dualboot_ota_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Dual-boot coexistence (reTerminal Sticky trial): Muse occupies one OTA
 * slot of a foreign partition table and another firmware (factory Seeed /
 * CrossPoint) occupies the other. The other slot is "foreign" when it holds
 * a valid app image whose project name differs from the running image's.
 * On Muse's own layout the other slot is empty or an older Muse, so
 * nothing here changes stock behavior.
 */

/* The other OTA slot when it holds a valid, foreign app image, else NULL.
 * desc_project (optional) receives its project name. */
const esp_partition_t *muse_dualboot_foreign_slot(char *desc_project, unsigned desc_cap);

/* True when a self-update would overwrite a foreign firmware: OTA writers
 * must refuse. */
bool muse_dualboot_ota_blocked(void);

/* True when the live partition table is the v3 dual-boot layout
 * (app0 @0x10000, app1 @0x800000, muse_nvs @0xff0000, otadata @0xe000),
 * read from the table itself, not a stored string. */
bool muse_dualboot_live_table_v3(void);

/* The one exception to the foreign-slot refusal: a staged neighbour
 * update whose manifest, image descriptor and current slot descriptor
 * all name the same project, verified by size + SHA-256, for this chip,
 * fitting the slot, on a v3 table, with battery/USB headroom (see
 * muse_dualboot_ota_core.h). Every other OTA path keeps refusing. */
bool muse_dualboot_staged_update_allowed(const muse_dualboot_staged_check_t *check,
                                         const char **reason);

/* Point otadata at the foreign slot and restart into it (muse_restart).
 * ESP_ERR_NOT_FOUND when there is no foreign slot to switch to. */
esp_err_t muse_dualboot_switch(void);

/* Boot-time fallback, display/touch independent: if both side keys
 * (GPIO5+GPIO6, active low) are held for 2 s starting at this call, switch
 * to the foreign slot. Call once, early in app_main. Returns without
 * delaying boot when the combo is not held. No-op without a foreign slot,
 * so it cannot loop: after switching, the other firmware owns the boot. */
void muse_dualboot_boot_check(void);

#ifdef __cplusplus
}
#endif
