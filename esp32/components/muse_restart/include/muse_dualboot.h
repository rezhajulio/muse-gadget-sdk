/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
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
