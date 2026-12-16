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

/* muse_dualboot.h for the host harnesses: no foreign firmware in the
 * other slot, so OTA is never blocked and there is nothing to switch to. */
#include <stdbool.h>
#include "esp_partition.h"

typedef int esp_err_t;
#define ESP_ERR_NOT_FOUND 0x105

static inline const esp_partition_t *muse_dualboot_foreign_slot(char *desc_project, unsigned desc_cap)
{
    (void)desc_project;
    (void)desc_cap;
    return 0;
}
static inline bool muse_dualboot_ota_blocked(void) { return false; }
static inline esp_err_t muse_dualboot_switch(void) { return ESP_ERR_NOT_FOUND; }
static inline void muse_dualboot_boot_check(void) {}
