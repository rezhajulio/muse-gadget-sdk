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

/*
 * NVS isolation for dual-boot boards (CONFIG_MUSE_NVS_ISOLATED).
 *
 * Redirects every default-NVS operation (Muse settings, Link pairing,
 * Wi-Fi, NimBLE bonds) to a dedicated "muse_nvs" partition, so a small
 * shared "nvs" partition owned by the neighbouring firmware (e.g.
 * CrossPoint's 0x5000 partition on the reTerminal Sticky, already full
 * of factory/CrossPoint/Wi-Fi entries) is never written or erased, and
 * pairing cannot fail with ESP_ERR_NVS_NOT_ENOUGH_SPACE.
 *
 * Same linker --wrap mechanism as the WG1200 board
 * (wxm_boot_mgr.c); generalised behind a Kconfig switch. If the
 * muse_nvs partition is absent from the flashed table (old table not
 * yet updated), fall back to the default partition so the device
 * still boots and behaves as before.
 */
#include <stdbool.h>
#include <string.h>

#include "esp_log.h"
#include "esp_partition.h"
#include "muse_nvs_isolation.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#if CONFIG_NVS_ENCRYPTION
#error "muse_nvs is mounted in plaintext; NVS encryption isn't supported with CONFIG_MUSE_NVS_ISOLATED"
#endif

static const char *TAG = "muse_nvs";
#define MUSE_NVS_PART "muse_nvs"

bool muse_nvs_present(void)
{
    static int present = -1;
    if (present < 0) {
        present = esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
                                           ESP_PARTITION_SUBTYPE_DATA_NVS,
                                           MUSE_NVS_PART) != NULL;
        if (!present) {
            ESP_LOGW(TAG, "no %s partition in table; using default nvs", MUSE_NVS_PART);
        }
    }
    return present == 1;
}

static const char *redirect(const char *partition_label)
{
    if ((!partition_label || strcmp(partition_label, NVS_DEFAULT_PART_NAME) == 0) &&
        muse_nvs_present()) {
        return MUSE_NVS_PART;
    }
    return partition_label;
}

esp_err_t __real_nvs_flash_init(void);
esp_err_t __real_nvs_flash_init_partition(const char *partition_label);
esp_err_t __real_nvs_flash_erase(void);
esp_err_t __real_nvs_open(const char *name, nvs_open_mode_t open_mode, nvs_handle_t *out_handle);
esp_err_t __real_nvs_open_from_partition(const char *part_name, const char *name,
                                         nvs_open_mode_t open_mode, nvs_handle_t *out_handle);

esp_err_t __wrap_nvs_flash_init_partition(const char *partition_label)
{
    return __real_nvs_flash_init_partition(redirect(partition_label));
}

esp_err_t __wrap_nvs_flash_init(void)
{
    return __wrap_nvs_flash_init_partition(NVS_DEFAULT_PART_NAME);
}

esp_err_t __wrap_nvs_flash_erase(void)
{
    if (muse_nvs_present()) {
        ESP_LOGW(TAG, "erasing isolated %s partition (shared nvs untouched)", MUSE_NVS_PART);
        return nvs_flash_erase_partition(MUSE_NVS_PART);
    }
    return __real_nvs_flash_erase();
}

esp_err_t __wrap_nvs_open_from_partition(const char *part_name, const char *name,
                                         nvs_open_mode_t open_mode, nvs_handle_t *out_handle)
{
    return __real_nvs_open_from_partition(redirect(part_name), name, open_mode, out_handle);
}

esp_err_t __wrap_nvs_open(const char *name, nvs_open_mode_t open_mode, nvs_handle_t *out_handle)
{
    return __wrap_nvs_open_from_partition(NVS_DEFAULT_PART_NAME, name, open_mode, out_handle);
}
