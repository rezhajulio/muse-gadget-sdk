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

#include "muse_dualboot.h"

#include <string.h>
#include "driver/gpio.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "muse_restart.h"

static const char *TAG = "muse_dualboot";

/* reTerminal Sticky side keys (board_reterminal_sticky.c): up GPIO5,
 * down GPIO6, both active low with pull-ups. */
#define KEY_UP GPIO_NUM_5
#define KEY_DOWN GPIO_NUM_6
#define HOLD_MS 2000
#define POLL_MS 50
#define PARK_MS 5000

const esp_partition_t *muse_dualboot_foreign_slot(char *desc_project, unsigned desc_cap)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    if (!running || !next || next == running) return NULL;
    esp_app_desc_t desc;
    if (esp_ota_get_partition_description(next, &desc) != ESP_OK) return NULL;
    const esp_app_desc_t *mine = esp_app_get_description();
    if (mine && strcmp(desc.project_name, mine->project_name) == 0) return NULL;
    if (desc_project && desc_cap) {
        strlcpy(desc_project, desc.project_name, desc_cap);
    }
    return next;
}

bool muse_dualboot_ota_blocked(void)
{
    char project[sizeof(((esp_app_desc_t *)0)->project_name)];
    const esp_partition_t *foreign = muse_dualboot_foreign_slot(project, sizeof(project));
    if (foreign) {
        ESP_LOGW(TAG, "OTA refused: other slot '%s' holds foreign firmware '%s'",
                 foreign->label, project);
    }
    return foreign != NULL;
}

bool muse_dualboot_live_table_v3(void)
{
    const esp_partition_t *app0 = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, "app0");
    const esp_partition_t *app1 = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, "app1");
    const esp_partition_t *nvs = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, "muse_nvs");
    const esp_partition_t *otadata = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, "otadata");
    return app0 && app1 && nvs && otadata &&
           app0->address == MUSE_DUALBOOT_TABLE_V3_APP0_ADDR &&
           app0->size == MUSE_DUALBOOT_TABLE_V3_APP_SIZE &&
           app1->address == MUSE_DUALBOOT_TABLE_V3_APP1_ADDR &&
           app1->size == MUSE_DUALBOOT_TABLE_V3_APP_SIZE &&
           nvs->address == MUSE_DUALBOOT_TABLE_V3_NVS_ADDR &&
           nvs->size == MUSE_DUALBOOT_TABLE_V3_NVS_SIZE &&
           otadata->address == MUSE_DUALBOOT_TABLE_V3_OTADATA_ADDR;
}

bool muse_dualboot_staged_update_allowed(const muse_dualboot_staged_check_t *check,
                                         const char **reason)
{
    bool ok = muse_dualboot_staged_check_ok(check, reason);
    if (!ok) {
        ESP_LOGW(TAG, "staged update refused: %s", reason && *reason ? *reason : "?");
    }
    return ok;
}

esp_err_t muse_dualboot_switch(void)
{
    char project[sizeof(((esp_app_desc_t *)0)->project_name)];
    const esp_partition_t *foreign = muse_dualboot_foreign_slot(project, sizeof(project));
    if (!foreign) {
        ESP_LOGW(TAG, "switch requested but no foreign firmware in the other slot");
        return ESP_ERR_NOT_FOUND;
    }
    esp_err_t err = esp_ota_set_boot_partition(foreign);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition('%s') failed: %s",
                 foreign->label, esp_err_to_name(err));
        return err;
    }
    ESP_LOGW(TAG, "boot partition set to '%s' (%s @0x%lx); restarting",
             foreign->label, project, (unsigned long)foreign->address);
    muse_restart_soon(MUSE_RESTART_OTHER);
    return ESP_OK;
}

static bool combo_held(void)
{
    return gpio_get_level(KEY_UP) == 0 && gpio_get_level(KEY_DOWN) == 0;
}

void muse_dualboot_boot_check(void)
{
    char project[sizeof(((esp_app_desc_t *)0)->project_name)];
    const esp_partition_t *foreign = muse_dualboot_foreign_slot(project, sizeof(project));
    if (!foreign) return;
    ESP_LOGI(TAG, "dual boot: other slot '%s' holds '%s'; OTA self-update disabled, "
                  "Settings > Switch firmware available", foreign->label, project);

    const gpio_config_t keys = {
        .pin_bit_mask = BIT64(KEY_UP) | BIT64(KEY_DOWN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    if (gpio_config(&keys) != ESP_OK || !combo_held()) return;

    ESP_LOGW(TAG, "side keys held at boot: keep holding %d ms to switch to '%s'",
             HOLD_MS, project);
    for (int held = 0; held < HOLD_MS; held += POLL_MS) {
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        if (!combo_held()) {
            ESP_LOGI(TAG, "side keys released early; staying in Muse");
            return;
        }
    }
    ESP_LOGW(TAG, "deliberate %d ms hold: switching firmware", HOLD_MS);
    if (muse_dualboot_switch() == ESP_OK) {
        /* muse_restart_soon runs on its own task; park here so app_main
         * does not race ahead into UI/radio init before the restart.
         * Bounded: if the restart never lands, continue normal boot
         * instead of hanging forever — otadata already points at the
         * other slot, so the next boot retries the switch. */
        for (int waited = 0; waited < PARK_MS; waited += 1000) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
        ESP_LOGW(TAG, "restart did not land within %d ms; continuing boot "
                      "(otadata already set, next boot switches)", PARK_MS);
    }
}
