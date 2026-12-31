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

/*
 * A QST QMI8658 on a board's I2C bus, as the well-known devices accel, gyro
 * and orientation (components/capabilities_registry,
 * components/muse_apps/sdk/api/api.json). One per gadget.
 */

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    i2c_master_bus_handle_t bus;
    uint8_t addr;       /* 0x6b, or 0x6a with SA0 low */
    /* The screen's frame (x right, y up, z out of the screen) in the chip's
     * axes: screen axis i is chip axis axis[i] (0 x, 1 y, 2 z) times sign[i]
     * (1 or -1). Gyro rates follow the same axes. */
    uint8_t axis[3];
    int8_t sign[3];
} qmi8658_device_cfg_t;

/*
 * At start-up, once the bus is up: checks that a QMI8658 answers (WHO_AM_I),
 * switches it off (a restart can leave it sampling) and registers its three
 * devices. The chip stays off until an app opens a device. False, with a log
 * line, for a bad cfg or if there's no QMI8658 there; boot carries on.
 */
bool qmi8658_device_register(const qmi8658_device_cfg_t *cfg);

#ifdef __cplusplus
}
#endif
