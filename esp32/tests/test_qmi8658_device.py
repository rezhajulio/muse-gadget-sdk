# Copyright (c) Meta Platforms, Inc. and affiliates.
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Run the QMI8658 accel/gyro/orientation driver's task and device callbacks
against a fake chip on a fake I2C bus: subscriptions start afresh, the chip is
switched off whatever the bus does, an idle gadget gets no wakeups, and reads
answer only for open devices."""
from pathlib import Path
import os
import shlex
import subprocess
import sys
import tempfile
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parent))   # its helpers, also when run from esp32/ as tests.<module>
from host_sanitizers import sanitizer_flags  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / 'components/muse/boards'

FREERTOS = '''#pragma once
#include <stdint.h>
typedef int portMUX_TYPE;
typedef unsigned TickType_t;
typedef void *TaskHandle_t;
typedef int BaseType_t;
#define portMUX_INITIALIZER_UNLOCKED 0
void fake_enter_critical(portMUX_TYPE *m);
void fake_exit_critical(portMUX_TYPE *m);
#define taskENTER_CRITICAL(x) fake_enter_critical(x)
#define taskEXIT_CRITICAL(x) fake_exit_critical(x)
#define pdMS_TO_TICKS(x) ((TickType_t)(x))
#define pdPASS 1
#define pdTRUE 1
#define portMAX_DELAY UINT32_MAX
void vTaskDelay(TickType_t ticks);
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t ticks);
void xTaskNotifyGive(TaskHandle_t task);
BaseType_t xTaskCreateWithCaps(void (*f)(void *), const char *name, uint32_t stack, void *arg,
                               unsigned priority, TaskHandle_t *out, uint32_t caps);
'''
FAKES = {
    'esp_attr.h': '#define EXT_RAM_BSS_ATTR\n',
    'esp_heap_caps.h': '#define MALLOC_CAP_SPIRAM 1\n#define MALLOC_CAP_8BIT 2\n',
    'esp_log.h': '#pragma once\n#include <stdio.h>\n#define ESP_LOGE(tag,...) ((void)(tag), (void)fprintf(stderr,__VA_ARGS__), (void)fputc(10,stderr))\n#define ESP_LOGW ESP_LOGE\n#define ESP_LOGI ESP_LOGE\n',
    'esp_timer.h': '#pragma once\n#include <stdint.h>\nint64_t esp_timer_get_time(void);\n',
    'freertos/FreeRTOS.h': FREERTOS,
    'freertos/semphr.h': '''#pragma once
#include "FreeRTOS.h"
typedef void *SemaphoreHandle_t;
typedef struct { int taken; } StaticSemaphore_t;
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *buf);
BaseType_t xSemaphoreTake(SemaphoreHandle_t m, TickType_t ticks);
BaseType_t xSemaphoreGive(SemaphoreHandle_t m);
''',
    'freertos/task.h': '#include "FreeRTOS.h"\n',
    'freertos/idf_additions.h': '#include "FreeRTOS.h"\n',
    'driver/i2c_master.h': '''#pragma once
#include <stddef.h>
#include <stdint.h>
typedef void *i2c_master_bus_handle_t;
typedef void *i2c_master_dev_handle_t;
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL (-1)
#define I2C_ADDR_BIT_LEN_7 7
typedef struct { int dev_addr_length, device_address, scl_speed_hz; } i2c_device_config_t;
esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t bus, const i2c_device_config_t *cfg, i2c_master_dev_handle_t *out);
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t dev);
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t dev, const uint8_t *tx, size_t tn, int timeout);
esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t dev, const uint8_t *tx, size_t tn, uint8_t *rx, size_t rn, int timeout);
const char *esp_err_to_name(esp_err_t err);
''',
}

HARNESS = r'''
#include <math.h>
#include <setjmp.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/semphr.h"
#include "qmi8658_device.c"

static const char *mode;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "%s: line %d: CHECK(%s) failed\n", mode, __LINE__, #c); exit(1); } } while (0)

#define BUS ((void *)1)
#define DEV ((void *)2)

/* ---- The fake chip on the fake bus ---- */
static int adds, removes;
static uint8_t ctrl7;              /* the chip's CTRL7: 3 is accel and gyro sampling */
static bool resetting;             /* a soft reset under way: its settle isn't a poll */
static bool fail_id;               /* WHO_AM_I's read fails */
static uint8_t id_value = 5;
static int fail_off;               /* CTRL7 0 writes that fail without reaching the chip */
static int fail_on_landed;         /* CTRL7 3 writes that report failure but land */
static int off_writes, data_reads, status_reads;
static bool fail_status;           /* STATUS0's read fails (the bus) */
static uint8_t status_value = 0x03;
static int16_t raw[6];
static void (*on_data_read)(void);
static int64_t clock_us = 1000000;
static bool in_critical;
static int registered;

int64_t esp_timer_get_time(void) { return clock_us; }
void fake_enter_critical(portMUX_TYPE *m) { (void)m; CHECK(!in_critical); in_critical = true; }
void fake_exit_critical(portMUX_TYPE *m) { (void)m; CHECK(in_critical); in_critical = false; }
const char *esp_err_to_name(esp_err_t err) { (void)err; return "fake"; }

esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t bus, const i2c_device_config_t *cfg, i2c_master_dev_handle_t *out) {
    CHECK(bus == BUS && cfg->device_address == 0x6b); adds++; *out = DEV; return ESP_OK;
}
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t dev) { CHECK(dev == DEV); removes++; return ESP_OK; }
esp_err_t i2c_master_transmit(i2c_master_dev_handle_t dev, const uint8_t *tx, size_t tn, int timeout) {
    CHECK(dev == DEV && tn == 2 && timeout > 0 && !in_critical);
    if (tx[0] == 0x60) {
        CHECK(tx[1] == 0xb0); resetting = true; ctrl7 = 0;
    } else if (tx[0] == 0x08) {
        if (tx[1] == 0) {
            off_writes++;
            if (fail_off > 0) { fail_off--; return ESP_FAIL; }
        }
        ctrl7 = tx[1];
        if (tx[1] == 3 && fail_on_landed > 0) { fail_on_landed--; return ESP_FAIL; }
    }
    return ESP_OK;
}
esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t dev, const uint8_t *tx, size_t tn, uint8_t *rx, size_t rn, int timeout) {
    CHECK(dev == DEV && tn == 1 && timeout > 0 && !in_critical);
    switch (tx[0]) {
    case 0x00: CHECK(rn == 1); if (fail_id) return ESP_FAIL; *rx = id_value; return ESP_OK;
    case 0x4d: CHECK(rn == 1); resetting = false; *rx = 0x80; return ESP_OK;
    case 0x2e: CHECK(rn == 1); status_reads++; if (fail_status) return ESP_FAIL; *rx = (ctrl7 & 3) == 3 ? status_value : 0; return ESP_OK;
    case 0x35: {
        CHECK(rn == 12 && (ctrl7 & 3) == 3);
        for (int i = 0; i < 6; i++) { rx[2 * i] = (uint8_t)raw[i]; rx[2 * i + 1] = (uint8_t)((uint16_t)raw[i] >> 8); }
        data_reads++;
        void (*hook)(void) = on_data_read;
        on_data_read = NULL;
        if (hook) hook();
        return ESP_OK;
    }
    }
    CHECK(!"unexpected register read");
    return ESP_FAIL;
}

/* ---- The fake scheduler: the task runs until its budget of waits is spent ---- */
static void (*task_fn)(void *);
static int tasks;
static jmp_buf out;
static int budget;
static int finite_waits, forever_waits;
static TickType_t last_wait;
static StaticSemaphore_t *mutex;

BaseType_t xTaskCreateWithCaps(void (*f)(void *), const char *name, uint32_t stack, void *arg,
                               unsigned priority, TaskHandle_t *o, uint32_t caps) {
    (void)name; (void)stack; (void)arg; (void)priority;
    CHECK(caps & MALLOC_CAP_SPIRAM); tasks++; task_fn = f; *o = &tasks; return pdPASS;
}
void xTaskNotifyGive(TaskHandle_t task) { CHECK(task == &tasks); }
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t *buf) { mutex = buf; return buf; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t m, TickType_t ticks) { CHECK(m == mutex && !mutex->taken && ticks == portMAX_DELAY); mutex->taken = 1; return pdTRUE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t m) { CHECK(m == mutex && mutex->taken); mutex->taken = 0; return pdTRUE; }

static void yield(TickType_t ticks) {
    CHECK(!in_critical && !(mutex && mutex->taken));
    last_wait = ticks;
    if (ticks == portMAX_DELAY) forever_waits++;
    else { finite_waits++; clock_us += (int64_t)ticks * 1000; }
    if (--budget <= 0) longjmp(out, 1);
}
void vTaskDelay(TickType_t ticks) {
    if (resetting) { clock_us += (int64_t)ticks * 1000; return; }
    yield(ticks);
}
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t ticks) { CHECK(clear == pdTRUE); yield(ticks); return 0; }

/* The task's next n waits; nothing if it doesn't exist. */
static void run(int n) {
    if (!task_fn) return;
    budget = n;
    if (!setjmp(out)) task_fn(NULL);
}
/* Until it has read n more samples from the chip. */
static void run_samples(int n) {
    int target = data_reads + n, guard = 0;
    while (data_reads < target) { run(1); CHECK(++guard < 4 * n + 20); }
}
/* Until us of fake time have passed. */
static void run_for(int64_t us) {
    int64_t target = clock_us + us;
    int guard = 0;
    while (clock_us < target) { run(1); CHECK(++guard < 1000); }
}
static void run_second(void) { run_for(1000000); }

/* ---- The registry ---- */
static int pushes[DEV_N], events[DEV_N][9];
static float last[DEV_N][7];
bool capabilities_registry_register(const capability_t *d) { CHECK(d); registered++; return true; }
void capabilities_registry_push(const capability_t *d, const float *v, int n) {
    int i = (int)(d - s_devs);
    CHECK(i >= 0 && i < DEV_N && n == d->n_fields && !in_critical);
    pushes[i]++; memcpy(last[i], v, sizeof(float) * (size_t)n);
}
void capabilities_registry_event(const capability_t *d, int e) {
    int i = (int)(d - s_devs);
    CHECK(i == DEV_ACCEL && e >= 0 && e < 9 && !in_critical); events[i][e]++;
}

static int start(int i, int rate) { return s_devs[i].start(&s_devs[i], rate); }
static void stop(int i) { s_devs[i].stop(&s_devs[i]); }
static int rd(int i, float *v) { return s_devs[i].read(&s_devs[i], v); }
static void chip(float ax, float ay, float az, float gx, float gy, float gz) {
    const float a[3] = {ax, ay, az}, g[3] = {gx, gy, gz};
    for (int i = 0; i < 3; i++) { raw[i] = (int16_t)lroundf(a[i] * 8192.f); raw[3 + i] = (int16_t)lroundf(g[i] * 32.f); }
}
static const qmi8658_device_cfg_t plain = {.bus = BUS, .addr = 0x6b, .axis = {0, 1, 2}, .sign = {1, 1, 1}};
static void reopen_orientation(void) { stop(DEV_ORIENTATION); CHECK(!start(DEV_ORIENTATION, 125)); }

int main(int argc, char **argv) {
    CHECK(argc == 2);
    mode = argv[1];
    float v[7];
    if (!strcmp(mode, "lifecycle")) {
        /* The board's frame: screen x is chip y, screen y is minus chip x. */
        const qmi8658_device_cfg_t cfg = {.bus = BUS, .addr = 0x6b, .axis = {1, 0, 2}, .sign = {1, -1, 1}};
        CHECK(qmi8658_device_register(&cfg) && registered == 3);
        chip(0.5f, 0.25f, 1.f, 10.f, 20.f, 30.f);
        CHECK(!start(DEV_ACCEL, 25) && !start(DEV_GYRO, 125));
        run_samples(125);
        CHECK(ctrl7 == 3);
        CHECK(rd(DEV_ACCEL, v) == 3 && fabsf(v[0] - 0.25f) < 1e-3f && fabsf(v[1] + 0.5f) < 1e-3f && fabsf(v[2] - 1.f) < 1e-3f);
        CHECK(rd(DEV_GYRO, v) == 3 && fabsf(v[0] - 20.f) < 0.1f && fabsf(v[1] + 10.f) < 0.1f && fabsf(v[2] - 30.f) < 0.1f);
        CHECK(pushes[DEV_ACCEL] == 25 && pushes[DEV_GYRO] == 125);
        CHECK(fabsf(last[DEV_ACCEL][0] - 0.25f) < 1e-3f);
        stop(DEV_ACCEL); stop(DEV_GYRO);
        run(2);
        CHECK(ctrl7 == 0);
        return 0;
    }
    if (!strcmp(mode, "reopen_orientation")) {
        /* Upright, swiveling right at 90 deg/s with accel open throughout. */
        CHECK(qmi8658_device_register(&plain));
        chip(0, 1, 0, 0, 90, 0);
        CHECK(!start(DEV_ACCEL, 0) && !start(DEV_ORIENTATION, 125));
        run_second();
        CHECK(rd(DEV_ORIENTATION, v) == 7 && fabsf(v[2] - 90.f) < 5.f);
        /* Closed and opened again within 200 ms, the chip running for accel:
         * no reading until a new one, and that one's yaw starts at zero. */
        stop(DEV_ORIENTATION);
        run_samples(2);
        CHECK(!start(DEV_ORIENTATION, 125));
        CHECK(rd(DEV_ORIENTATION, v) < 0);
        chip(0, 1, 0, 0, 0, 0);
        run_samples(1);
        CHECK(rd(DEV_ORIENTATION, v) == 7 && fabsf(v[2]) < 1.f);
        CHECK(fabsf(last[DEV_ORIENTATION][2]) < 1.f);
        /* Closed and opened again before the task looked. */
        chip(0, 1, 0, 0, 90, 0);
        run_second();
        CHECK(rd(DEV_ORIENTATION, v) == 7 && fabsf(v[2] - 90.f) < 5.f);
        reopen_orientation();
        chip(0, 1, 0, 0, 0, 0);
        run_samples(1);
        CHECK(rd(DEV_ORIENTATION, v) == 7 && fabsf(v[2]) < 1.f);
        /* Closed and opened again while a sample was being read: the old
         * subscription's attitude reaches neither the new one nor dev_read. */
        chip(0, 1, 0, 0, 90, 0);
        run_second();
        CHECK(rd(DEV_ORIENTATION, v) == 7 && fabsf(v[2] - 90.f) < 5.f);
        int before = pushes[DEV_ORIENTATION];
        on_data_read = reopen_orientation;
        run_samples(1);
        CHECK(pushes[DEV_ORIENTATION] == before && rd(DEV_ORIENTATION, v) < 0);
        chip(0, 1, 0, 0, 0, 0);
        run_samples(1);
        CHECK(pushes[DEV_ORIENTATION] == before + 1 && fabsf(last[DEV_ORIENTATION][2]) < 1.f);
        return 0;
    }
    if (!strcmp(mode, "reopen_accel")) {
        /* Face up and still, the gyro keeping the chip running. A tap is
         * told 0.4 s later, once no second one followed. */
        CHECK(qmi8658_device_register(&plain));
        chip(0, 0, 1, 0, 0, 0);
        CHECK(!start(DEV_GYRO, 0) && !start(DEV_ACCEL, 0));
        run_samples(10);
        chip(0, 0, 1.9f, 0, 0, 0); run_samples(1);
        chip(0, 0, 1, 0, 0, 0); run_samples(60);
        CHECK(events[DEV_ACCEL][0] == 1);
        /* The same tap, then accel closed and opened again before it was
         * told: the new subscription has nothing pending. */
        chip(0, 0, 1.9f, 0, 0, 0); run_samples(1);
        chip(0, 0, 1, 0, 0, 0); run_samples(8);
        CHECK(events[DEV_ACCEL][0] == 1);
        stop(DEV_ACCEL);
        run_samples(2);
        CHECK(!start(DEV_ACCEL, 0));
        run_samples(60);
        CHECK(events[DEV_ACCEL][0] == 1);
        return 0;
    }
    if (!strcmp(mode, "switch_off")) {
        CHECK(qmi8658_device_register(&plain));
        chip(0, 0, 1, 0, 0, 0);
        CHECK(!start(DEV_ACCEL, 10));
        run_samples(3);
        CHECK(ctrl7 == 3);
        /* The last close's switch-off fails twice on the shared bus: tried
         * again, later each time, until it lands; then no more wakeups. */
        int writes = off_writes;
        fail_off = 2;
        stop(DEV_ACCEL);
        run(1);
        CHECK(ctrl7 == 3 && last_wait != portMAX_DELAY);
        TickType_t first = last_wait;
        run(1);
        CHECK(ctrl7 == 3 && last_wait > first && last_wait != portMAX_DELAY);
        run(4);
        CHECK(ctrl7 == 0 && off_writes == writes + 3 && last_wait == portMAX_DELAY);
        /* A device opened while the switch-off is still failing gets the
         * chip set up again. */
        fail_off = 1;
        CHECK(!start(DEV_ACCEL, 10));
        run_samples(2);
        stop(DEV_ACCEL);
        run(1);
        CHECK(ctrl7 == 3);
        CHECK(!start(DEV_ACCEL, 10));
        run_samples(2);
        CHECK(ctrl7 == 3 && rd(DEV_ACCEL, v) == 3);
        stop(DEV_ACCEL);
        run(2);
        CHECK(ctrl7 == 0);
        return 0;
    }
    if (!strcmp(mode, "start_fail_off")) {
        /* Setting up reported a failure, but its CTRL7 write had landed:
         * once nothing is open the chip is switched off all the same. */
        CHECK(qmi8658_device_register(&plain));
        fail_on_landed = 1;
        CHECK(!start(DEV_ACCEL, 10));
        run(1);
        CHECK(ctrl7 == 3);
        stop(DEV_ACCEL);
        run(2);
        CHECK(ctrl7 == 0);
        return 0;
    }
    if (!strcmp(mode, "boot_off")) {
        /* A restart left the chip sampling: registration switches it off. */
        ctrl7 = 3;
        CHECK(qmi8658_device_register(&plain));
        run(2);
        CHECK(ctrl7 == 0);
        return 0;
    }
    if (!strcmp(mode, "boot_off_retry")) {
        ctrl7 = 3;
        fail_off = 1;
        CHECK(qmi8658_device_register(&plain));
        run(3);
        CHECK(ctrl7 == 0 && last_wait == portMAX_DELAY);
        return 0;
    }
    if (!strcmp(mode, "idle")) {
        /* No app, no device: the chip off and no wakeups for the IMU. */
        CHECK(qmi8658_device_register(&plain));
        run(3);
        CHECK(finite_waits == 0 && ctrl7 == 0);
        CHECK(!start(DEV_GYRO, 25));
        run_samples(3);
        stop(DEV_GYRO);
        finite_waits = forever_waits = 0;
        run(3);
        CHECK(ctrl7 == 0 && finite_waits == 0 && forever_waits == 3);
        return 0;
    }
    if (!strcmp(mode, "read_open")) {
        /* dev_read answers only for an open device, so muse_apps_dev's
         * dev_read starts one that isn't, and a closed one has no reading. */
        CHECK(qmi8658_device_register(&plain));
        chip(0, 0, 1, 0, 0, 45);
        CHECK(!start(DEV_ACCEL, 0));
        run_samples(3);
        CHECK(rd(DEV_ACCEL, v) == 3);
        CHECK(rd(DEV_GYRO, v) < 0 && rd(DEV_ORIENTATION, v) < 0);
        CHECK(!start(DEV_GYRO, 25));
        run_samples(1);
        CHECK(rd(DEV_GYRO, v) == 3 && fabsf(v[2] - 45.f) < 0.1f);
        stop(DEV_ACCEL);
        CHECK(rd(DEV_ACCEL, v) < 0);
        stop(DEV_GYRO);
        CHECK(rd(DEV_GYRO, v) < 0);
        return 0;
    }
    if (!strcmp(mode, "drdy")) {
        /* Each sensor only when its own data-ready bit says it's new. */
        CHECK(qmi8658_device_register(&plain));
        chip(0, 0, 1, 0, 0, 0);
        CHECK(!start(DEV_ACCEL, 125) && !start(DEV_GYRO, 125));
        run_samples(2);
        int a = pushes[DEV_ACCEL], g = pushes[DEV_GYRO];
        status_value = 0x01;
        run_samples(5);
        CHECK(pushes[DEV_ACCEL] == a + 5 && pushes[DEV_GYRO] == g);
        status_value = 0x02;
        run_samples(5);
        CHECK(pushes[DEV_ACCEL] == a + 5 && pushes[DEV_GYRO] == g + 5);
        return 0;
    }
    if (!strcmp(mode, "rate_change")) {
        /* Accel open at 1 Hz while gyro, also open, changes its rate every
         * 500 ms (dev_open again on an open device): accel keeps its pace. */
        CHECK(qmi8658_device_register(&plain));
        chip(0, 0, 1, 0, 0, 0);
        CHECK(!start(DEV_ACCEL, 1) && !start(DEV_GYRO, 25));
        run_samples(1);
        int a = pushes[DEV_ACCEL], g[8];
        for (int k = 0; k < 8; k++) {
            CHECK(!start(DEV_GYRO, k % 2 ? 25 : 50));
            int before = pushes[DEV_GYRO];
            run_for(500000);
            g[k] = pushes[DEV_GYRO] - before;
        }
        CHECK(pushes[DEV_ACCEL] - a >= 3 && pushes[DEV_ACCEL] - a <= 5);
        for (int k = 0; k < 8; k += 2) CHECK(g[k] > g[k + 1] * 3 / 2);   /* and gyro follows its rates */
        return 0;
    }
    if (!strcmp(mode, "bus_error")) {
        /* Reads failing on the bus while a device is open: polled at the
         * chip's rate, not retried as fast as a sample not yet ready. */
        CHECK(qmi8658_device_register(&plain));
        CHECK(!start(DEV_ACCEL, 0));
        run_samples(2);
        fail_status = true;
        status_reads = 0;
        run_second();
        CHECK(status_reads > 100 && status_reads <= 150);
        fail_status = false;
        run_samples(1);
        CHECK(rd(DEV_ACCEL, v) == 3);
        return 0;
    }
    if (!strcmp(mode, "register")) {
        /* What fails to register leaves nothing behind on the bus. */
        fail_id = true;
        CHECK(!qmi8658_device_register(&plain) && adds == removes && !registered);
        fail_id = false;
        id_value = 6;
        CHECK(!qmi8658_device_register(&plain) && adds == removes && !registered);
        id_value = 5;
        qmi8658_device_cfg_t bad = plain;
        bad.axis[1] = 3;
        CHECK(!qmi8658_device_register(&bad) && adds == removes && !registered);
        bad = plain;
        bad.sign[2] = 0;
        CHECK(!qmi8658_device_register(&bad) && adds == removes && !registered);
        bad = plain;
        bad.bus = NULL;
        CHECK(!qmi8658_device_register(&bad) && !registered);
        CHECK(!qmi8658_device_register(NULL) && !registered);
        CHECK(qmi8658_device_register(&plain) && registered == 3 && adds == removes + 1);
        return 0;
    }
    CHECK(!"unknown mode");
    return 1;
}
'''

MODES = ('lifecycle', 'reopen_orientation', 'reopen_accel', 'switch_off', 'start_fail_off', 'boot_off',
         'boot_off_retry', 'idle', 'read_open', 'drdy', 'rate_change', 'bus_error', 'register')


class Qmi8658DeviceTest(unittest.TestCase):
    def test_subscriptions_switch_off_idle_and_reads(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name, text in FAKES.items():
                p = root / name
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_text(text)
            (root / 'harness.c').write_text(HARNESS)
            binary = root / 'harness'
            command = [*shlex.split(os.environ.get('CC', 'cc')), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                       '-Wno-unused-parameter', *sanitizer_flags(),
                       '-I', str(root), '-I', str(BOARD),
                       '-I', str(ROOT / 'components/capabilities_registry/include'),
                       str(root / 'harness.c'), str(BOARD / 'imu_events.c'), '-lm', '-o', str(binary)]
            compiled = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(compiled.returncode, 0, compiled.stderr)
            for case in MODES:
                with self.subTest(case=case):
                    ran = subprocess.run([str(binary), case], capture_output=True, text=True, timeout=60)
                    self.assertEqual(ran.returncode, 0, ran.stderr[-2000:])


if __name__ == '__main__':
    unittest.main()
