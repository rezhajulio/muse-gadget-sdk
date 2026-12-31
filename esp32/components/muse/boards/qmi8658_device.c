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

/*
 * A QMI8658 as the devices accel, gyro and orientation (qmi8658_device.h).
 *
 * Register programming follows qmi8658_motion.c (checked against Waveshare's
 * SensorLib examples): WHO_AM_I 0x05, little-endian auto-increment. Here the
 * chip runs accel +/-4 g and gyro +/-1024 deg/s at 125 Hz while any device
 * is open, and is switched off when none is. Orientation is the same
 * gravity-corrected gyro integration as bmi270_device.c; accel events come
 * from imu_events.c.
 *
 * The polling task starts with the first device opened and, with none open
 * and the chip off, waits for the next open: an idle gadget gets no wakeups
 * from it. Each device opened afresh starts its own state again (yaw at zero,
 * no gesture pending), and nothing from before a close reaches the next
 * subscriber.
 */

#include "qmi8658_device.h"

#include <math.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "capabilities_registry.h"
#include "imu_events.h"

static const char *TAG = "qmi8658";

#define ODR_HZ 125
#define ACC_G_LSB (4.0f / 32768.0f)       /* +/-4 g */
#define GYR_DPS_LSB (1024.0f / 32768.0f)  /* +/-1024 deg/s */
#define POLL_US 7000                      /* a bit faster than the chip's 125 Hz... */
#define RETRY_US 2000                     /* ...and again this soon when nothing was new */
#define START_RETRY_MS 500
#define OFF_RETRY_MS 100                  /* a failed switch-off: again after this, doubling... */
#define OFF_RETRY_SHIFT 5                 /* ...up to 3.2 s */
#define FRESH_US 200000
#define FUSION_KP 2.f
#define FUSION_KI 0.5f
#define FUSION_BIAS_LIMIT 0.17453292f
#define FUSION_BIAS_DT 0.05f
#define FUSION_BIAS_ERR 0.05f

enum { DEV_ACCEL, DEV_GYRO, DEV_ORIENTATION, DEV_N };

typedef struct {
    bool on[DEV_N];
    int rate[DEV_N];
    uint32_t epoch[DEV_N];   /* counts starts from stopped: each a new subscription */
} want_t;

typedef struct {
    qmi8658_device_cfg_t cfg;
    i2c_master_dev_handle_t dev;
    TaskHandle_t task;
    /* Under s_lock. */
    want_t want;
    float acc[3], gyr[3], orientation[7];
    int64_t acc_us, gyr_us, orientation_us;
    /* The task's own (registration's before the task exists). */
    want_t applied;          /* the subscriptions the state below belongs to */
    bool powered;            /* the sensors may be on: switched off once nothing is open */
    bool running;            /* set up since nothing was last open */
    unsigned off_failures;   /* switch-offs failed in a row */
    int64_t next_us;         /* the next poll */
    int phase[DEV_N];
    float q[4], bias[3];
    int64_t fusion_us;
    bool fusion_has_accel;   /* accel sampled since orientation started */
    imu_events_t events;
    bool logged_first;
} imu_t;

static EXT_RAM_BSS_ATTR imu_t s;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
/* Held while a sample is published, so a stop waits for one under way. */
static StaticSemaphore_t s_publish_buf;
static SemaphoreHandle_t s_publish;

static int imu_read(const capability_t *dev, float *values);
static int imu_start(const capability_t *dev, int rate_hz);
static void imu_stop(const capability_t *dev);

static const capability_field_t s_accel_fields[] = {
    {"x", "g", -4, 4}, {"y", "g", -4, 4}, {"z", "g", -4, 4},
};
static const char *const s_accel_events[] = {"tap", "double_tap", "shake", "face_up", "face_down",
                                             "tilt_left", "tilt_right", "upright", "upside_down"};
static const capability_field_t s_gyro_fields[] = {
    {"x", "deg/s", -1024, 1024}, {"y", "deg/s", -1024, 1024}, {"z", "deg/s", -1024, 1024},
};
static const capability_field_t s_orientation_fields[] = {
    {"roll", "deg", -180, 180}, {"pitch", "deg", -90, 90}, {"yaw", "deg", -180, 180},
    {"qw", "", -1, 1}, {"qx", "", -1, 1}, {"qy", "", -1, 1}, {"qz", "", -1, 1},
};

static const capability_t s_devs[DEV_N] = {
    [DEV_ACCEL] = {
        .name = "accel",
        .desc = "Accelerometer (QMI8658), in g, in the screen's frame: x right, y up, z out of the screen. "
                "Held orientations use the top of the display as 12 o'clock: tilt_left at 9, tilt_right at 3, "
                "upright at 12, upside_down at 6. Face up and down refer to the glass facing the ceiling or floor.",
        .fields = s_accel_fields, .n_fields = 3, .rate = ODR_HZ,
        .events = s_accel_events, .n_events = 9,
        .read = imu_read, .start = imu_start, .stop = imu_stop,
    },
    [DEV_GYRO] = {
        .name = "gyro",
        .desc = "Gyroscope (QMI8658), in degrees a second about accel's axes.",
        .fields = s_gyro_fields, .n_fields = 3, .rate = ODR_HZ,
        .read = imu_read, .start = imu_start, .stop = imu_stop,
    },
    [DEV_ORIENTATION] = {
        .name = "orientation",
        .desc = "QMI8658 screen attitude from accel and gyro. Degrees about intrinsic Y (yaw), X (pitch), then "
                "Z (roll). Roll is positive toward 9 o'clock, pitch positive with glass toward the floor, yaw "
                "positive when swiveling right. Yaw starts at zero, can drift, and resets when orientation "
                "recovers from a sample gap or when measured gravity points opposite the estimate. Use the unit "
                "quaternion (w,x,y,z; screen to reference frame) near face up or down, where roll and yaw are "
                "coupled.",
        .fields = s_orientation_fields, .n_fields = 7, .rate = ODR_HZ,
        .read = imu_read, .start = imu_start, .stop = imu_stop,
    },
};

static esp_err_t read_regs(uint8_t reg, uint8_t *data, size_t n)
{
    return i2c_master_transmit_receive(s.dev, &reg, 1, data, n, 20);
}

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    uint8_t data[] = {reg, value};
    return i2c_master_transmit(s.dev, data, sizeof(data), 20);
}

static bool any(const want_t *w)
{
    return w->on[DEV_ACCEL] || w->on[DEV_GYRO] || w->on[DEV_ORIENTATION];
}

static bool same(const want_t *a, const want_t *b)
{
    for (int i = 0; i < DEV_N; i++) {
        if (a->on[i] != b->on[i] || a->rate[i] != b->rate[i] || a->epoch[i] != b->epoch[i]) return false;
    }
    return true;
}

static bool chip_start(void)
{
    s.powered = true;   /* from the first write on, it may be left sampling */
    uint8_t id = 0;
    if (read_regs(0x00, &id, 1) != ESP_OK || id != 5) return false;
    if (write_reg(0x60, 0xb0) != ESP_OK) return false;   /* reset */
    vTaskDelay(pdMS_TO_TICKS(20));
    uint8_t result = 0;
    if (read_regs(0x4d, &result, 1) != ESP_OK || result != 0x80) return false;
    if (write_reg(0x02, 0x40) != ESP_OK) return false;   /* CTRL1: address auto-increment */
    if (write_reg(0x03, 0x16) != ESP_OK) return false;   /* CTRL2: accel +/-4 g, 125 Hz */
    if (write_reg(0x04, 0x66) != ESP_OK) return false;   /* CTRL3: gyro +/-1024 deg/s, 125 Hz */
    if (write_reg(0x08, 0x03) != ESP_OK) return false;   /* CTRL7: accel + gyro on */
    memset(&s.applied, 0, sizeof(s.applied));   /* every open device starts afresh */
    s.next_us = 0;
    s.off_failures = 0;
    ESP_LOGI(TAG, "running at %d Hz", ODR_HZ);
    return true;
}

/* Nothing open: the sensors off, and how long to wait. Until the next open
 * once they are; a failed switch-off (the bus is shared) is tried again,
 * soon at first and then less often, rather than leaving the chip running. */
static TickType_t chip_idle(void)
{
    s.running = false;   /* the next open sets the chip up again, whatever it's in */
    memset(&s.applied, 0, sizeof(s.applied));
    if (!s.powered) return portMAX_DELAY;
    esp_err_t err = write_reg(0x08, 0);   /* CTRL7: accel and gyro off */
    if (err != ESP_OK) {
        unsigned n = s.off_failures++;
        if (n % 16 == 0) ESP_LOGW(TAG, "switching off failed (%s); trying again", esp_err_to_name(err));
        return pdMS_TO_TICKS(OFF_RETRY_MS) << (n < OFF_RETRY_SHIFT ? n : OFF_RETRY_SHIFT);
    }
    s.powered = false;
    s.off_failures = 0;
    ESP_LOGI(TAG, "off");
    return portMAX_DELAY;
}

/* A device opened since the last look starts afresh: accel with no gesture
 * pending, orientation levelled again with yaw at zero. Only a device whose
 * subscription or rate changed starts its thinning again; the others keep
 * their pace. */
static void apply(const want_t *w)
{
    for (int i = 0; i < DEV_N; i++) {
        if (w->on[i] != s.applied.on[i] || w->epoch[i] != s.applied.epoch[i] || w->rate[i] != s.applied.rate[i])
            s.phase[i] = 0;
        if (!w->on[i] || (s.applied.on[i] && w->epoch[i] == s.applied.epoch[i])) continue;
        if (i == DEV_ACCEL) imu_events_init(&s.events);
        if (i == DEV_ORIENTATION) {
            s.fusion_us = 0;
            s.fusion_has_accel = false;
            memset(s.bias, 0, sizeof(s.bias));
        }
    }
    s.applied = *w;
}

static bool due(int dev)
{
    int rate = s.applied.rate[dev];
    if (rate <= 0) return false;
    if (rate >= ODR_HZ) return true;
    s.phase[dev] += rate;
    if (s.phase[dev] < ODR_HZ) return false;
    s.phase[dev] -= ODR_HZ;
    return true;
}

static float clamp_bias(float v)
{
    if (v > FUSION_BIAS_LIMIT) return FUSION_BIAS_LIMIT;
    if (v < -FUSION_BIAS_LIMIT) return -FUSION_BIAS_LIMIT;
    return v;
}

/* Same attitude math as bmi270_device.c: world +Y up, intrinsic Y-X-Z. */
static bool attitude(int64_t now, const float a[3], const float g[3], float out[7])
{
    const float rad = 0.01745329252f;
    float length = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    bool gravity = length > 0.85f && length < 1.15f;
    float *q = s.q;
    bool seed = !s.fusion_us;
    if (!seed && gravity) {
        float w = q[0], x = q[1], y = q[2], z = q[3];
        float ux = 2 * (x * y + w * z), uy = 1 - 2 * (x * x + z * z), uz = 2 * (y * z - w * x);
        if ((a[0] * ux + a[1] * uy + a[2] * uz) / length < 0.f) seed = true;
    }
    if (seed) {
        if (!gravity) return false;
        float pitch = -atan2f(a[2], hypotf(a[0], a[1])) * 0.5f;
        float roll = atan2f(a[0], a[1]) * 0.5f;
        q[0] = cosf(pitch) * cosf(roll);
        q[1] = sinf(pitch) * cosf(roll);
        q[2] = -sinf(pitch) * sinf(roll);
        q[3] = cosf(pitch) * sinf(roll);
    } else {
        float dt = (now - s.fusion_us) * 1e-6f;
        float w = q[0], x = q[1], y = q[2], z = q[3];
        float wx = g[0] * rad + s.bias[0], wy = g[1] * rad + s.bias[1], wz = g[2] * rad + s.bias[2];
        if (gravity) {
            float ux = 2 * (x * y + w * z), uy = 1 - 2 * (x * x + z * z), uz = 2 * (y * z - w * x);
            float ex = (a[1] * uz - a[2] * uy) / length;
            float ey = (a[2] * ux - a[0] * uz) / length;
            float ez = (a[0] * uy - a[1] * ux) / length;
            wx += FUSION_KP * ex;
            wy += FUSION_KP * ey;
            wz += FUSION_KP * ez;
            float err = sqrtf(ex * ex + ey * ey + ez * ez);
            float idt = dt > FUSION_BIAS_DT ? FUSION_BIAS_DT : dt;
            if (idt > 0 && err < FUSION_BIAS_ERR) {
                s.bias[0] = clamp_bias(s.bias[0] + FUSION_KI * ex * idt);
                s.bias[1] = clamp_bias(s.bias[1] + FUSION_KI * ey * idt);
                s.bias[2] = clamp_bias(s.bias[2] + FUSION_KI * ez * idt);
            }
        }
        if (dt > 0) {
            float h = dt * 0.5f;
            q[0] += h * (-x * wx - y * wy - z * wz);
            q[1] += h * (w * wx + y * wz - z * wy);
            q[2] += h * (w * wy + z * wx - x * wz);
            q[3] += h * (w * wz + x * wy - y * wx);
            float norm = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
            for (int i = 0; i < 4; i++) q[i] /= norm;
        }
    }
    s.fusion_us = now;
    float w = q[0], x = q[1], y = q[2], z = q[3];
    out[0] = atan2f(2 * (x * y + w * z), 1 - 2 * (x * x + z * z)) / rad;
    out[1] = asinf(fmaxf(-1, fminf(1, 2 * (w * x - y * z)))) / rad;
    out[2] = atan2f(2 * (x * z + w * y), 1 - 2 * (x * x + y * y)) / rad;
    memcpy(out + 3, q, sizeof(s.q));
    return true;
}

static void to_screen(const uint8_t *data, float scale, float out[3])
{
    int16_t v[3];
    for (int i = 0; i < 3; i++)
        v[i] = (int16_t)((uint16_t)data[2 * i] | (uint16_t)data[2 * i + 1] << 8);
    for (int i = 0; i < 3; i++) out[i] = s.cfg.sign[i] * v[s.cfg.axis[i]] * scale;
}

/* One poll, and how soon the next: sooner when nothing was new yet. What's
 * new goes to the devices still subscribed as they were when the state was
 * set up for them. */
static int64_t sample(int64_t now)
{
    bool orient = s.applied.on[DEV_ORIENTATION];
    if (orient && s.fusion_us && now - s.fusion_us >= FRESH_US) {
        s.fusion_us = 0;   /* motion during the gap is unknown: level again */
        s.fusion_has_accel = false;
    }
    uint8_t status = 0, data[12];
    if (read_regs(0x2e, &status, 1) != ESP_OK) return POLL_US;
    if (!(status & 0x03)) return RETRY_US;
    if (read_regs(0x35, data, sizeof(data)) != ESP_OK) return POLL_US;
    bool new_acc = status & 0x01, new_gyr = status & 0x02;   /* STATUS0: aDA, gDA */
    float a[3], g[3];
    to_screen(data, ACC_G_LSB, a);
    to_screen(data + 6, GYR_DPS_LSB, g);
    if (!s.logged_first) {
        s.logged_first = true;
        ESP_LOGI(TAG, "first sample accel %.2f %.2f %.2f g gyro %.1f %.1f %.1f dps",
                 a[0], a[1], a[2], g[0], g[1], g[2]);
    }
    taskENTER_CRITICAL(&s_lock);
    if (new_acc) {
        memcpy(s.acc, a, sizeof(a));
        s.acc_us = now;
    }
    if (new_gyr) {
        memcpy(s.gyr, g, sizeof(g));
        s.gyr_us = now;
    }
    taskEXIT_CRITICAL(&s_lock);
    if (new_acc) s.fusion_has_accel = orient;
    float values[7];
    bool fused = orient && new_gyr && s.fusion_has_accel && now - s.acc_us < FRESH_US &&
                 attitude(now, s.acc, g, values);
    unsigned ev = new_acc && s.applied.on[DEV_ACCEL] ? imu_events_feed(&s.events, a) : 0;

    xSemaphoreTake(s_publish, portMAX_DELAY);
    bool current[DEV_N];
    taskENTER_CRITICAL(&s_lock);
    for (int i = 0; i < DEV_N; i++)
        current[i] = s.applied.on[i] && s.want.on[i] && s.want.epoch[i] == s.applied.epoch[i];
    if (fused && current[DEV_ORIENTATION]) {
        memcpy(s.orientation, values, sizeof(values));
        s.orientation_us = now;
    }
    taskEXIT_CRITICAL(&s_lock);
    if (fused && current[DEV_ORIENTATION] && due(DEV_ORIENTATION))
        capabilities_registry_push(&s_devs[DEV_ORIENTATION], values, 7);
    if (new_acc && current[DEV_ACCEL]) {
        for (int i = 0; ev && i < s_devs[DEV_ACCEL].n_events; i++)
            if (ev & (1u << i)) capabilities_registry_event(&s_devs[DEV_ACCEL], i);
        if (due(DEV_ACCEL)) capabilities_registry_push(&s_devs[DEV_ACCEL], a, 3);
    }
    if (new_gyr && current[DEV_GYRO] && due(DEV_GYRO))
        capabilities_registry_push(&s_devs[DEV_GYRO], g, 3);
    xSemaphoreGive(s_publish);
    return POLL_US;
}

static void imu_task(void *arg)
{
    (void)arg;
    for (;;) {
        want_t w;
        taskENTER_CRITICAL(&s_lock);
        w = s.want;
        taskEXIT_CRITICAL(&s_lock);
        if (!any(&w)) {
            ulTaskNotifyTake(pdTRUE, chip_idle());   /* a start wakes it */
            continue;
        }
        if (!s.running) {
            s.running = chip_start();
            if (!s.running) {
                ESP_LOGW(TAG, "chip start failed");
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(START_RETRY_MS));
                continue;
            }
        }
        if (!same(&w, &s.applied)) apply(&w);
        int64_t now = esp_timer_get_time();
        if (now >= s.next_us) s.next_us = now + sample(now);
        int64_t wait_us = s.next_us - esp_timer_get_time();
        if (wait_us > 0) {
            TickType_t ticks = pdMS_TO_TICKS((wait_us + 999) / 1000);
            ulTaskNotifyTake(pdTRUE, ticks ? ticks : 1);   /* a start or stop wakes it sooner */
        }
    }
}

/* Made once, with the first device opened (or at registration, to finish
 * switching the chip off): starts and stops come from one task at a time
 * (the app task), after registration. Stack in PSRAM: internal RAM is the
 * tightest resource on these boards, and this task never runs with the
 * cache off. */
static bool task_ready(void)
{
    if (!s.task && xTaskCreateWithCaps(imu_task, "qmi8658", 4096, NULL, 4, &s.task,
                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        s.task = NULL;
        ESP_LOGE(TAG, "no memory for the IMU's task");
        return false;
    }
    return true;
}

static int dev_index(const capability_t *dev)
{
    for (int i = 0; i < DEV_N; i++)
        if (&s_devs[i] == dev) return i;
    return -1;
}

static int imu_read(const capability_t *dev, float *values)
{
    int i = dev_index(dev);
    if (i < 0) return -1;
    int64_t now = esp_timer_get_time();
    int n = -1;
    taskENTER_CRITICAL(&s_lock);
    if (i == DEV_ACCEL && s.want.on[i] && s.acc_us && now - s.acc_us < FRESH_US) {
        memcpy(values, s.acc, sizeof(s.acc));
        n = 3;
    } else if (i == DEV_GYRO && s.want.on[i] && s.gyr_us && now - s.gyr_us < FRESH_US) {
        memcpy(values, s.gyr, sizeof(s.gyr));
        n = 3;
    } else if (i == DEV_ORIENTATION && s.want.on[i] && s.orientation_us && now - s.orientation_us < FRESH_US) {
        memcpy(values, s.orientation, sizeof(s.orientation));
        n = 7;
    }
    taskEXIT_CRITICAL(&s_lock);
    return n;
}

static int imu_start(const capability_t *dev, int rate_hz)
{
    int i = dev_index(dev);
    if (i < 0 || !task_ready()) return -1;
    taskENTER_CRITICAL(&s_lock);
    if (!s.want.on[i]) {
        s.want.epoch[i]++;
        if (i == DEV_ORIENTATION) s.orientation_us = 0;
    }
    s.want.on[i] = true;
    s.want.rate[i] = rate_hz;
    taskEXIT_CRITICAL(&s_lock);
    xTaskNotifyGive(s.task);
    return 0;
}

static void imu_stop(const capability_t *dev)
{
    int i = dev_index(dev);
    if (i < 0) return;
    taskENTER_CRITICAL(&s_lock);
    s.want.on[i] = false;
    s.want.rate[i] = 0;
    taskEXIT_CRITICAL(&s_lock);
    /* A sample being published finishes first; later ones see the stop. */
    xSemaphoreTake(s_publish, portMAX_DELAY);
    xSemaphoreGive(s_publish);
    if (s.task) xTaskNotifyGive(s.task);
}

bool qmi8658_device_register(const qmi8658_device_cfg_t *cfg)
{
    if (!cfg || !cfg->bus) return false;
    for (int i = 0; i < 3; i++) {
        if (cfg->axis[i] > 2 || (cfg->sign[i] != 1 && cfg->sign[i] != -1)) {
            ESP_LOGE(TAG, "bad axis map");
            return false;
        }
    }
    s.cfg = *cfg;
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = cfg->addr,
        .scl_speed_hz = 400000,
    };
    if (i2c_master_bus_add_device(cfg->bus, &dev_cfg, &s.dev) != ESP_OK) {
        s.dev = NULL;
        ESP_LOGW(TAG, "no bus device at 0x%02x: no IMU devices", cfg->addr);
        return false;
    }
    uint8_t id = 0;
    esp_err_t err = read_regs(0x00, &id, 1);
    if (err != ESP_OK || id != 5) {
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "no QMI8658 at 0x%02x (%s): no IMU devices", cfg->addr, esp_err_to_name(err));
        } else {
            ESP_LOGW(TAG, "no QMI8658 at 0x%02x (id 0x%02x): no IMU devices", cfg->addr, id);
        }
        i2c_master_bus_rm_device(s.dev);
        s.dev = NULL;
        return false;
    }
    s_publish = xSemaphoreCreateMutexStatic(&s_publish_buf);
    /* A restart can leave it sampling: off until an app opens a device. A
     * switch-off that fails here is the task's to finish. */
    s.powered = write_reg(0x08, 0) != ESP_OK;
    if (s.powered) {
        ESP_LOGW(TAG, "switching off failed; trying again");
        task_ready();
    }
    bool ok = true;
    for (int i = 0; i < DEV_N; i++) ok = capabilities_registry_register(&s_devs[i]) && ok;
    if (ok) {
        ESP_LOGI(TAG, "QMI8658 at 0x%02x: accel/gyro/orientation registered", cfg->addr);
    } else {
        ESP_LOGW(TAG, "QMI8658 at 0x%02x: not every device registered", cfg->addr);
    }
    return ok;
}
