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
 * M5Stack Core2 v1.0 (v1.1 below): ESP32-D0WDQ6-V3 (classic ESP32, 16 MB flash, 8 MB quad
 * PSRAM), 2.0" 320x240 ILI9342C SPI LCD (driven by Espressif's ili9341
 * driver), FT6336U capacitive touch, SPM1423 PDM mic, NS4168 I2S speaker amp,
 * AXP192 PMU, CP2104 or CH9102F USB-UART bridge. Push-to-talk is the middle
 * bottom touch zone (M5's BtnB): holding PWR would cut the power in hardware
 * past ~4 s, so PWR is the aux button instead (tap sleeps; a hold requests a
 * clean shutdown first: the AXP192's long-press event, the input task's aux
 * hold on the v1.1) and RST resets the chip. Pins, AXP rail setup
 * and the display/touch init come from Espressif's BSP; AXP192 register use
 * (PEK key, battery, shutdown), the mic pins and the touch-button geometry
 * from M5Unified; the panel, touch and audio wiring cross-checked against
 * M5GFX: github.com/espressif/esp-bsp (bsp/m5stack_core_2),
 * github.com/m5stack/M5Unified, github.com/m5stack/M5GFX.
 *
 * Mic and speaker time-share I2S0: the speaker is standard I2S (BCK 12, WS 0,
 * DATA 2) and the mic is PDM (CLK 0, DATA 34), and the two need different
 * port clocks, so one direction is configured at a time. Push-to-talk is
 * half-duplex anyway (record, then play).
 *
 * Core2 v1.1 (AXP2101 PMU, plus an INA3221 current meter this port doesn't
 * use) is the same board otherwise: the LCD, touch, PDM mic and I2S speaker
 * amp are the same parts on the same pins (M5Stack's v1.1 spec table,
 * M5Unified's single Core2 entry). Only the PMU differs, and the PMU is
 * chosen at build time by the BSP's choice (CONFIG_BSP_PMU_AXP192 for the
 * core2 profile, CONFIG_BSP_PMU_AXP2101 for core2-v11). Both PMUs answer at
 * I2C 0x34, so the v1.1 build reads the chip ID first and refuses to run on a
 * v1.0: it would drive the wrong registers. The v1.0 build is unchanged. The AXP2101
 * path uses the PMU helper the CoreS3 uses (muse_pmu.h) for the PWR key, the
 * battery and the shutdown, the BSP for the LCD, backlight and speaker rails,
 * and M5Unified's Core2 v1.1 setup for the few registers the BSP leaves out.
 */
#include <math.h>

#include "sdkconfig.h"

#if !CONFIG_BSP_PMU_AXP192 && !CONFIG_BSP_PMU_AXP2101
#error "The Muse Core2 port needs the PMU the board has: AXP192 (v1.0) or AXP2101 (v1.1)"
#endif

#include "bsp/esp-bsp.h"
#include "bsp/touch.h"   /* bsp_touch_new(): esp-bsp.h doesn't include it */
#include "driver/i2c_master.h"
#include "driver/i2s_pdm.h"
#include "driver/i2s_std.h"
#include "esp_check.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lvgl_port.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "muse_audio.h"
#include "muse_board.h"
#include "muse_input.h"
#include "muse_lcd_touch_read.h"
#include "muse_mem.h"
#if CONFIG_BSP_PMU_AXP2101
#include "muse_pmu.h"
#endif
#include "muse_state.h"

static const char *TAG = "board";

#define DRAW_BUF_LINES 10       /* 320x10 px double-buffered, in internal RAM:
                                 * the classic ESP32's SPI DMA can't reach PSRAM */
#define AXP_ADDR 0x34
#define AXP_PEK_STATUS 0x46    /* bit 1: short press, bit 0: long press; write to clear */
#define AXP_BATT_MV_LSB 1.1f   /* 12-bit battery ADC: 1.1 mV per step */
/* PMU reads (and the key's clear) on the input task's polls: a working one takes well under a millisecond, and
 * one that fails gives up this soon, so BtnB, read at each poll, and the touch panel on the same bus aren't left
 * unread long enough to miss a tap. */
#define AXP_TIMEOUT_MS 20
#if CONFIG_BSP_PMU_AXP2101
#define AXP_ID_REG 0x03        /* chip ID */
#define AXP_ID 0x4A            /* the AXP2101's, as M5Unified's AXP2101_Class::begin() checks it */
#define PMU_KEY_EVERY 2        /* read the PMU's key latch every 20 ms, as the CoreS3 does */
#endif

#define MIC_CLK GPIO_NUM_0
#define MIC_DATA GPIO_NUM_34
#define MIC_GAIN_OFFSET_DB 6   /* Muse's default 30 dB lands on M5Unified's x16 */

#define TP_ADDR 0x38           /* FT6336U touch controller, M5GFX's 0x38 */
#define TP_Y_ZONE 240          /* controller rows at/above this are M5's buttons (tb_y) */
#define TP_X_THIRD 107         /* 320/3: BtnB is the middle third (tb_k = 65536*3/320) */

static i2c_master_dev_handle_t s_axp, s_tp;
static bool s_talk_pressed;
static i2s_chan_handle_t s_mic_rx, s_spk_tx;
static int s_dir;              /* I2S0's current direction: 0 none, 1 mic, 2 speaker */
static int s_mic_gain_q8 = 256;
static int32_t s_mic_dc[2];    /* each slot's zero level, x256 */
static bool s_mic_settled;     /* s_mic_dc set from a first read */

static esp_err_t axp_read(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(s_axp, &reg, 1, buf, len, AXP_TIMEOUT_MS);
}

/* Read-modify-write one PMU register, setting the mask bits to value. */
static esp_err_t axp_write_masked(uint8_t reg, uint8_t mask, uint8_t value)
{
    uint8_t cur;
    ESP_RETURN_ON_ERROR(axp_read(reg, &cur, 1), TAG, "axp read 0x%02x", reg);
    uint8_t out[2] = { reg, (uint8_t)((cur & ~mask) | (value & mask)) };
    return i2c_master_transmit(s_axp, out, sizeof(out), 1000);
}

#if CONFIG_BSP_PMU_AXP2101
/*
 * Both generations of the board answer at 0x34, and register 0x03 tells the
 * PMUs apart: this firmware, built for the AXP2101, would write the wrong
 * registers (rails, backlight, shutdown) on a v1.0. Three tries, as M5Unified
 * does, so one NACK doesn't read as the wrong chip. Nothing is written before
 * this. (The v1.0 build is as it was before the v1.1 port, and has no check.)
 */
static esp_err_t pmu_identity_check(void)
{
    uint8_t id = 0;
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < 3 && err != ESP_OK; i++) {
        err = axp_read(AXP_ID_REG, &id, 1);
        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
    ESP_RETURN_ON_ERROR(err, TAG, "PMU chip ID read");
    if (id != AXP_ID) {
        ESP_LOGE(TAG, "PMU chip ID is 0x%02x, this firmware is for the Core2 v1.1's AXP2101 (0x%02x): "
                 "flash the core2 profile on a v1.0 (the board's back sticker or PCB says which)", id, AXP_ID);
        return ESP_ERR_NOT_SUPPORTED;
    }
    return ESP_OK;
}

/*
 * M5Unified's Core2 v1.1 PMU setup, for the registers the BSP leaves out (the
 * BSP's display init sets the key times, a 1 s long press and a 4 s hardware
 * cut over muse_pmu_init()'s 10 s, and off-discharge, BATFET and charge LED;
 * muse_pmu_init() the battery reading and the key interrupts):
 *  - 0x23: a DCDC dipping under 85% (inrush on a weak USB supply) makes the
 *    AXP2101 power itself off until the key is pressed; let the ESP32 brown
 *    out and restart instead.
 *  - 0x64: the charge voltage, 4.2 V (code 3): its power-on value may be a
 *    reserved one.
 *  - 0x50: the TS pin as an external input: there is no battery thermistor on
 *    it, and read as one it can keep the charger from ever starting.
 * A write that fails is only logged: the board runs, it just may not charge as
 * it should.
 */
static void pmu_setup_axp2101(void)
{
    if (axp_write_masked(0x23, 0x1F, 0x00) != ESP_OK) {
        ESP_LOGW(TAG, "PMU: DCDC under-voltage power-off not disabled");
    }
    if (axp_write_masked(0x64, 0x07, 0x03) != ESP_OK) {
        ESP_LOGW(TAG, "PMU: charge voltage not set");
    }
    if (axp_write_masked(0x50, 0x10, 0x10) != ESP_OK) {
        ESP_LOGW(TAG, "PMU: TS pin not set to external input");
    }
}
#else
/*
 * PEK key events, not the physical held state. The bits latch,
 * so a nonzero read is written back to clear it, as M5Unified's AXP192 driver
 * does. Returns the key bits (short = 2, long = 1), or -1 on error.
 */
static int pek_read(void)
{
    uint8_t val;
    if (axp_read(AXP_PEK_STATUS, &val, 1) != ESP_OK) {
        return -1;
    }
    val &= 0x03;
    if (val) {
        uint8_t clear[2] = { AXP_PEK_STATUS, val };
        if (i2c_master_transmit(s_axp, clear, sizeof(clear), AXP_TIMEOUT_MS) != ESP_OK) {
            return -1;
        }
    }
    return val;
}
#endif

/*
 * M5's BtnB: the middle third of the bottom touch strip. Reads the FT6336
 * directly (TD_STATUS plus both points) so holding it never depends on
 * what the UI has under it. The strip is outside the LCD, so LVGL ignores it;
 * the shared input layer routes a talk press while the menu is open to
 * Select. A finger is a BtnB press only if it went down there: one seen
 * anywhere else since it went down (by its touch ID: dragged in from the
 * screen or the strip's other thirds) never is, so a drag starts no talk
 * turn, and a finger held on the screen hides no tap of BtnB by another.
 * Returns 1 when BtnB is held, 0 when not, -1 on error or a corrupt frame
 * (more than the FT6336's two points; the caller keeps the previous state).
 */
static int tp_zone(void)
{
    static uint16_t s_elsewhere;   /* touch IDs seen out of BtnB since they went down */
    uint8_t reg = 0x02, buf[13];
    if (i2c_master_transmit_receive(s_tp, &reg, 1, buf, sizeof(buf), 100) != ESP_OK) {
        return -1;
    }
    int n = buf[0] & 0x0f;
    if (n > 2) {
        return -1;
    }
    uint16_t present = 0, in_zone = 0;
    for (int i = 0; i < n; i++) {
        const uint8_t *p = &buf[1 + 6 * i];   /* XH, XL, YH (the touch ID above), YL, weight, area */
        uint16_t id = 1u << (p[2] >> 4);
        int x = ((p[0] & 0x0f) << 8) | p[1];
        int y = ((p[2] & 0x0f) << 8) | p[3];
        present |= id;
        if (y >= TP_Y_ZONE && x >= TP_X_THIRD && x < 2 * TP_X_THIRD) {
            in_zone |= id;
        }
    }
    s_elsewhere = (s_elsewhere & present) | (present & ~in_zone);   /* an ID gone is free for a new finger */
    return (in_zone & ~s_elsewhere) ? 1 : 0;
}

static esp_err_t init(void)
{
    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "i2c init");
    const i2c_device_config_t axp_cfg = {
        .device_address = AXP_ADDR,
        .scl_speed_hz = 400000,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bsp_i2c_get_handle(), &axp_cfg, &s_axp), TAG,
                        "axp init");
    const i2c_device_config_t tp_cfg = {
        .device_address = TP_ADDR,
        .scl_speed_hz = 400000,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bsp_i2c_get_handle(), &tp_cfg, &s_tp), TAG,
                        "touch init");
#if CONFIG_BSP_PMU_AXP2101
    ESP_RETURN_ON_ERROR(pmu_identity_check(), TAG, "wrong PMU for this firmware");
    /* The key's interrupt latches and the battery reading: the helper the
     * CoreS3 uses. Its key events are polled, no pin is read. */
    ESP_RETURN_ON_ERROR(muse_pmu_init(bsp_i2c_get_handle(), true), TAG, "pmu init");
    pmu_setup_axp2101();
#else
    /* Battery ADC on: the BSP's display init does this too, but power reads
     * must work even if the display never starts. */
    const uint8_t adc_on[2] = { 0x82, 0xff };
    ESP_RETURN_ON_ERROR(i2c_master_transmit(s_axp, adc_on, sizeof(adc_on), 1000), TAG,
                        "axp adc on");
    /* Enable both PEK event sources, as M5Unified does. Clear any event left
     * by the power-on press; an event bit cannot tell us whether PWR is held. */
    ESP_RETURN_ON_ERROR(axp_write_masked(0x42, 0x03, 0x03), TAG, "axp pek enable");
    ESP_RETURN_ON_ERROR(pek_read() < 0 ? ESP_FAIL : ESP_OK, TAG, "axp pek clear");
#endif
    /* A finger resting on the screen through boot counts as already down too.
     * The touch controller may still be unpowered here; a failed read just
     * leaves the talk state clear for the first poll to set. */
    s_talk_pressed = tp_zone() == 1;
    return ESP_OK;
}

static esp_lcd_touch_handle_t s_touch;   /* the BSP's touch panel, read by touch_read */
static lv_point_t s_touch_point;

/* The FT6336 also reports the capacitive strip below the 240-row LCD.
 * Keep those button coordinates out of LVGL, including on release when
 * the last point is retained. poll_buttons() handles BtnB separately. A
 * finger on the strip is no lift of the screen's touch either, and it ends
 * the screen's press as lost (no click on what it held): read on the screen
 * again before it lifts, it is still that press. A failed read keeps a held
 * press (muse_lcd_indev_read). */
static void touch_read(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    muse_lcd_indev_read(s_touch, data);
    if (data->point.x < 0 || data->point.x >= BSP_LCD_H_RES ||
        data->point.y < 0 || data->point.y >= BSP_LCD_V_RES) {
        if (data->state == LV_INDEV_STATE_PRESSED) {
            muse_input_touch_unread();   /* off the screen: neither a lift nor a touch for pairing's order */
            muse_lcd_touch_lose();       /* nor a release that clicks */
        }
        data->state = LV_INDEV_STATE_RELEASED;
        data->point = s_touch_point;
    } else {
        s_touch_point = data->point;
    }
}

/* The steps of the BSP's bsp_display_start_with_config(), through its public
 * calls, so the board holds the touch panel's handle for touch_read: the
 * BSP's defaults, with a 10-line internal draw buffer (its 50-line one costs
 * 64 KB of internal RAM, which Wi-Fi and BLE need). */
static lv_display_t *display_start(lv_indev_t **touch)
{
    lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    port_cfg.task_affinity = MUSE_UI_CORE;
    port_cfg.task_priority = MUSE_UI_PRIORITY;
    if (lvgl_port_init(&port_cfg) != ESP_OK || bsp_display_brightness_init() != ESP_OK) {
        return NULL;
    }
    esp_lcd_panel_handle_t panel = NULL;   /* the BSP's bsp_display_new() frees what it finds here if it fails */
    esp_lcd_panel_io_handle_t io = NULL;
    const bsp_display_config_t panel_cfg = { .max_transfer_sz = BSP_LCD_DRAW_BUFF_SIZE * sizeof(uint16_t) };
    if (bsp_display_new(&panel_cfg, &panel, &io) != ESP_OK) {
        return NULL;
    }
    esp_lcd_panel_disp_on_off(panel, true);
    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = io,
        .panel_handle = panel,
        .buffer_size = BSP_LCD_H_RES * DRAW_BUF_LINES,
        .double_buffer = true,
        .hres = BSP_LCD_H_RES,
        .vres = BSP_LCD_V_RES,
        .flags = { .buff_dma = true, .buff_spiram = false, .swap_bytes = BSP_LCD_BIGENDIAN ? true : false },
    };
    lv_display_t *disp = lvgl_port_add_disp(&disp_cfg);
    if (!disp || bsp_touch_new(NULL, &s_touch) != ESP_OK) {
        return NULL;
    }
    /* Poll it: the FT6336 holds INT low for a touch with no lift interrupt, so
     * event-mode reads stop on release after a strip press (muse_lcd_touch_lose)
     * and never run the zero-point read that clears it. tp_zone() already polls
     * the controller every 10 ms. */
    s_touch->config.int_gpio_num = GPIO_NUM_NC;
    const lvgl_port_touch_cfg_t touch_cfg = { .disp = disp, .handle = s_touch };
    lvgl_port_lock(0);
    *touch = lvgl_port_add_touch(&touch_cfg);
    if (*touch) {
        lv_indev_set_read_cb(*touch, touch_read);   /* a failed read is no lift and no release */
    }
    lvgl_port_unlock();
    if (!*touch) {
        return NULL;
    }
    return disp;
}

static bool display_lock(int timeout_ms)
{
    /* Muse uses -1 for forever; lvgl_port uses 0. */
    return bsp_display_lock(timeout_ms < 0 ? 0 : (uint32_t)timeout_ms);
}

static void set_brightness(int pct)
{
#if CONFIG_BSP_PMU_AXP2101
    /* The BSP clamps pct, cuts the backlight rail (BLDO1) at 0 and turns it
     * back on above, and sets its voltage for the level. */
    if (bsp_display_brightness_set(pct) != ESP_OK) {
        ESP_LOGW(TAG, "backlight set failed");
    }
#else
    if (pct <= 0) {
        /* The BSP only turns the backlight rail down, never off: cut DCDC3
         * (the backlight rail; LCD logic is LDO2) explicitly. */
        bsp_display_backlight_off();
        axp_write_masked(0x12, 0x02, 0x00);
        return;
    }
    axp_write_masked(0x12, 0x02, 0x02);
    if (bsp_display_brightness_set(pct) != ESP_OK) {
        ESP_LOGW(TAG, "backlight set failed");
    }
#endif
}

/*
 * I2S0 carries the mic (PDM) or the speaker (standard I2S), never both: the
 * two need different port clocks, and one shared duplex clock fits neither
 * (capture trickled, playback ran 4x fast). The voice loop is half-duplex
 * anyway (record, then play), so the port is reconfigured on each direction
 * change: the idle direction's channel is deleted first, which also drops
 * the driver's duplex state and unroutes its pins.
 */
/* Configured direction only; enabling is tracked separately so a codec
 * close (disable) followed by open (enable) re-enables without reconfiguring. */
static bool s_mic_on, s_spk_on;

static esp_err_t use_mic(void)
{
    if (s_dir != 1) {
        if (s_spk_tx) {
            if (s_spk_on) {
                ESP_RETURN_ON_ERROR(i2s_channel_disable(s_spk_tx), TAG, "speaker off");
                s_spk_on = false;
            }
            ESP_RETURN_ON_ERROR(i2s_del_channel(s_spk_tx), TAG, "speaker delete");
            s_spk_tx = NULL;
        }
        if (!s_mic_rx) {
            i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
            chan.auto_clear = true;
            ESP_RETURN_ON_ERROR(i2s_new_channel(&chan, NULL, &s_mic_rx), TAG, "mic channel");
            /* Only I2S0 does PDM. The mic's clock is 2.048 MHz, as M5Unified runs it. */
            i2s_pdm_rx_config_t pdm_cfg = {
                .clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG(MUSE_AUDIO_RATE),
                .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
                .gpio_cfg = { .clk = MIC_CLK, .din = MIC_DATA },
            };
            pdm_cfg.clk_cfg.dn_sample_mode = I2S_PDM_DSR_16S;
            ESP_RETURN_ON_ERROR(i2s_channel_init_pdm_rx_mode(s_mic_rx, &pdm_cfg), TAG, "mic pdm");
        }
        s_dir = 1;
        s_mic_settled = false;
    }
    if (!s_mic_on) {
        ESP_RETURN_ON_ERROR(i2s_channel_enable(s_mic_rx), TAG, "mic on");
        s_mic_on = true;
    }
    return ESP_OK;
}

static esp_err_t use_speaker(void)
{
    if (s_dir != 2) {
        if (s_mic_rx) {
            if (s_mic_on) {
                ESP_RETURN_ON_ERROR(i2s_channel_disable(s_mic_rx), TAG, "mic off");
                s_mic_on = false;
            }
            ESP_RETURN_ON_ERROR(i2s_del_channel(s_mic_rx), TAG, "mic delete");
            s_mic_rx = NULL;
        }
        if (!s_spk_tx) {
            i2s_chan_config_t chan = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
            chan.auto_clear = true;
            ESP_RETURN_ON_ERROR(i2s_new_channel(&chan, &s_spk_tx, NULL), TAG, "speaker channel");
            i2s_std_config_t std_cfg = {
                .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(MUSE_AUDIO_RATE),
                .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
                .gpio_cfg = {
                    .mclk = I2S_GPIO_UNUSED,
                    .bclk = BSP_I2S_SCLK,
                    .ws = BSP_I2S_LCLK,
                    .dout = BSP_I2S_DOUT,
                    .din = I2S_GPIO_UNUSED,
                },
            };
            std_cfg.gpio_cfg.invert_flags.ws_inv = true;    /* the BSP's polarity */
            ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_spk_tx, &std_cfg), TAG, "speaker i2s");
        }
        s_dir = 2;
    }
    if (!s_spk_on) {
        ESP_RETURN_ON_ERROR(i2s_channel_enable(s_spk_tx), TAG, "speaker on");
        s_spk_on = true;
    }
    return ESP_OK;
}

static int mic_enable(const audio_codec_data_if_t *h, esp_codec_dev_type_t type, bool on)
{
    (void)h;
    (void)type;
    if (on) {
        return use_mic() == ESP_OK ? ESP_CODEC_DEV_OK : ESP_CODEC_DEV_DRV_ERR;
    }
    if (s_mic_on && s_mic_rx && i2s_channel_disable(s_mic_rx) != ESP_OK) {
        return ESP_CODEC_DEV_DRV_ERR;
    }
    s_mic_on = false;
    return ESP_CODEC_DEV_OK;
}

/*
 * Both PDM slots, as the 2-slot stream muse_audio reads; the mic answers on
 * one. The ESP32's PDM-to-PCM filter leaves a large DC offset, which the gain
 * would clip: each slot's zero level is tracked (a 10 Hz high-pass; M5Unified
 * tracks it too) and taken off first.
 */
static int mic_read(const audio_codec_data_if_t *h, uint8_t *data, int size)
{
    (void)h;
    if (use_mic() != ESP_OK) {
        return ESP_CODEC_DEV_READ_FAIL;
    }
    size_t got;
    if (i2s_channel_read(s_mic_rx, data, size, &got, pdMS_TO_TICKS(1000)) != ESP_OK || got != (size_t)size) {
        return ESP_CODEC_DEV_READ_FAIL;
    }
    int16_t *s = (int16_t *)data;
    int n = size / 2;
    if (!s_mic_settled) {
        int32_t sum[2] = { 0, 0 };
        for (int i = 0; i < n; i++) {
            sum[i & 1] += s[i];
        }
        s_mic_dc[0] = sum[0] / (n / 2) * 256;
        s_mic_dc[1] = sum[1] / (n / 2) * 256;
        s_mic_settled = true;
    }
    for (int i = 0; i < n; i++) {
        int32_t *dc = &s_mic_dc[i & 1];
        *dc += (s[i] * 256 - *dc) >> 8;
        int v = (s[i] - (*dc >> 8)) * s_mic_gain_q8 >> 8;
        s[i] = v > INT16_MAX ? INT16_MAX : v < INT16_MIN ? INT16_MIN : v;
    }
    return ESP_CODEC_DEV_OK;
}

static void set_mic_gain(esp_codec_dev_handle_t mic, int db)
{
    (void)mic;
    s_mic_gain_q8 = (int)(256.0f * powf(10.0f, (db - MIC_GAIN_OFFSET_DB) / 20.0f));
}

static int spk_enable(const audio_codec_data_if_t *h, esp_codec_dev_type_t type, bool on)
{
    (void)h;
    (void)type;
    if (on) {
        return use_speaker() == ESP_OK ? ESP_CODEC_DEV_OK : ESP_CODEC_DEV_DRV_ERR;
    }
    if (s_spk_on && s_spk_tx && i2s_channel_disable(s_spk_tx) != ESP_OK) {
        return ESP_CODEC_DEV_DRV_ERR;
    }
    s_spk_on = false;
    return ESP_CODEC_DEV_OK;
}

static int spk_write(const audio_codec_data_if_t *h, uint8_t *data, int size)
{
    (void)h;
    if (use_speaker() != ESP_OK) {
        return ESP_CODEC_DEV_WRITE_FAIL;
    }
    size_t wrote;
    return i2s_channel_write(s_spk_tx, data, size, &wrote, portMAX_DELAY) == ESP_OK &&
            wrote == (size_t)size ? ESP_CODEC_DEV_OK : ESP_CODEC_DEV_WRITE_FAIL;
}

static esp_err_t audio_init(esp_codec_dev_handle_t *spk, esp_codec_dev_handle_t *mic)
{
    /* Power the amp (the AXP192's GPIO2, the AXP2101's ALDO3) through the BSP. I2S channels
     * are created lazily by use_mic()/use_speaker(), one direction at a time. */
    ESP_RETURN_ON_ERROR(bsp_feature_enable(BSP_FEATURE_SPEAKER, true), TAG, "speaker rail");

    static const audio_codec_data_if_t spk_if = { .enable = spk_enable, .write = spk_write };
    static const audio_codec_data_if_t mic_if = { .enable = mic_enable, .read = mic_read };
    esp_codec_dev_cfg_t out_cfg = { .dev_type = ESP_CODEC_DEV_TYPE_OUT, .data_if = &spk_if };
    esp_codec_dev_cfg_t in_cfg = { .dev_type = ESP_CODEC_DEV_TYPE_IN, .data_if = &mic_if };
    *spk = esp_codec_dev_new(&out_cfg);
    *mic = esp_codec_dev_new(&in_cfg);
    return *spk && *mic ? ESP_OK : ESP_FAIL;
}

/* BtnB reports real held edges, and PWR is the aux key. The AXP192 reports
 * completed short/long presses instead: a short press is an aux click, and a
 * long press requests shutdown directly, before the PMU's ~4 s hardware cut.
 * The AXP2101 latches PWR's press and release edges, which are the aux key's
 * press and release.
 *
 * Where each press was last seen up (muse_input_press_seen_up), as the
 * pairing prompt's showing read before a read: BtnB at its last read out of
 * the zone; the AXP2101's PWR at the PMU read before the one that latched its
 * press edge (muse_pmu_poll_key). The AXP192's click is reported only at its
 * release, and PEK has no level to read, so the press behind it may be seconds
 * old: it began after the key's last event (a click or a long press) ended,
 * and that event latched after the read before its report. So the first PEK
 * click after a prompt is on show never confirms it (its press may have begun
 * before), and the next one does: from a dark screen that's three clicks (the
 * one that wakes it, one that confirms nothing, the confirm). With no key
 * event since boot, no showing counts for a click. */
static unsigned poll_buttons(void)
{
    static uint32_t btnb_up_seq;
#if !CONFIG_BSP_PMU_AXP2101
    static uint32_t pek_read_seq, click_up_seq;
#endif
    uint32_t seq = muse_link_prompt_seq();
    unsigned out = 0;
    int zone = tp_zone();
    if (zone >= 0) {
        bool pressed = zone == 1;
        if (pressed && !s_talk_pressed) {
            out |= MUSE_BTN_TALK_PRESS;
            muse_input_press_seen_up(btnb_up_seq);
        } else if (!pressed && s_talk_pressed) {
            out |= MUSE_BTN_TALK_RELEASE;
        }
        if (!pressed) {
            btnb_up_seq = seq;
        }
        s_talk_pressed = pressed;
    }
    out = muse_input_press_seen_for(out);   /* BtnB's press counts from BtnB's evidence, PWR's from its own */
#if CONFIG_BSP_PMU_AXP2101
    /* PWR's press and release edges, as the other AXP2101 boards with PWR as
     * aux read them: the press in the poll whose read latched it, counted from
     * the read before (muse_pmu_poll_key tells the input task so). The latched
     * click and long press aren't used: a click is reported only at its
     * release, so it can't say when its press began, and a hold through boot,
     * whose press edge muse_pmu_init() cleared, latches them later too.
     * Holding PWR powers off through the input task's aux hold (1.5 s), before
     * the 4 s hardware cut the BSP's display init sets. */
    static unsigned key_tick;
    if (muse_pmu_key_due(&key_tick, PMU_KEY_EVERY)) {
        unsigned key = muse_pmu_poll_key();
        out |= muse_input_press_seen_for((key & MUSE_PMU_KEY_PRESS ? MUSE_BTN_AUX_PRESS : 0) |
                                         (key & MUSE_PMU_KEY_RELEASE ? MUSE_BTN_AUX_RELEASE : 0));
    }
    return out;
#else
    int pek = pek_read();
    if (pek >= 0) {
        if (pek & 0x01) {
            muse_input_request_power_off();
        } else if (pek & 0x02) {
            muse_input_press_seen_up(click_up_seq);
            out |= muse_input_press_seen_for(MUSE_BTN_AUX_PRESS | MUSE_BTN_AUX_RELEASE);
        }
        if (pek) {
            click_up_seq = pek_read_seq;   /* the next press begins after this event, which latched after that read */
        }
        pek_read_seq = seq;
    }
    return out;
#endif
}

#if !CONFIG_BSP_PMU_AXP2101   /* the AXP2101's is muse_pmu_read_power */
/* Battery voltage (12-bit ADC, 1.1 mV steps), charger and USB state. */
static esp_err_t read_power(muse_power_t *out)
{
    uint8_t r00, r01, batt[2];
    ESP_RETURN_ON_ERROR(axp_read(0x00, &r00, 1), TAG, "axp status");
    ESP_RETURN_ON_ERROR(axp_read(0x01, &r01, 1), TAG, "axp mode");
    ESP_RETURN_ON_ERROR(axp_read(0x78, batt, sizeof(batt)), TAG, "axp battery");
    out->usb = (r00 & 0x20) != 0;       /* VBUS present */
    out->charging = (r00 & 0x04) != 0;
    if ((r01 & 0x20) == 0) {
        out->battery_mv = 0;
        out->battery_pct = -1;
        return ESP_OK;
    }
    int v = (int)(((batt[0] << 4) | (batt[1] & 0x0f)) * AXP_BATT_MV_LSB);
    out->battery_mv = v;
    if (v < 2500) {
        out->battery_pct = -1;
        return ESP_OK;
    }
    /* The Watcher's LiPo curve, as on the other M5Stack boards. */
    int pct = (-v * v + 9016 * v - 19189000) / 10000;
    out->battery_pct = pct < 0 ? 0 : pct > 100 ? 100 : pct;
    return ESP_OK;
}
#endif

/*
 * Screen dark, then the PMU cuts every rail; PWR turns the board back on.
 * The AXP192's PEK event register has no physical held state to wait on.
 * Returns only on failure, as the AXP192's does after its shutdown bit.
 */
static esp_err_t power_off(void)
{
    set_brightness(0);
#if CONFIG_BSP_PMU_AXP2101
    ESP_RETURN_ON_ERROR(muse_pmu_power_off(), TAG, "pmu shutdown");
#else
    ESP_RETURN_ON_ERROR(axp_write_masked(0x32, 0x80, 0x80), TAG, "axp shutdown");
#endif
    return ESP_FAIL;
}

/* SAFE mode (muse_board_t.safe_display_off): the backlight rail off (the AXP192's DCDC3, the AXP2101's BLDO1). */
static void safe_display_off(void)
{
    if (bsp_i2c_init() != ESP_OK) {
        return;
    }
    if (!s_axp) {
        const i2c_device_config_t axp_cfg = {
            .device_address = AXP_ADDR,
            .scl_speed_hz = 400000,
        };
        if (i2c_master_bus_add_device(bsp_i2c_get_handle(), &axp_cfg, &s_axp) != ESP_OK) {
            return;
        }
    }
#if CONFIG_BSP_PMU_AXP2101
    /* SAFE mode runs this before init(), so a v1.0 given this firmware gets here too: check the chip first and
     * write nothing to the wrong one. */
    if (pmu_identity_check() != ESP_OK) {
        return;
    }
    bsp_display_backlight_off();   /* BLDO1 off, through the PMU handle the BSP opens with its I2C bus */
#else
    axp_write_masked(0x12, 0x02, 0x00);   /* DCDC3, the backlight rail, off (LCD logic is LDO2) */
#endif
}

static const muse_board_t s_board = {
#if CONFIG_BSP_PMU_AXP2101
    .name = "M5Stack Core2 v1.1",
#else
    .name = "M5Stack Core2",
#endif
    .width = BSP_LCD_H_RES,
    .height = BSP_LCD_V_RES,
    .round = false,
    .touch = true,
    .diagonal_in = 2.0f,
    .talk_button = "middle",
    .aux_button = "side",
    .talk_hint = { LV_ALIGN_BOTTOM_MID, 0, -30 },   /* BtnB, bottom strip centre */
    .aux_hint = { LV_ALIGN_LEFT_MID, 4, -98 },       /* PWR, on the left edge */
    .frame_ms = 40,
    .init = init,
    .display_start = display_start,
    .display_lock = display_lock,
    .display_unlock = bsp_display_unlock,
    .set_brightness = set_brightness,
    .safe_display_off = safe_display_off,
    .audio_init = audio_init,
    .mic_slot = 0,              /* M5Unified's slot: the ESP32 stores each pair swapped */
    .set_mic_gain = set_mic_gain,
    .poll_buttons = poll_buttons,
#if CONFIG_BSP_PMU_AXP2101
    .read_power = muse_pmu_read_power,
    .charged = MUSE_CHARGED_DONE,      /* the AXP2101's charge-done state */
#else
    .read_power = read_power,
    .charged = MUSE_CHARGED_PERCENT,   /* percent fallback: the AXP192 can't tell charge done from not charging */
#endif
    .power_off = power_off,
};

/* Home Link's app_main starts Muse with this board (main/main.c). */
const muse_board_t *muse_board_get(void)
{
    return &s_board;
}
