# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Compile the Core2's PMU bring-up (init() and SAFE mode's safe_display_off()) against a fake I2C bus.

The Core2 v1.0 (AXP192) and v1.1 (AXP2101) answer at the same I2C address, so the v1.1 firmware on a
v1.0 would write the wrong registers. The v1.1 build reads the chip ID (register 0x03) before any write
to the PMU and refuses to go on if it isn't the AXP2101's. The v1.0 build has no check: it is as it was."""
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
BOARD = ROOT / "components/muse/boards/board_m5stack_core2.c"
sys.path.insert(0, str(HERE))
from host_sanitizers import sanitizer_flags  # noqa: E402


def function(source, name):
    match = re.search(r"static (?:unsigned|int|void|esp_err_t) ?" + name + r"\([^)]*\)\n\{", source)
    start = match.start()
    brace = source.index("{", start)
    depth = 1
    end = brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def block(source, start, end):
    i = source.index(start)
    return source[i:source.index(end, i)]


HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_NOT_SUPPORTED 0x106
#define ESP_RETURN_ON_ERROR(x, tag, ...) do { esp_err_t e_ = (x); if (e_ != ESP_OK) return e_; } while (0)
#define ESP_LOGE(tag, ...) ((void)(tag), ++logged_errors)
#define ESP_LOGW(tag, ...) ((void)(tag))
#define pdMS_TO_TICKS(ms) (ms)
/* Unused in the AXP192 build. */
#define UNUSED __attribute__((unused))
static UNUSED void vTaskDelay(int ticks) { (void)ticks; }
static UNUSED const char *TAG = "board";
static int logged_errors;

/* The bus: one device per address. */
typedef struct { uint16_t addr; } dev_t_;
typedef dev_t_ *i2c_master_dev_handle_t;
typedef int *i2c_master_bus_handle_t;
typedef struct { uint16_t device_address; uint32_t scl_speed_hz; } i2c_device_config_t;
static int bus;
static dev_t_ devs[8];
static int n_devs;
static bool bus_up;
static esp_err_t bsp_i2c_init(void) { bus_up = true; return ESP_OK; }
static i2c_master_bus_handle_t bsp_i2c_get_handle(void) { return &bus; }
static esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t b, const i2c_device_config_t *cfg,
                                           i2c_master_dev_handle_t *out) {
    assert(b == &bus && bus_up && n_devs < 8);
    devs[n_devs].addr = cfg->device_address;
    *out = &devs[n_devs++];
    return ESP_OK;
}

/* What reached the PMU (0x34), in order: a read 'R' or write 'W' of a register, muse_pmu_init()'s writes 'P', the
 * BSP's backlight write 'B' (BLDO1 or DCDC3, through its own handle on the same chip). */
static struct { char op; uint8_t reg; } pmu_log[64];
static int n_log;
static void log_pmu(char op, uint8_t reg) { assert(n_log < 64); pmu_log[n_log].op = op; pmu_log[n_log++].reg = reg; }
/* The chip at 0x34: register 0x03 answers `chip_id`, after `nacks` failed transfers; the rest read 0. */
static uint8_t chip_id;
static int nacks;
static int i2c_master_transmit_receive(i2c_master_dev_handle_t dev, const uint8_t *w, size_t wn, uint8_t *out,
                                       size_t len, int timeout) {
    (void)timeout;
    assert(wn == 1);
    memset(out, 0, len);
    if (dev->addr == 0x38) return ESP_OK;   /* the touch panel: no finger */
    assert(dev->addr == 0x34 && len == 1);
    log_pmu('R', w[0]);
    if (nacks > 0) { --nacks; return -1; }
    if (w[0] == 0x03) *out = chip_id;
    return ESP_OK;
}
static int i2c_master_transmit(i2c_master_dev_handle_t dev, const uint8_t *data, size_t len, int timeout) {
    (void)timeout;
    assert(dev->addr == 0x34 && len == 2);
    log_pmu('W', data[0]);
    return ESP_OK;
}
#if CONFIG_BSP_PMU_AXP2101
static esp_err_t muse_pmu_init(i2c_master_bus_handle_t b, bool key_irqs) {
    assert(b == &bus && key_irqs);
    log_pmu('P', 0);
    return ESP_OK;
}
#endif
static UNUSED esp_err_t bsp_display_backlight_off(void) { log_pmu('B', 0); return ESP_OK; }

static i2c_master_dev_handle_t s_axp, s_tp;
static bool s_talk_pressed;
%(board)s

static void reset(uint8_t id, int n) {
    chip_id = id; nacks = n; n_log = logged_errors = n_devs = 0;
    s_axp = s_tp = NULL; bus_up = false;
}
/* The check alone: the PMU's device already on the bus. */
static UNUSED void reset_attached(uint8_t id, int n) {
    reset(id, n);
    devs[n_devs].addr = 0x34;
    s_axp = &devs[n_devs++];
}
/* Whether anything was written to the PMU, by the board or for it. */
static UNUSED bool pmu_written(void) {
    for (int i = 0; i < n_log; i++) {
        if (pmu_log[i].op != 'R') return true;
    }
    return false;
}
static int first_write(void) {
    for (int i = 0; i < n_log; i++) {
        if (pmu_log[i].op != 'R') return i;
    }
    return -1;
}
static bool id_read(void) {
    for (int i = 0; i < n_log; i++) {
        if (pmu_log[i].op == 'R' && pmu_log[i].reg == 0x03) return true;
    }
    return false;
}

#define AXP2101_ID 0x4A   /* the AXP2101's chip ID (M5Unified's AXP2101_Class::begin()) */
#define AXP192_ID 0x03    /* the AXP192's IC type (M5Unified's AXP192_Class::begin()) */

int main(int argc, char **argv) {
    assert(argc == 2);
#if CONFIG_BSP_PMU_AXP2101
    if (!strcmp(argv[1], "identity")) {
        reset_attached(AXP2101_ID, 0);                       /* the PMU this firmware is for */
        assert(pmu_identity_check() == ESP_OK && n_log == 1 && logged_errors == 0);
        reset_attached(AXP192_ID, 0);                        /* the other generation: refuse, say why, read it once */
        assert(pmu_identity_check() == ESP_ERR_NOT_SUPPORTED && n_log == 1 && logged_errors == 1);
        reset_attached(0xFF, 0);                             /* neither */
        assert(pmu_identity_check() == ESP_ERR_NOT_SUPPORTED);
        reset_attached(AXP2101_ID, 1);                       /* one NACK is no wrong chip */
        assert(pmu_identity_check() == ESP_OK && n_log == 2);
        reset_attached(AXP2101_ID, 2);
        assert(pmu_identity_check() == ESP_OK && n_log == 3);
        reset_attached(AXP2101_ID, 3);                       /* three NACKs: the read failed, the chip isn't judged */
        assert(pmu_identity_check() == -1 && n_log == 3 && logged_errors == 0);
    } else if (!strcmp(argv[1], "init")) {
        /* The AXP2101: its ID read first, then the helper's setup and the board's own registers. */
        reset(AXP2101_ID, 0);
        assert(init() == ESP_OK);
        assert(pmu_log[0].op == 'R' && pmu_log[0].reg == 0x03);
        int w = first_write();
        assert(w > 0 && pmu_log[w].op == 'P');
        uint8_t want[] = { 0x23, 0x64, 0x50 };      /* read-modify-written, in this order */
        int k = 0;
        for (int i = w + 1; i < n_log; i++) {
            if (pmu_log[i].op == 'W') assert(k < 3 && pmu_log[i].reg == want[k++]);
        }
        assert(k == 3);
        /* Any other chip, or one that never answers: refused, with nothing written to it. */
        uint8_t others[] = { AXP192_ID, 0xFF, 0x00 };
        for (int i = 0; i < 3; i++) {
            reset(others[i], 0);
            assert(init() == ESP_ERR_NOT_SUPPORTED && !pmu_written() && id_read());
        }
        reset(AXP2101_ID, 3);
        assert(init() != ESP_OK && !pmu_written());
    } else if (!strcmp(argv[1], "safe")) {
        /* SAFE mode runs before init(): the backlight goes off only on the AXP2101, after its ID read. */
        reset(AXP2101_ID, 0);
        safe_display_off();
        assert(n_log == 2 && pmu_log[0].op == 'R' && pmu_log[0].reg == 0x03 && pmu_log[1].op == 'B');
        reset(AXP192_ID, 0);
        safe_display_off();
        assert(!pmu_written() && id_read());
        reset(AXP2101_ID, 3);
        safe_display_off();
        assert(!pmu_written());
    } else {
        return 2;
    }
#else
    if (!strcmp(argv[1], "init")) {
        /* The AXP192 build, as it was before the v1.1 port: no ID read, the battery ADC on first. */
        reset(AXP192_ID, 0);
        assert(init() == ESP_OK && !id_read());
        int w = first_write();
        assert(w == 0 && pmu_log[0].op == 'W' && pmu_log[0].reg == 0x82);
    } else if (!strcmp(argv[1], "safe")) {
        /* SAFE mode: DCDC3 (0x12) off, read-modify-written, no ID read. */
        reset(AXP192_ID, 0);
        safe_display_off();
        assert(n_log == 2 && pmu_log[0].op == 'R' && pmu_log[0].reg == 0x12 && pmu_log[1].op == 'W' &&
               pmu_log[1].reg == 0x12);
    } else {
        return 2;
    }
#endif
    puts("ok");
    return 0;
}
'''


class Core2PmuIdentity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        board = BOARD.read_text()
        code = (block(board, "#define AXP_ADDR", "\n#define MIC_CLK")
                + "\n".join(re.findall(r"^#define TP_\w+ .*", board, re.M)) + "\n"
                + block(board, "static esp_err_t axp_read(", "\nstatic esp_lcd_touch_handle_t s_touch;")
                + function(board, "safe_display_off") + "\n")
        source = Path(cls.tmp.name) / "core2_pmu.c"
        source.write_text(HARNESS % {"board": code})
        cc = shlex.split(os.environ.get("CC", "cc"))
        cls.binaries = {}
        for pmu in ("AXP2101", "AXP192"):
            binary = Path(cls.tmp.name) / pmu.lower()
            subprocess.run([*cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-g", *sanitizer_flags(),
                            f"-DCONFIG_BSP_PMU_{pmu}=1", str(source), "-o", str(binary)], check=True)
            cls.binaries[pmu] = binary

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_case(self, pmu, case):
        done = subprocess.run([str(self.binaries[pmu]), case], capture_output=True, text=True)
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)
        self.assertIn("ok", done.stdout)

    def test_axp2101_build_accepts_only_the_axp2101s_id(self):
        self.run_case("AXP2101", "identity")

    def test_axp2101_build_writes_nothing_to_a_pmu_before_its_id_reads_as_the_axp2101s(self):
        self.run_case("AXP2101", "init")

    def test_axp2101_safe_mode_turns_the_backlight_off_only_on_the_axp2101(self):
        # SAFE mode calls safe_display_off() before init(), so a firmware for the other PMU, which init() refuses,
        # reaches it too: it must not write to the wrong chip.
        self.run_case("AXP2101", "safe")

    def test_the_axp192_build_is_left_as_it_was(self):
        self.run_case("AXP192", "init")
        self.run_case("AXP192", "safe")


if __name__ == "__main__":
    unittest.main()
