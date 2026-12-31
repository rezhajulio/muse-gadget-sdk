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
"""The AI Passport's fuel gauge: started when it's asleep, left alone when it runs, 0 mV is no reading,
and without its cell's profile the percentage comes from the voltage.

The board file's own gauge functions, compiled against a CW2017 made of its registers."""

import os
import re
import shlex
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from host_sanitizers import sanitizer_flags  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / "components/muse/boards/board_ai_passport.c"
FUNCTIONS = ["gauge_read", "gauge_config", "gauge_wake", "gauge_report", "volts_pct", "pct_by_volts", "read_power"]

FAKE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "muse_state.h"
#include "esp_err.h"
#define ESP_FAIL (-1)
#define ESP_ERR_NOT_FOUND 0x105
#define pdMS_TO_TICKS(ms) (ms)
#define ESP_LOGI(tag, ...) ((void)(tag), logs++, (void)snprintf(said, sizeof(said), __VA_ARGS__))
#define ESP_LOGW(tag, ...) ((void)(tag), warned++)
#define ESP_RETURN_ON_ERROR(x, tag, ...) do { esp_err_t e_ = (x); if (e_ != ESP_OK) return e_; } while (0)
#define ESP_RETURN_ON_FALSE(x, err, tag, ...) do { if (!(x)) return (err); } while (0)
static const char *TAG = "board";
static char said[160];
static uint8_t flags;
static int logs, warned, now_ms, writes, fails, fails_after = -1, write_fails_after = -1, zero_until;
static uint8_t config, soc, order[16];
static int mv, restarted_ms = -1;
static int token;
static void *s_gauge = &token;

static void vTaskDelay(int ms) { now_ms += ms; }

static esp_err_t i2c_master_transmit(void *dev, const uint8_t *b, size_t n, int timeout)
{
    assert(dev == &token && n == 2 && timeout == 100);
    if (fails) { fails--; return ESP_FAIL; }
    if (write_fails_after >= 0 && !write_fails_after--) return ESP_FAIL;   /* one write, after that many */
    assert(b[0] == 0x08);   /* CONFIG, and nothing else: never the profile (0x10...) or its flag (0x0B) */
    order[writes++] = b[1];
    if (b[1] == 0x30) restarted_ms = now_ms;
    /* Only a restart leaves sleep, and it takes its time. */
    if (b[1] == 0x00) assert(restarted_ms >= 0 && now_ms - restarted_ms >= 20);
    config = b[1];
    return ESP_OK;
}

static esp_err_t i2c_master_transmit_receive(void *dev, const uint8_t *reg, size_t rn, uint8_t *b, size_t n, int timeout)
{
    assert(dev == &token && rn == 1 && timeout == 100);
    if (fails) { fails--; return ESP_FAIL; }
    if (fails_after >= 0 && !fails_after--) return ESP_FAIL;   /* one, after that many that work */
    bool runs = (config & 0xF0) == 0 && now_ms >= zero_until;
    unsigned raw = runs ? (unsigned)(mv * 10000LL / 3125) : 0;
    if (*reg == 0x08 && n == 1) b[0] = config;
    else if (*reg == 0x0B && n == 1) b[0] = flags;
    else if (*reg == 0x04 && n == 1) b[0] = runs ? soc : 0;
    else if (*reg == 0x02 && n == 2) { b[0] = raw >> 8; b[1] = raw & 0xFF; }
    else assert(!"an unknown register");
    return ESP_OK;
}
"""

MAIN = r"""
static void gauge(uint8_t c, int v, uint8_t pct)
{
    config = c; mv = v; soc = pct; flags = 0x80;
    s_profile = -1; s_volts = s_volts_pct = 0;
    writes = warned = fails = now_ms = zero_until = 0; restarted_ms = fails_after = write_fails_after = -1;
}

static void reads(int pct, int volts)
{
    muse_power_t p = { .battery_pct = 55 };
    assert(read_power(&p) == ESP_OK);
    assert(p.battery_pct == pct && p.battery_mv >= volts - 1 && p.battery_mv <= volts);
    assert(p.battery_pct_unknown == (pct < 0) && !p.usb && !p.charging);
    assert(muse_power_real_battery(&p));   /* a battery there all along: the screen and radio rest as on one */
}

static void says(const char *want)
{
    if (logs != 1 || strcmp(said, want)) {
        fprintf(stderr, "%d lines, the last: %s\n", logs, said);
        exit(1);
    }
}

static int shown(void)
{
    muse_power_t p = { .battery_pct = 55 };
    assert(read_power(&p) == ESP_OK && p.battery_pct_unknown == (p.battery_pct < 0));
    return p.battery_pct;
}

int main(int argc, char **argv)
{
    /* One line a boot, so each is a run of its own. */
    assert(argc == 2);
    switch (atoi(argv[1])) {
    case 1:   /* asleep, and slow to its first voltage */
        gauge(0xF0, 3900, 71); flags = 0x87; zero_until = 500;
        gauge_wake(); reads(-1, 0); assert(!logs);
        now_ms = 500; reads(71, 3900);
        says("CW2017 config 0xf0 at boot, 0x00 now: 3900 mV, 71%, cell profile written; shown: 71%");
        for (int i = 0; i < 9; i++) reads(71, 3900);
        assert(logs == 1);
        return 0;
    case 2:   /* running all along, and no voltage for a while: said on the fifth reading, then no more */
        gauge(0x00, 0, 0); flags = 0x14;   /* its flag is only read with a voltage */
        gauge_wake();
        for (int i = 0; i < 4; i++) reads(-1, 0);
        assert(!logs);
        for (int i = 0; i < 9; i++) reads(-1, 0);
        says("CW2017 config 0x00 at boot, 0x00 now: 0 mV, 0%, cell profile unknown; shown: -1%");
        /* Its first voltage, however late: a percentage from then on (by voltage, with no profile), no more lines. */
        mv = 3840;
        for (int i = 0; i < 10; i++) reads(50, 3840);
        assert(logs == 1);
        return 0;
    case 3:   /* the card's own first start: no profile, 0 % and then none from the gauge */
        gauge(0xF0, 4213, 0); flags = 0x14;
        gauge_wake(); reads(100, 4213);
        says("CW2017 config 0xf0 at boot, 0x00 now: 4212 mV, 0%, cell profile not written, so by voltage; shown: 100%");
        soc = 0xFF; mv = 4211; for (int i = 0; i < 99; i++) reads(100, 4211);
        return 0;
    default: break;
    }

    /* Asleep: 0 mV and 0 % before, the cell's own after. */
    gauge(0xF0, 3900, 71);
    reads(-1, 0);
    gauge_wake();
    assert(writes == 2 && order[0] == 0x30 && order[1] == 0x00 && !warned);
    reads(71, 3900);

    /* Running, whatever its reserved bits say: not one write. */
    gauge(0x00, 3900, 71); gauge_wake(); assert(!writes && !warned);
    gauge(0x05, 3900, 71); gauge_wake(); assert(!writes && !warned);
    /* A restart cut off halfway (a reset between the two writes). */
    gauge(0x30, 3900, 71); gauge_wake(); assert(writes == 2 && config == 0x00);

    /* Its first readings after the start: no percentage yet, then one. */
    gauge(0xF0, 3900, 71); zero_until = 500;
    gauge_wake(); reads(-1, 0); now_ms = 500; reads(71, 3900);

    /* A bus error on any one transfer: tried again. On all of them: said, and no loop. */
    gauge(0xF0, 3900, 71); fails = 1; gauge_wake(); assert(config == 0x00 && !warned);
    /* The restart's own write, or the one that runs it after: the start is tried again. */
    gauge(0xF0, 3900, 71); write_fails_after = 0; gauge_wake(); assert(config == 0x00 && writes == 2 && !warned);
    gauge(0xF0, 3900, 71); write_fails_after = 1; gauge_wake(); assert(config == 0x00 && writes == 3 && !warned);
    assert(order[0] == 0x30 && order[1] == 0x30 && order[2] == 0x00);
    gauge(0xF0, 3900, 71); fails = 99; gauge_wake(); assert(config == 0xF0 && warned == 1 && now_ms < 100);

    /* An empty battery is still one; over 100 is still computing. */
    gauge(0x00, 3300, 0); reads(0, 3300);
    gauge(0x00, 3900, 0xFF); reads(-1, 3900);
    gauge(0x00, 4200, 100); reads(100, 4200);
    gauge(0x00, 2499, 40); reads(-1, 2499);
    gauge(0x00, 2501, 1); reads(1, 2501);
    /* 0 % at a voltage an empty cell can't have: not worked out yet, so no false "Low battery". */
    gauge(0x00, 4213, 0); reads(-1, 4213); soc = 98; reads(98, 4213);
    gauge(0x00, 3599, 0); reads(0, 3599);

    /* By voltage: only without a profile, whatever the gauge says; never under what it had to be measured at. */
    gauge(0x00, 3950, 7); flags = 0x7F; reads(70, 3950);
    gauge(0x00, 3950, 7); reads(7, 3950);
    gauge(0x00, 2499, 7); flags = 0; reads(-1, 2499); mv = 3840; reads(50, 3840);
    /* Its flag can't be read: no percentage this time, and asked again. */
    gauge(0x00, 3840, 7); flags = 0;
    fails_after = 2; reads(-1, 3840); reads(50, 3840);
    /* Every voltage gives 0 to 100, never less for more. */
    for (int v = 2400, last = 0; v < 5200; v++) { int p = volts_pct(v); assert(p >= last && p <= 100); last = p; }
    assert(!volts_pct(3270) && volts_pct(3610) == 5 && volts_pct(3750) == 25 && volts_pct(4200) == 100 && volts_pct(4199) == 99);

    /* A word said dips the voltage for 4 s: it moves by 2 or 3 %, not the 28 it would. */
    int now;
    gauge(0x00, 3840, 0); flags = 0; assert(shown() == 50);
    mv = 3740; for (int i = 0; i < 2; i++) assert(shown() >= 48);
    mv = 3840; for (int i = 0; i < 60; i++) assert((now = shown()) >= 47 && now <= 50);
    /* Between two steps, a flicker of 2 mV shows one number. */
    gauge(0x00, 3950, 0); flags = 0; int still = shown();
    for (int i = 0; i < 200; i++) { mv = 3950 - (i & 1) * 2; assert(shown() == still); }
    gauge(0x00, 3956, 0); flags = 0; still = shown();
    for (int i = 0; i < 200; i++) { mv = 3956 + (i & 1) * 3; assert(shown() == still); }
    /* One reading counts for a sixteenth. */
    gauge(0x00, 3840, 0); flags = 0; shown(); mv = 3680; shown(); assert(s_volts / 16 >= 3829 && s_volts / 16 <= 3831);
    gauge(0x00, 3950, 0); flags = 0; still = shown();
    /* Plugged in, and out: it follows, by 1 % a reading. */
    int was = still;
    mv = 4150; for (int i = 0; i < 200; i++) { now = shown(); assert(now >= was && now <= was + 1); was = now; }
    assert(now >= 92 && now <= 94);
    mv = 4205; for (int i = 0; i < 200; i++) was = now = shown();
    assert(now == 100);
    mv = 3950; for (int i = 0; i < 200; i++) { now = shown(); assert(now <= was && now >= was - 1); was = now; }
    assert(now >= 70 && now <= 72);
    /* A whole discharge, 1 mV every 10 readings: from 100 to 0, never up. */
    gauge(0x00, 4210, 0); flags = 0; was = shown(); assert(was == 100);
    for (; mv > 3200; mv--) for (int i = 0; i < 10; i++) { now = shown(); assert(now <= was && now >= was - 1); was = now; }
    assert(!now);
    /* No reading in between: it carries on from where it was. */
    gauge(0x00, 3840, 0); flags = 0; shown(); mv = 0; reads(-1, 0); mv = 3840; reads(50, 3840);
    /* The gauge gives way to nothing while the bus fails: an error, no number. */
    fails = 1; muse_power_t bad = { .battery_pct = 55 }; assert(read_power(&bad) != ESP_OK); reads(50, 3840);

    s_gauge = NULL;
    muse_power_t p = { 0 };
    assert(read_power(&p) == ESP_ERR_NOT_FOUND);
    puts("ok");
    return 0;
}
"""


class AiPassportBattery(unittest.TestCase):
    def test_gauge(self):
        source = BOARD.read_text()
        defines = "\n".join(re.findall(r"^#define CW_\w+ .*$", source, re.M))
        functions = re.findall(r"^static \w+ s_(?:gauge_was|profile|volts|volts_pct)\b.*$", source, re.M)
        for name in FUNCTIONS:
            found = re.findall(rf"^static \w+ {name}\([^;]*?\)\n\{{\n.*?^\}}\n", source, re.M | re.S)
            self.assertEqual(len(found), 1, name)
            functions.append(found[0])
        # init() starts it once it's found there, before the first reading.
        self.assertRegex(source, r"s_gauge = NULL;\n    \} else \{\n        gauge_wake\(\);\n    \}\n")
        with tempfile.TemporaryDirectory() as d:
            c, exe = Path(d) / "t.c", Path(d) / "t"
            c.write_text("\n".join([FAKE, defines, *functions, MAIN]))
            subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                            "-include", str(ROOT / "tests/host_compat.h"), "-I", str(ROOT / "components/muse"),
                            "-I", str(ROOT / "tests/battery_fakes"), *sanitizer_flags(), str(c), "-o", str(exe)],
                           check=True)
            for run, says in (("0", "ok\n"), ("1", ""), ("2", ""), ("3", "")):
                out = subprocess.run([str(exe), run], capture_output=True, text=True, check=False)
                self.assertEqual((out.returncode, out.stdout), (0, says), out.stderr)


if __name__ == "__main__":
    unittest.main()
