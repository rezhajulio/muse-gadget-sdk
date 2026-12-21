# Copyright (c) 2026 Rezha Julio
# SPDX-License-Identifier: Apache-2.0
"""Host tests for the staged dual-boot OTA guard and release manifest.

The guard (components/muse_restart/include/muse_dualboot_ota_core.h) is
the only path that may write the neighbour slot; every mismatch must
refuse. Also pins the data-safety invariants of the writer source: it
never formats, never erases/writes a data partition, and unlinks only
its own manifest inside .dualboot-ota/.
"""

from __future__ import annotations

import hashlib
import json
import pathlib
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "components/muse_restart/include/muse_dualboot_ota_core.h"
WRITER = ROOT / "components/muse/muse_dualboot_ota.c"
BOARD = ROOT / "components/muse/boards/board_reterminal_sticky.c"
EINK_UI = ROOT / "components/muse/eink/muse_eink_ui.cpp"
MANIFEST_TOOL = ROOT / "tools/make_dualboot_manifest.py"

HARNESS = r"""
#include <stdio.h>
#include <string.h>
#include "muse_dualboot_ota_core.h"

static muse_dualboot_staged_check_t good(void) {
    muse_dualboot_staged_check_t c = {
        .state = "staged", .attempts = 0,
        .manifest_project = "Crossplay", .image_project = "Crossplay",
        .slot_project = "Crossplay", .running_project = "muse-gadget",
        .manifest_slot = "app0", .target_label = "app0", .running_label = "app1",
        .chip_id = 0x0009, .image_size = 7476864, .slot_size = 0x7f0000,
        .min_table = "v3", .live_table_v3 = true,
        .size_matches = true, .sha256_matches = true,
        .battery_pct = 80, .usb_power = false,
    };
    return c;
}
#define CHECK(name, expr) do { \
    muse_dualboot_staged_check_t c = good(); expr; \
    const char *why = NULL; \
    int ok = muse_dualboot_staged_check_ok(&c, &why); \
    printf("%s %d %s\n", name, ok, why ? why : "-"); \
} while (0)
int main(void) {
    CHECK("good", );
    CHECK("writing_retry1", c.state = "writing"; c.attempts = 1);
    CHECK("writing_attempts2", c.state = "writing"; c.attempts = 2);
    CHECK("state_written", c.state = "written");
    CHECK("state_downloading", c.state = "downloading");
    CHECK("state_failed", c.state = "failed");
    CHECK("project_image", c.image_project = "muse-gadget");
    CHECK("project_slot", c.slot_project = "CrossPoint");
    CHECK("project_running", c.manifest_project = c.image_project = c.slot_project = "muse-gadget");
    CHECK("slot_app1", c.manifest_slot = "app1");
    CHECK("slot_running", c.target_label = "app1"; c.manifest_slot = "app1");
    CHECK("chip_esp32", c.chip_id = 0x0000);
    CHECK("size_mismatch", c.size_matches = false);
    CHECK("sha_mismatch", c.sha256_matches = false);
    CHECK("too_big", c.image_size = 0x7f0001);
    CHECK("min_table_v2", c.min_table = "v2");
    CHECK("live_not_v3", c.live_table_v3 = false);
    CHECK("battery_29", c.battery_pct = 29);
    CHECK("battery_30", c.battery_pct = 30);
    CHECK("battery_unknown", c.battery_pct = -1);
    CHECK("battery_low_usb", c.battery_pct = 5; c.usb_power = true);
    const char *names[] = {"crossplay-sticky-dev.bin", "../books/x.bin", "/sdcard/x.bin",
                           ".hidden.bin", "a..bin", "x.epub", "x.bin ", "a/b.bin", ""};
    for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); i++)
        printf("asset%u %d\n", i, muse_dualboot_ota_asset_name_ok(names[i]));
    return 0;
}
"""


class GuardTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        src = pathlib.Path(cls.tmp.name) / "harness.c"
        src.write_text(HARNESS)
        exe = pathlib.Path(cls.tmp.name) / "harness"
        subprocess.run(
            ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
             f"-I{CORE.parent}", str(src), "-o", str(exe)],
            check=True, capture_output=True, text=True)
        out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
        cls.results = {}
        for line in out.splitlines():
            parts = line.split(" ", 2)
            cls.results[parts[0]] = (parts[1] == "1", parts[2] if len(parts) > 2 else "")

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_allowed(self):
        for name in ("good", "writing_retry1", "battery_30", "battery_low_usb"):
            self.assertTrue(self.results[name][0], name)

    def test_refused(self):
        for name in ("writing_attempts2", "state_written", "state_downloading",
                     "state_failed", "project_image", "project_slot", "project_running",
                     "slot_app1", "slot_running", "chip_esp32", "size_mismatch",
                     "sha_mismatch", "too_big", "min_table_v2", "live_not_v3",
                     "battery_29", "battery_unknown"):
            ok, why = self.results[name]
            self.assertFalse(ok, name)
            self.assertNotEqual(why, "-", name)

    def test_asset_names(self):
        self.assertTrue(self.results["asset0"][0])          # plain .bin basename
        for i in range(1, 9):                                # traversal/hidden/not-bin
            self.assertFalse(self.results[f"asset{i}"][0], f"asset{i}")


class ManifestToolTest(unittest.TestCase):
    def test_manifest_fields(self):
        with tempfile.TemporaryDirectory() as td:
            td = pathlib.Path(td)
            blob = td / "muse-sticky-dualboot-abc1234.bin"
            blob.write_bytes(b"\xe9fake-image" * 100)
            out = td / "manifest.json"
            commit = "a" * 40
            subprocess.run([sys.executable, str(MANIFEST_TOOL), str(blob),
                            "--commit", commit, "--built-at", "2026-12-21T04:00:00Z",
                            "--out", str(out)], check=True, capture_output=True, text=True)
            m = json.loads(out.read_text())
            self.assertEqual(m, {
                "schema": 1, "project": "muse-gadget",
                "repo": "rezhajulio/muse-gadget-sdk", "branch": "dev",
                "commit": commit, "short": "aaaaaaa",
                "built_at": "2026-12-21T04:00:00Z",
                "asset": blob.name, "size": blob.stat().st_size,
                "sha256": hashlib.sha256(blob.read_bytes()).hexdigest(),
                "slot": "app1", "min_table": "v3", "signature": None,
            })


class DataSafetySourceTest(unittest.TestCase):
    """The writer must never endanger user data, by construction."""

    @classmethod
    def setUpClass(cls):
        cls.writer = WRITER.read_text()
        cls.board = BOARD.read_text()

    def test_never_formats(self):
        self.assertIn(".format_if_mount_failed = false", self.board)
        self.assertNotIn("format_if_mount_failed = true", self.board)

    def test_only_own_manifest_unlinked(self):
        for line in self.writer.splitlines():
            if "unlink(" in line or "remove(" in line:
                self.assertIn("MANIFEST_PATH", line, line)

    def test_no_data_partition_writes(self):
        for forbidden in ("nvs_flash_erase", "esp_partition_erase_range",
                          "muse_nvs", "spiffs"):
            self.assertNotIn(forbidden, self.writer)

    def test_writes_only_neighbour_slot(self):
        self.assertIn("esp_ota_begin(foreign,", self.writer)
        self.assertNotIn("esp_ota_set_boot_partition", self.writer)
        self.assertIn("muse_dualboot_staged_update_allowed(&check", self.writer)

    def test_no_boot_or_background_check(self):
        # Screen-enter is the only checker entry point.
        self.assertEqual(self.writer.count("xTaskCreate(check_worker"), 1)
        self.assertIn("muse_dualboot_ota_screen_enter", self.writer)


class SdCheckCannotWedgeUiTest(unittest.TestCase):
    """21 Dec hardware: Switch screen stuck on 'Checking SD card...',
    back dead. Display pause must suppress presents only, never park
    the UI task that handles touch/back; the check has a watchdog;
    SD locks and card commands are bounded."""

    @classmethod
    def setUpClass(cls):
        cls.writer = WRITER.read_text()
        cls.board = BOARD.read_text()
        cls.ui = EINK_UI.read_text()

    def test_pause_does_not_park_ui_task(self):
        # No indefinite wait in ui_task itself (touch_task may block).
        ui_task = self.ui.split("static void ui_task", 1)[1].split("\nstatic void layout", 1)[0]
        self.assertNotIn("ulTaskNotifyTake(pdTRUE, portMAX_DELAY)", ui_task)
        self.assertIn("s_paused ? pdMS_TO_TICKS(100)", self.ui)
        # Present is suppressed while paused, touch handling is not.
        self.assertIn("redraw && !s_paused", self.ui)
        self.assertIn("handle_touch();", self.ui)

    def test_pause_ack_drained_and_bounded(self):
        self.assertIn("xSemaphoreTake(s_pause_ack, 0)", self.ui)  # stale ack drain
        self.assertIn("xSemaphoreTake(s_pause_ack, pdMS_TO_TICKS(5000))", self.ui)
        self.assertIn("xTaskGetCurrentTaskHandle() != s_task", self.ui)

    def test_check_watchdog(self):
        self.assertIn("check_watchdog", self.writer)
        self.assertIn("CHECK_TIMEOUT_US", self.writer)
        self.assertIn("SD check timed out", self.writer)
        # Timed-out check does not block switching away.
        self.assertIn("s_check_timed_out == s_check_gen", self.writer)

    def test_sd_locks_and_commands_bounded(self):
        self.assertNotIn("xSemaphoreTake(s_sd_lock, portMAX_DELAY)", self.board)
        self.assertIn("host.command_timeout_ms = 2000", self.board)
        # Panel deselected before probing the card on the shared bus.
        self.assertIn("gpio_set_level(GPIO_NUM_15, 1)", self.board)

    def test_mount_failure_surfaces_and_retries(self):
        # Hardware log 21 Dec: cmd=5 SDIO probe answered R1, mount then
        # failed ESP_FAIL and the UI wedged. No SDIO probe for a memory
        # card, one rail power-cycle retry, real error on screen.
        overlay = (ROOT / "devices/sdkconfig.reterminal-sticky-dualboot").read_text()
        self.assertIn("CONFIG_SD_ENABLE_SDIO_SUPPORT=n", overlay)
        self.assertIn("power-cycling rail and retrying", self.board)
        self.assertIn("SD mount failed (%s)", self.writer)
        self.assertNotIn("No SD card. Insert", self.writer)


if __name__ == "__main__":
    unittest.main()
