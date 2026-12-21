# Copyright (c) 2026 Rezha Julio
# SPDX-License-Identifier: Apache-2.0
"""Host tests for staged dual-boot OTA phases 1-4.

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
            import os
            env = {k: v for k, v in os.environ.items()
                   if k != "OTA_SIGNING_KEY"}
            subprocess.run([sys.executable, str(MANIFEST_TOOL), str(blob),
                            "--commit", commit, "--built-at", "2026-12-21T04:00:00Z",
                            "--out", str(out)], check=True, capture_output=True,
                           text=True, env=env)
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
        # Every unlink target is the manifest or a path buffer built
        # under .dualboot-ota/ (ota_*_path); never a user file.
        for line in self.writer.splitlines():
            if "unlink(" in line or "remove(" in line:
                self.assertTrue(
                    any(tok in line for tok in
                        ("MANIFEST_PATH", "ota_part_path", "ota_asset_path",
                         "ota_rollback_path", "ota_prune_path")),
                    line)

    def test_no_data_partition_writes(self):
        for forbidden in ("nvs_flash_erase", "esp_partition_erase_range",
                          "spiffs"):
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
        self.assertIn("host->command_timeout_ms = 2000", self.board)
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



class ExfatStagedSourceTest(unittest.TestCase):
    """21 Dec hardware, second round: worker finished in 2.75 s with
    mount ESP_FAIL (FR_NO_FILESYSTEM) and the screen stayed on
    'Checking...', back dead. Root causes: the card is exFAT and IDF
    FatFs cannot mount exFAT; touch_task parked while paused. The
    staged source is now a read-only exFAT reader (state in muse_nvs,
    card never written) and touch never parks while awake."""

    @classmethod
    def setUpClass(cls):
        cls.writer = WRITER.read_text()
        cls.board = BOARD.read_text()
        cls.ui = EINK_UI.read_text()

    def test_touch_never_parks_while_awake(self):
        touch = self.ui.split("static void touch_task", 1)[1].split("\n/* ", 1)[0]
        # The only park is the battery-nap gate (paused AND dark).
        self.assertIn("s_paused && s_dark", touch)
        self.assertEqual(touch.count("portMAX_DELAY"), 2)  # park + touch lock

    def test_resume_always_redraws(self):
        self.assertIn("display resume requested", self.ui)

    def test_exfat_fallback_and_nvs_state(self):
        self.assertIn("sd_raw_init", self.board)
        self.assertIn("sd_read_sectors", self.board)
        self.assertIn("muse_exfat_open", self.writer)
        self.assertIn('nvs_open("dbota"', self.writer)
        # exFAT path never writes the card: manifest write is FAT-only.
        self.assertIn("if (s_exfat) return nvs_state_write", self.writer)

    def test_exfat_reader_fragmented_asset(self):
        import struct
        sec, spc, part = 512, 8, 2048
        fat_lba, heap, clusters = 64, 128, 200
        img = bytearray((part + heap + clusters * spc + 16) * sec)
        mbr = bytearray(sec)
        mbr[446 + 4] = 0x07
        struct.pack_into("<I", mbr, 446 + 8, part)
        mbr[510], mbr[511] = 0x55, 0xAA
        img[0:sec] = mbr
        boot = bytearray(sec)
        boot[3:11] = b"EXFAT   "
        struct.pack_into("<Q", boot, 72, heap + clusters * spc)
        struct.pack_into("<I", boot, 80, fat_lba)
        struct.pack_into("<I", boot, 88, heap)
        struct.pack_into("<I", boot, 92, clusters)
        struct.pack_into("<I", boot, 96, 2)
        boot[108], boot[109], boot[110] = 9, 3, 1
        img[part * sec:(part + 1) * sec] = boot
        fat = {}

        def clus(c):
            return (part + heap + (c - 2) * spc) * sec

        def entry(name, is_dir, first, size, contig=False):
            out = bytearray()
            nb = name.encode("utf-16-le")
            n = (len(name) + 14) // 15
            fe = bytearray(32)
            fe[0], fe[1] = 0x85, 1 + n
            struct.pack_into("<H", fe, 4, 0x10 if is_dir else 0x20)
            out += fe
            se = bytearray(32)
            se[0], se[1], se[3] = 0xC0, 0x03 if contig else 0x01, len(name)
            struct.pack_into("<Q", se, 8, size)
            struct.pack_into("<I", se, 20, first)
            struct.pack_into("<Q", se, 24, size)
            out += se
            for i in range(n):
                ne = bytearray(32)
                ne[0] = 0xC1
                chunk = nb[i * 30:(i + 1) * 30]
                ne[2:2 + len(chunk)] = chunk
                out += ne
            return bytes(out)

        manifest = b'{"schema":1,"project":"Crossplay"}' * 3
        asset = bytearray((i * 7) % 251 for i in range(10000))
        # ESP image header shape: magic at 0, chip id at 12, app
        # descriptor magic at 0x20, project name at 0x50.
        asset[0] = 0xE9
        struct.pack_into("<H", asset, 12, 9)
        struct.pack_into("<I", asset, 0x20, 0xABCD5432)
        asset[0x50:0x50 + 32] = b"Crossplay" + b"\0" * 23
        asset = bytes(asset)
        root = bytearray(32)
        root[0] = 0x81
        root += entry(".dualboot-ota", True, 3, spc * sec)
        img[clus(2):clus(2) + len(root)] = root
        fat[2] = 0xFFFFFFFF
        d = entry("manifest.json", False, 4, len(manifest), True)
        d += entry("crossplay-sticky-dev.bin", False, 6, len(asset))
        img[clus(3):clus(3) + len(d)] = d
        fat[3] = fat[4] = 0xFFFFFFFF
        img[clus(4):clus(4) + len(manifest)] = manifest
        cb = spc * sec
        img[clus(6):clus(6) + cb] = asset[:cb]
        img[clus(9):clus(9) + cb] = asset[cb:2 * cb]
        img[clus(7):clus(7) + len(asset) - 2 * cb] = asset[2 * cb:]
        fat[6], fat[9], fat[7] = 9, 7, 0xFFFFFFFF
        fatsec = bytearray(64 * sec)
        for c, v in fat.items():
            struct.pack_into("<I", fatsec, c * 4, v)
        img[(part + fat_lba) * sec:(part + fat_lba) * sec + len(fatsec)] = fatsec

        harness = r"""
#include <stdio.h>
#include <string.h>
#include "muse_exfat.h"
static FILE *img;
static bool rd(void *c, uint64_t lba, uint32_t n, uint8_t *dst) {
    (void)c; fseek(img, (long)(lba * 512), SEEK_SET);
    return fread(dst, 512, n, img) == n;
}
static bool sink(void *c, const uint8_t *d, size_t n) {
    return fwrite(d, 1, n, (FILE *)c) == n;
}
int main(int argc, char **argv) {
    img = fopen(argv[1], "rb");
    muse_exfat_t fs;
    if (!muse_exfat_open(&fs, rd, NULL)) return 2;
    muse_exfat_file_t dir, mf, af;
    if (!muse_exfat_find(&fs, fs.root_cluster, ".dualboot-ota", &dir)) return 3;
    if (!muse_exfat_find_in(&fs, &dir, "MANIFEST.JSON", &mf)) return 4;
    uint8_t buf[512];
    int64_t n = muse_exfat_read_head(&fs, &mf, buf, sizeof buf);
    printf("manifest %lld %.*s\n", (long long)n, (int)n, buf);
    if (!muse_exfat_find_in(&fs, &dir, "crossplay-sticky-dev.bin", &af)) return 5;
    /* Header read: exactly cap bytes from a larger fragmented file.
     * Regression: this used to fail because the head sink returned
     * false on a full buffer and the stream called that an error. */
    uint8_t head[0x70];
    int64_t hn = muse_exfat_read_head(&fs, &af, head, sizeof head);
    if (hn != (int64_t)sizeof head) return 7;
    if (head[0] != 0xE9) return 8;
    uint32_t magic; memcpy(&magic, head + 0x20, 4);
    if (magic != 0xABCD5432u) return 9;
    if (strcmp((const char *)head + 0x50, "Crossplay") != 0) return 10;
    /* Exact-cap read of the contiguous manifest, and a 512-byte head. */
    if (muse_exfat_read_head(&fs, &mf, buf, (size_t)mf.size) != (int64_t)mf.size) return 11;
    if (muse_exfat_read_head(&fs, &af, buf, sizeof buf) != (int64_t)sizeof buf) return 12;
    printf("head %lld ok\n", (long long)hn);
    FILE *out = fopen(argv[2], "wb");
    static uint8_t chunk[4096];
    int64_t got = muse_exfat_stream(&fs, &af, chunk, sizeof chunk, sink, out);
    fclose(out);
    printf("asset %lld\n", (long long)got);
    return got == (int64_t)af.size ? 0 : 6;
}
"""
        with tempfile.TemporaryDirectory() as td:
            td = pathlib.Path(td)
            (td / "card.img").write_bytes(img)
            (td / "harness.c").write_text(harness)
            muse_dir = ROOT / "components/muse"
            subprocess.run(
                ["cc", "-Wall", "-Wextra", "-I", str(muse_dir),
                 str(td / "harness.c"), str(muse_dir / "muse_exfat.c"),
                 "-o", str(td / "harness")],
                check=True, capture_output=True, text=True)
            run = subprocess.run([str(td / "harness"), str(td / "card.img"),
                                  str(td / "out.bin")],
                                 check=True, capture_output=True, text=True)
            self.assertIn("manifest 102", run.stdout)
            self.assertIn("asset 10000", run.stdout)
            self.assertEqual((td / "out.bin").read_bytes(), asset)



class HealthSignatureCoreTest(unittest.TestCase):
    """Pure decisions: canonical string, base64, commit match, health."""

    HARNESS = r"""
#include <stdio.h>
#include <string.h>
#include "muse_dualboot_ota_core.h"
int main(void) {
    muse_dbota_manifest_fields_t f = {
        .schema = 1, .project = "muse-gadget",
        .repo = "rezhajulio/muse-gadget-sdk", .branch = "dev",
        .commit = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
        .short_ = "aaaaaaa", .built_at = "2026-12-21T00:00:00Z",
        .asset = "x.bin", .size = 3,
        .sha256 = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb",
        .slot = "app1", .min_table = "v3",
    };
    char buf[640];
    int n = muse_dbota_canonical(&f, buf, sizeof(buf));
    printf("canonical %d %s\n", n, buf);
    f.project = "a|b";
    printf("canonical_pipe %d\n", muse_dbota_canonical(&f, buf, sizeof(buf)));
    f.project = "muse-gadget"; f.repo = "";
    printf("canonical_empty %d\n", muse_dbota_canonical(&f, buf, sizeof(buf)));
    uint8_t out[64];
    /* 64 zero bytes base64. Decode before reading out[]: printf
     * argument evaluation order is unspecified. */
    int b64_n = muse_dbota_b64_decode(
        "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA==",
        out, sizeof(out));
    printf("b64_sig %d %d\n", b64_n, out[0] + out[63]);
    printf("b64_bad %d\n", muse_dbota_b64_decode("not!base64", out, sizeof(out)));
    printf("b64_short %d\n", muse_dbota_b64_decode("AAA", out, sizeof(out)));
    printf("b64_pad_mid %d\n", muse_dbota_b64_decode("AA=A", out, sizeof(out)));
    printf("match_full %d\n", muse_dbota_commit_matches(
        "44c2b7f000000000000000000000000000000000", "44c2b7f"));
    printf("match_unknown %d\n", muse_dbota_commit_matches("unknown", "unknown"));
    printf("match_short %d\n", muse_dbota_commit_matches("abc", "abc"));
    printf("health_confirm %d\n", muse_dbota_health_decide(
        "written", "bbbbbbb200000000000000000000000000000000", "bbbbbbb2"));
    printf("health_mismatch %d\n", muse_dbota_health_decide(
        "written", "bbbbbbb2", "aaaaaaa1"));
    printf("health_staged %d\n", muse_dbota_health_decide(
        "staged", "bbbbbbb2", "bbbbbbb2"));
    /* CrossPlay stages Muse at the fixed SD name while the signed
     * manifest asset stays versioned: health-confirm/archive must
     * accept muse-sticky-dualboot-<short>.bin for that short. */
    printf("versioned_ok %d %s\n", muse_dbota_muse_asset_is_versioned(
        "muse-sticky-dualboot-abc1234.bin", "abc1234"),
        muse_dbota_muse_archive_fallback_asset(
            "muse-sticky-dualboot-abc1234.bin", "abc1234"));
    printf("versioned_wrong_short %d %d\n", muse_dbota_muse_asset_is_versioned(
        "muse-sticky-dualboot-abc1234.bin", "def5678"),
        muse_dbota_muse_archive_fallback_asset(
            "muse-sticky-dualboot-abc1234.bin", "def5678") != NULL);
    printf("fixed_no_fallback %d %d\n", muse_dbota_muse_asset_is_versioned(
        "muse-sticky-dualboot.bin", "abc1234"),
        muse_dbota_muse_archive_fallback_asset(
            "muse-sticky-dualboot.bin", "abc1234") != NULL);
    printf("versioned_bad_spellings %d%d%d%d\n",
        muse_dbota_muse_asset_is_versioned(
            "muse-sticky-dualboot-ABC1234.bin", "ABC1234"),
        muse_dbota_muse_asset_is_versioned(
            "muse-sticky-dualboot-abc12345.bin", "abc1234"),
        muse_dbota_muse_asset_is_versioned(
            "muse-sticky-dualboot-abc123.bin", "abc123"),
        muse_dbota_muse_asset_is_versioned(
            "../muse-sticky-dualboot-abc1234.bin", "abc1234"));
    printf("versioned_null %d %d\n", muse_dbota_muse_asset_is_versioned(
        NULL, "abc1234"),
        muse_dbota_muse_archive_fallback_asset(NULL, NULL) != NULL);
    /* The versioned spelling is also a plain staged basename. */
    printf("versioned_basename_ok %d\n", muse_dualboot_ota_asset_name_ok(
        "muse-sticky-dualboot-abc1234.bin"));
    return 0;
}
"""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        td = pathlib.Path(cls.tmp.name)
        (td / "harness.c").write_text(cls.HARNESS)
        subprocess.run(
            ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
             f"-I{CORE.parent}", str(td / "harness.c"), "-o", str(td / "harness")],
            check=True, capture_output=True, text=True)
        out = subprocess.run([str(td / "harness")], check=True,
                             capture_output=True, text=True).stdout
        cls.lines = dict(line.split(" ", 1) for line in out.splitlines())

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_canonical(self):
        n, s = self.lines["canonical"].split(" ", 1)
        self.assertEqual(s, "1|muse-gadget|rezhajulio/muse-gadget-sdk|dev|"
                            + "a" * 40 + "|aaaaaaa|2026-12-21T00:00:00Z|x.bin|3|"
                            + "b" * 64 + "|app1|v3")
        self.assertEqual(int(n), len(s))
        self.assertEqual(self.lines["canonical_pipe"], "-1")
        self.assertEqual(self.lines["canonical_empty"], "-1")

    def test_b64(self):
        self.assertEqual(self.lines["b64_sig"], "64 0")
        self.assertEqual(self.lines["b64_bad"], "-1")
        self.assertEqual(self.lines["b64_short"], "-1")
        self.assertEqual(self.lines["b64_pad_mid"], "-1")

    def test_commit_match_and_health(self):
        # health NONE=0 CONFIRM=1 MISMATCH=2
        self.assertEqual(self.lines["match_full"], "1")
        self.assertEqual(self.lines["match_unknown"], "0")
        self.assertEqual(self.lines["match_short"], "0")
        self.assertEqual(self.lines["health_confirm"], "1")
        self.assertEqual(self.lines["health_mismatch"], "2")
        self.assertEqual(self.lines["health_staged"], "0")

    def test_versioned_muse_asset_fixed_staging_name(self):
        # Written manifest asset muse-sticky-dualboot-<short>.bin,
        # staged file at fixed muse-sticky-dualboot.bin.
        self.assertEqual(self.lines["versioned_ok"],
                         "1 muse-sticky-dualboot.bin")
        self.assertEqual(self.lines["versioned_wrong_short"], "0 0")
        self.assertEqual(self.lines["fixed_no_fallback"], "0 0")
        self.assertEqual(self.lines["versioned_bad_spellings"], "0000")
        self.assertEqual(self.lines["versioned_null"], "0 0")
        self.assertEqual(self.lines["versioned_basename_ok"], "1")


class Ed25519VerifyTest(unittest.TestCase):
    """Device verifier against RFC 8032 and a canonical-string vector
    cross-checked with OpenSSL when the vector was generated."""

    def test_verify(self):
        muse_dir = ROOT / "components/muse"
        harness = r"""
#include <stdio.h>
#include <string.h>
#include <openssl/sha.h>
#include "muse_ed25519.h"
static void sha512(void *ctx, const uint8_t *d, size_t n, uint8_t out[64]) {
    (void)ctx; SHA512(d, n, out);
}
static void unhex(const char *s, uint8_t *out) {
    for (int i = 0; s[2*i]; i++) { unsigned v; sscanf(s+2*i, "%2x", &v); out[i] = v; }
}
int main(void) {
    uint8_t pub[32], sig[64];
    unhex("d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a", pub);
    unhex("e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e06522490155"
          "5fb8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b", sig);
    printf("rfc1 %d\n", muse_ed25519_verify(pub, sig, NULL, 0, sha512, NULL));
    sig[10] ^= 1;
    printf("tampered %d\n", muse_ed25519_verify(pub, sig, NULL, 0, sha512, NULL));
    unhex("487f251ef0c6b4d2234d02b64f4631d91bbc4d5eb012a1cc50f0c6e3afc57dc0", pub);
    unhex("535deded7fc52bd19d75cd7dba1e80b70d8be583c1c54999ad42fc16ac75ee2"
          "fe5d0b2a542a99afa5c89c27bfd98e36b9cac530188375a7fdfdef77ec5dc750c", sig);
    const char *msg = "1|muse-gadget|rezhajulio/muse-gadget-sdk|dev|abc|abc|"
                      "2026-12-21T00:00:00Z|x.bin|123|ff|app1|v3";
    printf("canon %d\n", muse_ed25519_verify(pub, sig, (const uint8_t *)msg,
                                             strlen(msg), sha512, NULL));
    printf("wrongmsg %d\n", muse_ed25519_verify(pub, sig,
                                                (const uint8_t *)"x", 1, sha512, NULL));
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as td:
            td = pathlib.Path(td)
            (td / "harness.c").write_text(harness)
            subprocess.run(
                ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2",
                 f"-I{muse_dir}", str(td / "harness.c"),
                 str(muse_dir / "muse_ed25519.c"), "-lcrypto",
                 "-o", str(td / "harness")],
                check=True, capture_output=True, text=True)
            out = subprocess.run([str(td / "harness")], check=True,
                                 capture_output=True, text=True).stdout
        self.assertIn("rfc1 1", out)
        self.assertIn("tampered 0", out)
        self.assertIn("canon 1", out)
        self.assertIn("wrongmsg 0", out)


class SigningTest(unittest.TestCase):
    """CI signer: RFC vector, canonical parity with the C core, and
    the wrong-key -> unsigned transition guard."""

    @classmethod
    def setUpClass(cls):
        sys.path.insert(0, str(ROOT / "tools"))
        import ed25519_sign
        cls.ed = ed25519_sign

    def test_rfc8032(self):
        seed = bytes.fromhex(
            "9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60")
        self.assertEqual(self.ed.public_key(seed).hex(),
                         "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a")
        self.assertEqual(self.ed.sign(seed, b"").hex(),
                         "e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e06522490155"
                         "5fb8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b")

    def test_canonical_and_checked_signing(self):
        import base64
        m = {"schema": 1, "project": "muse-gadget",
             "repo": "rezhajulio/muse-gadget-sdk", "branch": "dev",
             "commit": "a" * 40, "short": "aaaaaaa",
             "built_at": "2026-12-21T00:00:00Z", "asset": "x.bin",
             "size": 3, "sha256": "b" * 64, "slot": "app1",
             "min_table": "v3", "signature": None}
        self.assertEqual(
            self.ed.canonical(m),
            ("1|muse-gadget|rezhajulio/muse-gadget-sdk|dev|" + "a" * 40
             + "|aaaaaaa|2026-12-21T00:00:00Z|x.bin|3|" + "b" * 64
             + "|app1|v3").encode())
        seed = bytes.fromhex(
            "9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60")
        secret = base64.b64encode(seed).decode()
        # This seed is not the embedded OTA key: checked signing must
        # publish unsigned, never signed-invalid.
        self.assertIsNone(self.ed.sign_manifest_checked(m, secret)["signature"])
        signed = self.ed.sign_manifest(m, secret)
        sig = base64.b64decode(signed["signature"])
        self.assertTrue(self.ed.verify(self.ed.public_key(seed), sig,
                                       self.ed.canonical(m)))
        self.assertFalse(self.ed.verify(self.ed.public_key(seed), sig, b"x"))

    def test_manifest_tool_signs_with_env(self):
        import base64
        import os
        with tempfile.TemporaryDirectory() as td:
            td = pathlib.Path(td)
            blob = td / "muse-sticky-dualboot-abc1234.bin"
            blob.write_bytes(b"\xe9fake" * 10)
            out = td / "manifest.json"
            env = {**os.environ,
                   "OTA_SIGNING_KEY": base64.b64encode(b"\x01" * 32).decode()}
            subprocess.run([sys.executable, str(MANIFEST_TOOL), str(blob),
                            "--commit", "a" * 40,
                            "--built-at", "2026-12-21T04:00:00Z",
                            "--out", str(out)],
                           check=True, capture_output=True, text=True, env=env)
            # Wrong key for the embedded pubkey: unsigned, not invalid.
            self.assertIsNone(json.loads(out.read_text())["signature"])


class HealthSignatureSourceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.writer = WRITER.read_text()

    def test_embedded_pubkey(self):
        self.assertIn("0x9b, 0x70, 0xc7, 0xca", self.writer)
        tools = (ROOT / "tools/ed25519_sign.py").read_text()
        self.assertIn("9b70c7ca3a3b31927e7726c67e7a10c63e67f41af87b3ed516e7c56706df4710",
                      tools)

    def test_signature_policy(self):
        self.assertIn("SIG_INVALID", self.writer)
        self.assertIn("unsigned; accepting", self.writer)
        self.assertIn("manifest signature invalid", self.writer)

    def test_exfat_read_only_and_no_self_download(self):
        # Muse never downloads or stages its own update (CrossPlay
        # does; the exFAT card is read-only in Muse): no HTTPS fetch,
        # no release URL, no check/download entry points or UI.
        for forbidden in ("esp_http_client", "esp_crt_bundle_attach",
                          "releases/download/dev-latest",
                          "muse_dualboot_ota_own_check",
                          "muse_dualboot_ota_own_download",
                          "Check for Muse update",
                          "Download & stage"):
            self.assertNotIn(forbidden, self.writer)
        settings = (ROOT / "components/muse/eink/"
                    "muse_eink_settings.cpp").read_text()
        for forbidden in ("Check for Muse update", "Download & stage",
                          "ACT_OWN_CHECK", "ACT_OWN_DOWNLOAD"):
            self.assertNotIn(forbidden, settings)
        # Health confirmation + rollback state stay.
        self.assertIn("last_applied", self.writer)
        self.assertIn("health-confirmed", self.writer)
        # No raw sector writes anywhere in the OTA module.
        self.assertNotIn("sd_write_sectors", self.writer)
        self.assertNotIn("sdmmc_write", self.writer)

    def test_archive_accepts_versioned_asset_fixed_file(self):
        # CrossPlay stages Muse at muse-sticky-dualboot.bin but the
        # signed manifest asset is muse-sticky-dualboot-<short>.bin:
        # archive must try the fixed fallback name, and only move a
        # file matching the manifest size + SHA-256.
        archive = self.writer.split(
            "static bool archive_muse_rollback", 1)[1].split(
            "/* Muse update confirmed healthy", 1)[0]
        self.assertIn("muse_dbota_muse_archive_fallback_asset", archive)
        self.assertIn("file_sha256_hex(ota_asset_path, m->size, hex)",
                      archive)
        self.assertIn("strcasecmp(hex, m->sha256)", archive)
        # Health-confirm itself keys on state + commit, not the
        # asset spelling.
        self.assertIn("muse_dbota_health_decide(m->state, m->commit",
                      self.writer)

    def test_unlinks_stay_inside_ota_dir(self):
        for line in self.writer.splitlines():
            if "unlink(" in line:
                self.assertTrue(
                    any(tok in line for tok in
                        ("MANIFEST_PATH", "ota_part_path", "ota_asset_path",
                         "ota_rollback_path", "ota_prune_path")),
                    line)


if __name__ == "__main__":
    unittest.main()
