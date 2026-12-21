<!--
Copyright (c) 2026 Rezha Julio

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
-->

# QEMU testing (ESP32-S3, reTerminal Sticky dual boot)

How the Sticky dual-boot build was tested in Espressif QEMU before any
hardware flashing (2026-12-12 smoke test, 2026-12-15 dual-boot layout
test). This documents what was actually run, including the workarounds;
it is not a general QEMU tutorial.

## What QEMU can and cannot prove here

Useful for:

- Bootloader + partition table parsing, OTA slot selection from otadata
  (sequence numbers, alternating sectors, CRC).
- Foreign-slot detection (`muse_dualboot`), OTA self-update refusal,
  switch-back via `esp_ota_set_boot_partition`, and otadata advancing
  after a switch.
- NVS init/identity, settings load, graceful handling of missing I2C
  peripherals, and the EPD panel probe code path executing.

Not emulated, so hardware-only: Wi-Fi radio, BLE pairing, the e-paper
panel (no BUSY line ever answers), touch, microphone, sleep/power.
Flash larger than 16 MB cannot be emulated either — a partition beyond
`0x1000000` cannot be boot-tested this way (and, separately, a
bootloader built for 16 MB rejects such a table on real 32 MB hardware;
that failure was only found on the device).

## Prerequisites

- ESP-IDF v6.0.3 (the version this firmware builds with), target
  `esp32s3`.
- Espressif QEMU: `idf_tools.py install qemu-xtensa`
  (tested with `qemu-xtensa@esp_develop_9.2.2_20260417`). It needs
  `libslirp.so.0`; if the host lacks it, supply it via `LD_LIBRARY_PATH`.

## The octal-PSRAM segfault and the QEMU-only overlay

The Sticky has octal PSRAM. Booting the device build as-is
(`idf.py qemu` defaults, `-global driver=ssi_psram,property=is_octal,value=true`)
runs ROM + bootloader, parses the partition table, loads the app — then
the **host QEMU process segfaults** (exit 139) before any app log. This
reproduced with stock and modified images alike; it is a QEMU
octal-PSRAM issue, not a firmware bug. Disabling octal emulation is not
a fix either: PSRAM init fails and the app aborts in
`mbedtls_psa_crypto_init_fn` and reboot-loops.

Workaround: a separate QEMU-only build with quad PSRAM forced via an
extra sdkconfig overlay:

```
# sdkconfig.qemu-overlay — QEMU ONLY, never flash this build.
# Sticky hardware PSRAM is octal; this build will not work on it.
CONFIG_SPIRAM_MODE_OCT=n
CONFIG_SPIRAM_MODE_QUAD=y
CONFIG_SPIRAM_SPEED_40M=y
CONFIG_SPIRAM_SPEED_80M=n
```

Build it in its own directory so the device build is untouched, e.g.
add the overlay to `SDKCONFIG_DEFAULTS` after the board overlays (and
after `devices/sdkconfig.reterminal-sticky-dualboot` for the dual-boot
config) with `-B build-qemu-sticky`.

> **Never flash a binary built with this overlay.** Name QEMU outputs
> distinctly (`qemu-*.bin`) and keep them out of release assets.

## Assembling a flash image

QEMU boots a single merged flash file. For the dual-boot test we
assembled a 16 MB image mimicking the target device layout (our
example: partition table at `0x8000`, `app0` at `0x10000`, `app1` at
`0x800000` (table v3), `muse_nvs` at `0xff0000` — see
`partitions_sticky_dualboot.csv`):

| Offset | Content |
|---|---|
| `0x0` | bootloader (`bootloader.bin` from the build) |
| `0x8000` | partition table (`partition_table/partition-table.bin`) |
| `0xe000` | otadata image selecting the Muse slot |
| `0x10000` | foreign firmware in `app0` (see stub below) |
| `0x800000` | QEMU-variant Muse build in `app1` |
| elsewhere | `0xFF` (erased) |

Assembly was a small script (manual step, not in-tree): create a
`0xFF`-filled 16 MB bytearray and splice each part in at its offset.

Otadata was generated, not hand-edited: two 32-byte
`esp_ota_select_entry_t` records, one per 4 KB sector, each
`ota_seq` + 20 label bytes + `ota_state` + CRC, where
`crc = esp_rom_crc32_le(0xFFFFFFFF, &ota_seq, 4)` and the selected slot
is `(ota_seq - 1) % app_count`. State `0xFFFFFFFF`
(`ESP_OTA_IMG_UNDEFINED`) matches what the neighbouring firmware
writes. To boot Muse in `app1` with a previous seq=1 entry preserved,
write seq=2 in sector 1. Verify your generator against a known dump
before trusting it (seq=1 must give CRC `0x4743989a`).

The foreign slot held a stub: a minimal real IDF app whose project
name differs from Muse's (`crosspoint-stub`), so descriptor-based
foreign detection sees a genuine foreign image. An earlier iteration
patched the project name inside a Muse image; that exercised detection
and the switch attempt, but `esp_ota_set_boot_partition` correctly
rejected it (`ESP_ERR_OTA_VALIDATE_FAILED`, checksum) — useful as a
failure-mode test, but use a properly built stub for the success path.

## Running

`idf.py qemu` produces `qemu_flash.bin`/`qemu_efuse.bin` and prints the
exact command; for a hand-assembled image, run QEMU directly with the
same shape:

```sh
timeout 90 qemu-system-xtensa -M esp32s3 -m 32M \
  -drive file=qemu-flash.bin,if=mtd,format=raw \
  -drive file=qemu_efuse.bin,if=none,format=raw,id=efuse \
  -global driver=nvram.esp32s3.efuse,property=drive,value=efuse \
  -global driver=timer.esp32s3.timg,property=wdt_disable,value=true \
  -serial file:qemu-uart.log -nographic
```

Notes:

- The 90 s `timeout` is the harness: after the EPD probe the firmware
  waits on a panel BUSY QEMU cannot provide, so the log goes quiet.
  Silence after the probe with no panic/abort/backtrace is a pass;
  exit 124 (timeout kill) is expected.
- Work on a **copy** of the flash image per run. QEMU writes otadata
  and NVS back into the file; inspecting the run image afterwards is
  how we verified seq advancing (below), but reusing it changes the
  next boot.
- Unconnected GPIO5/6 read **low** in QEMU (pull-ups are not
  emulated), so the dual-boot "hold both side keys 2 s at boot"
  fallback fires on every boot. In this layout that is a feature: it
  drives the full switch-back loop unattended. On hardware the
  pull-ups keep the keys high unless held.

## What to assert in the log

Smoke test (single slot):

- `esp_psram: Found 8MB PSRAM device`, `Calling app_main()`.
- `Muse Gadget starting`, board identified
  (`board: Seeed reTerminal Sticky`), identity
  `node_id=gadget-000000` (no token provisioned).
- BQ27220 and GT911 I2C probes time out and are handled gracefully
  ("retrying later", "buttons remain active") — no abort.
- EPD probe executes: `[EPD] Sticky CMD 0x70 reply 00, BUSY idle low:
  SSD1677`. Reply `00` is expected in QEMU (no panel answers); it
  proves the probe path runs, not which panel a unit has.

Dual-boot layout test:

- Bootloader prints the expected partition table and
  `Loaded app from partition at offset 0x800000` (Muse slot selected
  by otadata seq=2).
- `muse_dualboot: dual boot: other slot 'app0' holds
  'crosspoint-stub'; OTA self-update disabled, Settings > Switch
  firmware available`.
- Side-key fallback fires (GPIO quirk above):
  `side keys held at boot`, then after 2 s
  `deliberate 2000 ms hold: switching firmware` and
  `boot partition set to 'app0' (crosspoint-stub @0x10000); restarting`.
- After restart: `Loaded app from partition at offset 0x10000` and the
  stub's `app_main` runs — the switch loop closed.
- In the run image afterwards, otadata shows the next seq (3),
  state UNDEFINED, valid CRC, selecting `app0`.

This test caught a real bug before hardware: with stock app-signing
verification on, `esp_ota_set_boot_partition(app0)` failed
`ESP_ERR_OTA_VALIDATE_FAILED` ("image valid, signature bad") against
the unsigned foreign app, which would have broken switch-back on the
device. The dual-boot overlay therefore disables signing verification
and bootloader rollback (see
`devices/sdkconfig.reterminal-sticky-dualboot`).

## Cleanup

- Delete or clearly quarantine QEMU flash images and the quad-PSRAM
  build directory after testing; they must never be flashed or
  published as release assets.
- Keep the UART logs with the test report — they are the evidence for
  the assertions above.
