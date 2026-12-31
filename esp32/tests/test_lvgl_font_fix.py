#!/usr/bin/env python3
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
"""LVGL 9.6.0 keeps its compressed-font decoder's state in one global, so two
glyphs decoded at once (two software draw units, the subtitle band) corrupt
each other. The build compiles a copy of lv_font_fmt_txt.c with upstream's fix
for it, lvgl/lvgl#10976, #10835's, and a check that the decoder got its line
buffers (cmake/lvgl_font_fix.cmake), in the firmware's LVGL and the
simulator's; tests/test_cjk_noto_compressed.py decodes with the copy on two
threads at once and with an allocator that fails.

This runs the build's own functions (`cmake -P`) on LVGL 9.6.0's file
(tests/vectors/lvgl/font_fmt_txt_9.6.0.c, verbatim after LVGL's notice) in an
LVGL tree: 9.6.0 builds the pinned copy, and another LVGL version, text the
edits weren't made for, or an LVGL without the file stops the build.
"""
import hashlib
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIX = ROOT / "cmake/lvgl_font_fix.cmake"
REL = "src/font/fmt_txt/lv_font_fmt_txt.c"
# sha256 of LVGL v9.6.0's own file (the GitHub tag, commit 80ca777, and the ESP
# Component Registry's lvgl/lvgl 9.6.0 have the same file).
LVGL_960_SHA256 = "c2b4ea830a6de5e0e04e52c0c5d46b3e3a12c695861d94f1bfef3b8da74b4207"

BUILD = r"""
include("${FIX}")
muse_lvgl_font_fix_file("${LVGL}" "${OUT}" fixed)
"""

VERSION_H = """#ifndef LV_VERSION_H
#define LV_VERSION_H

#define LVGL_VERSION_MAJOR {}
#define LVGL_VERSION_MINOR {}
#define LVGL_VERSION_PATCH {}
#define LVGL_VERSION_INFO ""

#endif /* LV_VERSION_H */
"""


def lvgl_960() -> str:
    """LVGL 9.6.0's lv_font_fmt_txt.c, from its fixture."""
    text = (ROOT / "tests/vectors/lvgl/font_fmt_txt_9.6.0.c").read_text()
    return text[text.index("/**\n * @file lv_font_fmt_txt.c"):]


class LvglFontFix(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.cmake = shutil.which("cmake")
        if not cls.cmake:
            raise AssertionError("cmake is needed (the firmware build needs it too)")
        cls.tmp = Path(tempfile.mkdtemp(prefix="lvgl_font_fix_"))
        (cls.tmp / "build.cmake").write_text(BUILD)
        cls.pinned = re.search(r'set\(MUSE_LVGL_FONT_FIX_SHA256 "([0-9a-f]{64})"\)', FIX.read_text()).group(1)

    @classmethod
    def tearDownClass(cls) -> None:
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def build(self, name: str, version, code=None):
        """The build's entry point on an LVGL tree of `version` (None: no version header) holding
        LVGL 9.6.0's file, or `code` in its place ("": no such file). Returns the exit code, the
        log and the fixed copy written (None if none)."""
        lvgl = self.tmp / name / "lvgl"
        code = lvgl_960() if code is None else code
        (lvgl / REL).parent.mkdir(parents=True, exist_ok=True)
        if code:
            (lvgl / REL).write_text(code)
        if version:
            (lvgl / "include/lvgl").mkdir(parents=True)
            (lvgl / "include/lvgl/lv_version.h").write_text(VERSION_H.format(*version))
        out = self.tmp / name / "out"
        r = subprocess.run([self.cmake, f"-DFIX={FIX}", f"-DLVGL={lvgl}", f"-DOUT={out}", "-P",
                            str(self.tmp / "build.cmake")], capture_output=True, text=True)
        fixed = (out / REL).read_text() if (out / REL).exists() else None
        # CMake wraps long messages: compare them with their whitespace folded.
        return r.returncode, " ".join((r.stdout + r.stderr).split()), fixed

    def test_the_vector_is_lvgl_960s_file(self) -> None:
        self.assertEqual(hashlib.sha256(lvgl_960().encode()).hexdigest(), LVGL_960_SHA256)

    def test_lvgl_960_builds_the_pinned_copy(self) -> None:
        rc, log, fixed = self.build("v960", (9, 6, 0))
        self.assertEqual(rc, 0, log)
        self.assertEqual(hashlib.sha256(fixed.encode()).hexdigest(), self.pinned)
        # Each decode has its own state: no global left, every use takes the caller's.
        for gone in ("font_rle", "LV_GLOBAL_DEFAULT()->font_fmt_rle", "bit_pos + len >= 8"):
            self.assertFalse(gone in fixed, gone)
        self.assertTrue("    lv_font_fmt_rle_t rle;\n    rle_init(&rle, in, bpp);\n" in fixed)
        self.assertEqual(fixed.count("rle_next(rle)"), 1)
        self.assertEqual(fixed.count("decompress_line(&rle, "), 3)
        # And no second byte for bits that end on the first one.
        self.assertTrue("    if(bit_pos + len > 8) {\n" in fixed)
        # No line buffers, no glyph: nothing written, and no bitmap for LVGL to draw.
        self.assertTrue("    if(line_buf1 == NULL || (prefilter && line_buf2 == NULL)) {\n" in fixed)
        self.assertTrue("        if(!decoded) return NULL;\n" in fixed)
        self.assertEqual(fixed.count("static bool decompress("), 2)

    def test_another_lvgl_version_stops_the_build(self) -> None:
        for version in [(9, 6, 1), (9, 7, 0), (10, 0, 0), (9, 5, 0)]:
            with self.subTest(version=version):
                rc, log, fixed = self.build("v%d%d%d" % version, version)
                self.assertNotEqual(rc, 0)
                self.assertIn("LVGL is '%d.%d.%d', the font decoder fix was made for 9.6.0: re-check "
                              "lv_font_fmt_txt.c" % version, log)
                self.assertIsNone(fixed)
        rc, log, fixed = self.build("unversioned", None)
        self.assertNotEqual(rc, 0)
        self.assertIn("LVGL is '', the font decoder fix was made for 9.6.0", log)
        self.assertIsNone(fixed)

    def test_text_it_was_not_made_for_stops_the_build(self) -> None:
        """Already fixed (upstream's master, or this fix twice), an edit's text changed upstream, or any
        other byte changed: the build stops."""
        rc, _, fixed = self.build("v960-once", (9, 6, 0))
        self.assertEqual(rc, 0)
        rc, log, _ = self.build("twice", (9, 6, 0), fixed)
        self.assertNotEqual(rc, 0)
        self.assertIn("LVGL font fix: ` * DEFINES` found 0 times in lv_font_fmt_txt.c, not 1", log)

        changed = lvgl_960().replace("        out[i] = rle_next();\n", "        out[i] = rle_next() & 0xF;\n")
        rc, log, _ = self.build("edit-changed", (9, 6, 0), changed)
        self.assertNotEqual(rc, 0)
        self.assertIn("` * Decompress one line. Store one pixel per byte` found 0 times", log)

        rc, log, _ = self.build("byte-changed", (9, 6, 0), lvgl_960() + "\n")
        self.assertNotEqual(rc, 0)
        self.assertIn("isn't the one this fix was made for", log)
        self.assertIn(REL, log)

    def test_an_lvgl_without_the_file_stops_the_build(self) -> None:
        rc, log, _ = self.build("moved", (9, 6, 0), "")
        self.assertNotEqual(rc, 0)
        self.assertIn("LVGL font fix: LVGL 9.6.0 has no", log)
        self.assertIn(REL, log)

    def test_the_firmware_and_the_simulator_compile_the_copy(self) -> None:
        """components/muse includes the fix for the firmware's lvgl__lvgl; the simulator swaps it into
        its fetched LVGL and refuses a prebuilt one it can't fix."""
        muse = (ROOT / "components/muse/CMakeLists.txt").read_text()
        self.assertIn('include("${COMPONENT_DIR}/../../cmake/lvgl_font_fix.cmake")', muse)
        sim = (ROOT / "simulator/CMakeLists.txt").read_text()
        self.assertIn('muse_lvgl_font_fix_file("${lvgl_SOURCE_DIR}"', sim)
        self.assertIn('muse_lvgl_font_fix_target(lvgl "${MUSE_SIM_LVGL_FONT_FIXED}" "${lvgl_SOURCE_DIR}")', sim)
        self.assertIn("MUSE_SIM_LVGL_VERSION VERSION_EQUAL MUSE_LVGL_FONT_FIX_VERSION", sim)


if __name__ == "__main__":
    unittest.main()
