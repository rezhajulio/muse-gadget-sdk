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
"""The Noto Sans SC caption font (CONFIG_MUSE_CJK_FONT_NOTO) is stored with
LVGL's RLE compression. Through the pinned LVGL, built with the firmware's
decoder fix (cmake/lvgl_font_fix.cmake), and the font itself
(tests/cjk_noto_compressed_harness.c):

- every glyph decoded on two threads at once comes out as it does decoded
  alone (two software draw units, and the subtitle band on the video task,
  decode glyphs at the same time);
- the subtitle band's own glyph path (muse_subs.c's "glyphs" section) draws
  every Noto glyph, and Montserrat's, with the pixels LVGL decodes for them,
  never the font's stored bits;
- with LVGL's allocator failing, no Noto glyph gets a bitmap and the band
  draws none of them (the words a phone sends reach the decoder), nothing is
  written through NULL, and once memory is back every glyph decodes again.

Only the font's own generator writes it, and it's the one compressed font."""
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))   # its helpers, also when run from esp32/ as tests.<module>
from host_sanitizers import sanitizer_flags  # noqa: E402
from pixel_test_sanitizers import ASAN_OPTIONS  # noqa: E402 (no leak detection on macOS, whose ASan aborts with it)

ROOT = Path(__file__).resolve().parents[1]
MUSE = ROOT / "components/muse"
FONTS = MUSE / "fonts"

LV_CONF = """#ifndef LV_CONF_H   /* LVGL checks this name to see lv_conf.h was read */
#define LV_CONF_H
#define LV_USE_OS LV_OS_NONE
#define LV_USE_STDLIB_MALLOC LV_STDLIB_CUSTOM   /* the harness's own allocator, which can fail */
#define LV_ASSERT_USE_CUSTOM_INCLUDE 1   /* a failed assert aborts, as in the firmware, rather than spinning */
#define LV_ASSERT_CUSTOM_INCLUDE <stdlib.h>
#define LV_ASSERT_HANDLER abort();
#define LV_USE_STDLIB_STRING LV_STDLIB_CLIB
#define LV_USE_STDLIB_SPRINTF LV_STDLIB_CLIB
#define LV_USE_LOG 0
#define LV_USE_FONT_COMPRESSED 1
#define LV_FONT_MONTSERRAT_28 1
#endif
"""


def pinned_lvgl():
    """The pinned LVGL's source: a Muse configure's managed component, or GADGET_LVGL."""
    for d in (ROOT / "managed_components/lvgl__lvgl", os.environ.get("GADGET_LVGL")):
        if d and (Path(d) / "lvgl.h").exists():
            return Path(d)
    return None


class NotoCompressedTest(unittest.TestCase):
    def test_it_is_the_one_compressed_font(self) -> None:
        compressed = sorted(p.name for p in FONTS.glob("*.c") if ".bitmap_format = 1," in p.read_text())
        self.assertEqual(compressed, ["muse_font_cjk_noto_16.c"])
        script = (ROOT / "tools/muse/gen_cjk_noto_font.sh").read_text()
        convert = script[script.index("npx -y lv_font_conv"):script.index('-o "$TMP/font.c"')]
        self.assertFalse("--no-compress" in convert, convert)

    @unittest.skipUnless(os.name == "posix" and shutil.which("cmake"), "needs CMake and POSIX threads")
    def test_lvgl_decodes_it_on_two_threads_and_the_subtitles_draw_its_pixels(self) -> None:
        """Two threads at once, the band's glyph path, and no memory for the decoder (no glyph, nothing
        written through NULL)."""
        lvgl = pinned_lvgl()
        if not lvgl:
            self.skipTest("configure a Muse LVGL build (idf.py reconfigure) to fetch the pinned LVGL source")
        subs = (MUSE / "muse_subs.c").read_text()
        glyphs = subs[subs.index("/* ---- glyphs"):subs.index("/* ---- the band")]
        san = " ".join(sanitizer_flags())
        with tempfile.TemporaryDirectory(prefix="cjk-noto-compressed-") as tmp:
            p = Path(tmp)
            (p / "subs_glyphs.inc").write_text(glyphs)
            (p / "lv_conf.h").write_text(LV_CONF)   # the project's top: LVGL's CMake takes it from there
            (p / "CMakeLists.txt").write_text(f'''cmake_minimum_required(VERSION 3.24)
project(cjk_noto_compressed C)
set(CMAKE_C_FLAGS "${{CMAKE_C_FLAGS}} {san}")
set(CONFIG_LV_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(CONFIG_LV_BUILD_DEMOS OFF CACHE BOOL "" FORCE)
set(CONFIG_LV_USE_THORVG_INTERNAL OFF CACHE BOOL "" FORCE)
add_subdirectory("{lvgl}" lvgl)
# The firmware's decoder, as components/muse and the simulator build it.
include("{ROOT / 'cmake/lvgl_font_fix.cmake'}")
muse_lvgl_font_fix_file("{lvgl}" "${{CMAKE_BINARY_DIR}}/lvgl_font_fix" fixed)
muse_lvgl_font_fix_target(lvgl "${{fixed}}" "{lvgl}")
add_executable(cjk_noto "{ROOT / 'tests/cjk_noto_compressed_harness.c'}" "{FONTS / 'muse_font_cjk_noto_16.c'}")
target_include_directories(cjk_noto PRIVATE "{p}")
target_compile_options(cjk_noto PRIVATE -Wall -Wextra -Werror -Wno-unused-function)
target_link_libraries(cjk_noto PRIVATE lvgl m pthread)
''')
            env = {**os.environ, "ASAN_OPTIONS": ASAN_OPTIONS, "UBSAN_OPTIONS": "halt_on_error=1:print_stacktrace=1"}
            for command in (["cmake", "-S", str(p), "-B", str(p / "build")],
                            ["cmake", "--build", str(p / "build"), "--parallel", "8"]):
                r = subprocess.run(command, capture_output=True, text=True, timeout=600, env=env)
                self.assertEqual(r.returncode, 0, (r.stdout + r.stderr)[-4000:])
            r = subprocess.run([str(p / "build/cjk_noto"), "decode", "subs", "alloc"], capture_output=True, text=True,
                               timeout=600, env=env)
        out = r.stdout + r.stderr
        self.assertEqual(r.returncode, 0, out[-4000:])
        self.assertIn("glyphs: 7239 with pixels", out)
        self.assertIn("decode: two threads at once, 28956 glyphs each: 0 and 0 differ from the glyph decoded alone",
                      out)
        self.assertIn("subs: 7239 Noto glyphs drawn, 0 differ from LVGL's decode; "
                      "94 Montserrat glyphs drawn, 0 differ", out)
        self.assertIn("alloc: with no memory, 7239 of 7239 Noto glyphs had no bitmap", out)
        self.assertIn("Montserrat's A drew, the band drew the A alone; with memory, 7239 decoded as before", out)
        self.assertIn("all passed", out)


if __name__ == "__main__":
    unittest.main()
