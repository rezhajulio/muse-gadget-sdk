# SPDX-License-Identifier: Apache-2.0
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))   # its helpers, also when run from esp32/ as tests.<module>
from host_sanitizers import sanitizer_flags  # noqa: E402
from test_muse_ptt_ui import FAKE_HEADERS, LINK_GC  # noqa: E402

CC = shlex.split(os.environ.get("CC", "cc"))
ROOT = Path(__file__).resolve().parents[1]


def s3_175c_hints():
    """The 1.75C's talk and sleep hints as its board file has them (the 1.75 shares the file with its keys swapped)."""
    board = (ROOT / "components/muse/boards/board_waveshare_s3_175c.c").read_text()
    own = board[board.index('.talk_button = "top"'):]
    hint = r"\.%s_hint = \{ LV_ALIGN_CENTER, (-?\d+), (-?\d+) \}"
    talk, sleep = re.search(hint % "talk", own), re.search(hint % "aux", own)
    return {"TALK_HINT_X": talk[1], "TALK_HINT_Y": talk[2], "SLEEP_HINT_X": sleep[1], "SLEEP_HINT_Y": sleep[2]}


class ScreenRotation(unittest.TestCase):
    @unittest.skipUnless(shutil.which(CC[0]), "requires a C compiler")
    def test_rotated_bands_and_touches_match(self):
        tests = Path(__file__).resolve().parent
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / "rotate"
            subprocess.run([*CC, "-std=c11", "-Wall", "-Wextra", "-Werror", *sanitizer_flags(),
                            "-I", tests.parent / "components/muse",
                            tests / "rotation_harness.c", "-o", exe], check=True)
            subprocess.run([exe], check=True)

    @unittest.skipUnless(shutil.which(CC[0]), "requires a C compiler")
    def test_upright_is_how_the_board_is_held_and_its_hints_follow_its_keys(self):
        """The real settings store's Auto, Set upright and fixed Upright (tests/upright_harness.c): on the 1.75C, held
        as its guide holds it, the hints sit beside its keys; other boards keep edge 0 until calibrated."""
        for board in ("s3-175c", "other"):
            with self.subTest(board=board), tempfile.TemporaryDirectory() as tmp:
                stage = Path(tmp)
                for source in (ROOT / "components/muse").glob("*.h"):
                    shutil.copyfile(source, stage / source.name)
                shutil.copyfile(ROOT / "components/muse/muse_settings.c", stage / "muse_settings.c")
                shutil.copyfile(ROOT / "tests/muse_ptt_ui_fakes.h", stage / "muse_ptt_ui_fakes.h")
                for name in FAKE_HEADERS:
                    p = stage / name
                    p.parent.mkdir(parents=True, exist_ok=True)
                    p.write_text('#include "muse_ptt_ui_fakes.h"\n')
                config = {"CONFIG_MUSE_DEFAULT_VOLUME": "20", "CONFIG_MUSE_MOTION_GESTURES": "1",
                          "CONFIG_MUSE_SCREEN_ROTATION": "1"}
                if board == "s3-175c":
                    config.update(CONFIG_MUSE_BOARD_WAVESHARE_S3_175C="1", **s3_175c_hints())
                (stage / "sdkconfig.h").write_text("".join(f"#define {k} {v}\n" for k, v in config.items()))
                exe = str(stage / "upright")
                subprocess.run([*CC, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
                                "-Wno-unused-function", "-ffunction-sections", "-fdata-sections", *LINK_GC,
                                *sanitizer_flags(), "-include", str(ROOT / "tests/host_compat.h"), "-I", tmp,
                                str(ROOT / "tests/upright_harness.c"), "-o", exe], check=True)
                run = subprocess.run([exe], capture_output=True, text=True,
                                     env={**os.environ, "ASAN_OPTIONS": "detect_leaks=0:halt_on_error=1"})
                self.assertEqual(run.returncode, 0, run.stderr)
                self.assertIn("PASS", run.stdout)


if __name__ == "__main__":
    unittest.main()
