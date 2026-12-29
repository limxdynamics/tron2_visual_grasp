"""Check that the launcher's motion warning matches its non-motion commands."""

from __future__ import annotations

import os
import shutil
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]


class RunShWarningTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if os.name == "nt":
            raise unittest.SkipTest("POSIX run.sh launcher tests only")
        cls.bash = shutil.which("bash")
        if cls.bash is None:
            raise unittest.SkipTest("bash is required for launcher tests")
        cls._tmp = tempfile.TemporaryDirectory()
        cls.fake_python = Path(cls._tmp.name) / "fake-python"
        cls.fake_python.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
        cls.fake_python.chmod(stat.S_IRWXU)
        cls.env = os.environ.copy()
        cls.env["TRON2_PYTHON"] = str(cls.fake_python)
        cls.env.pop("REBOT_PYTHON", None)

    @classmethod
    def tearDownClass(cls):
        cls._tmp.cleanup()

    def _warned(self, *args: str) -> bool:
        result = subprocess.run(
            [self.bash, "run.sh", *args],
            cwd=PROJECT_ROOT,
            env=self.env,
            text=True,
            capture_output=True,
            timeout=15,
            check=False,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        return "may drive the robot" in (result.stdout + result.stderr)

    def test_non_motion_commands_do_not_warn(self):
        for args in (
            ("dry-run",),
            ("vision",),
            ("grasp", "--dry-run"),
            ("demo",),
            ("pose",),
            ("detect",),
            ("route-status",),
            ("nav-map", "list"),
            ("route", "--offline"),
            ("route-start", "--check"),
            ("route-start", "--no-motion"),
            ("route-start", "--check", "--no-motion"),
        ):
            with self.subTest(args=args):
                self.assertFalse(self._warned(*args))

    def test_motion_commands_warn(self):
        for args in (
            ("grasp",),
            ("calib",),
            ("home",),
            ("route",),
            ("route-start",),
            ("shell", "tests/test_posture.py", "--dry-run"),
        ):
            with self.subTest(args=args):
                self.assertTrue(self._warned(*args))


if __name__ == "__main__":
    unittest.main()
