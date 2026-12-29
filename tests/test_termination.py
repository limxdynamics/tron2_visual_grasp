"""Offline checks for graceful SIGTERM handling."""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import unittest
from pathlib import Path

from utils.termination import TerminationRequested, install_sigterm_cleanup

PROJECT_ROOT = Path(__file__).resolve().parents[1]


class TerminationTest(unittest.TestCase):
    def test_first_sigterm_interrupts_and_repeated_sigterm_is_ignored(self):
        previous = signal.getsignal(signal.SIGTERM)
        try:
            install_sigterm_cleanup()
            handler = signal.getsignal(signal.SIGTERM)
            self.assertTrue(callable(handler))
            with self.assertRaises(TerminationRequested):
                handler(signal.SIGTERM, None)
            self.assertIsNone(handler(signal.SIGTERM, None))
        finally:
            signal.signal(signal.SIGTERM, previous)

    @unittest.skipIf(os.name == "nt", "POSIX signal delivery only")
    def test_real_sigterm_runs_finally_before_exit(self):
        code = (
            "import time\n"
            "from utils.termination import install_sigterm_cleanup\n"
            "try:\n"
            "    install_sigterm_cleanup()\n"
            "    print('ready', flush=True)\n"
            "    while True:\n"
            "        time.sleep(0.05)\n"
            "except KeyboardInterrupt:\n"
            "    pass\n"
            "finally:\n"
            "    print('cleaned', flush=True)\n"
        )
        env = dict(os.environ, PYTHONPATH=str(PROJECT_ROOT))
        process = subprocess.Popen(
            [sys.executable, "-c", code],
            cwd=PROJECT_ROOT,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        try:
            self.assertEqual(process.stdout.readline().strip(), "ready")
            os.kill(process.pid, signal.SIGTERM)
            stdout, stderr = process.communicate(timeout=10)
        finally:
            if process.poll() is None:
                process.kill()
                process.wait(timeout=5)
        self.assertEqual(process.returncode, 0, stderr)
        self.assertEqual(stdout.strip(), "cleaned")


if __name__ == "__main__":
    unittest.main()
