"""Graceful SIGTERM handling for command-line entry points."""

from __future__ import annotations

import signal
import threading
from types import FrameType


class TerminationRequested(KeyboardInterrupt):
    """Raised in the main thread when a normal kill requests shutdown."""


def install_sigterm_cleanup() -> None:
    """Turn the first SIGTERM into an interrupt so ``finally`` blocks run.

    Repeated SIGTERM is ignored while cleanup is in progress; a second
    exception could otherwise abort a robot park or a device close. There is
    deliberately no equivalent for SIGKILL, which cannot be caught.
    """
    if threading.current_thread() is not threading.main_thread():
        return

    terminating = False

    def handle_sigterm(_signum: int, _frame: FrameType | None) -> None:
        nonlocal terminating
        if terminating:
            return
        terminating = True
        raise TerminationRequested("SIGTERM")

    signal.signal(signal.SIGTERM, handle_sigterm)
