"""Single-reader wrist camera shared between patrol and pickup."""

from __future__ import annotations

import logging
import threading
import time
from typing import Any


class CachedCamera:
    """Single reader for the RealSense pipeline, which is not thread-safe.

    Detection and the grasp preview pump all read this cache; the raw
    frame goes to the console only while ``preview`` is on, so it does not
    fight the annotated frames the grasp stages publish.
    """

    def __init__(self, camera: Any, console: Any = None) -> None:
        self._camera = camera
        self._console = console
        self.preview = True
        self._color = None
        self._depth = None
        self._seq = 0
        self._error: Exception | None = None
        self._cond = threading.Condition()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="camera-reader", daemon=True)

    @property
    def K(self):
        return self._camera.K

    def start(self) -> None:
        self._thread.start()

    def open(self) -> None:
        return

    def warm_up(self, frames: int = 10) -> None:
        with self._cond:
            self._cond.wait_for(lambda: self._color is not None or self._error is not None, timeout=3.0)
            if self._error is not None or self._color is None:
                raise RuntimeError(f"No fresh camera frame: {self._error or 'warm-up timed out'}")

    def get_frame(self):
        # Block for a fresh frame so detection loops pace at the camera rate.
        with self._cond:
            seq = self._seq
            self._cond.wait_for(lambda: self._seq != seq or self._stop.is_set() or self._error is not None, timeout=1.0)
            if self._error is not None or self._seq == seq or self._stop.is_set():
                raise RuntimeError(f"Camera stream unavailable: {self._error or 'no new frame'}")
            color = None if self._color is None else self._color.copy()
            return color, self._depth

    def _run(self) -> None:
        last_push = 0.0
        while not self._stop.is_set():
            try:
                color, depth = self._camera.get_frame()
            except Exception as exc:
                logging.exception("Camera reader failed")
                with self._cond:
                    self._error = exc
                    self._cond.notify_all()
                return
            if color is None:
                time.sleep(0.01)
                continue
            with self._cond:
                self._color, self._depth = color, depth
                self._seq += 1
                self._cond.notify_all()
            now = time.monotonic()
            if self.preview and self._console is not None and now - last_push >= 0.066:
                last_push = now
                try:
                    self._console.set_frame(color, "camera")
                except Exception:
                    logging.exception("Camera preview update failed")

    def close(self) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        self._thread.join(timeout=1.0)
        self._camera.close()
