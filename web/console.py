"""Web console for the native route mission."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any

import cv2
import numpy as np

from .bind import LOOPBACK_HOST
from .common import Console

if TYPE_CHECKING:
    from flask import Flask


class MissionConsole(Console):
    """Route page with a single live camera panel and native mission controls."""

    def __init__(self, port: int = 8899, title: str = "TRON2 网球拾取控制台",
                 max_width: int = 720, quality: int = 72,
                 host: str = LOOPBACK_HOST) -> None:
        super().__init__(port, title, max_width, quality, host=host,
                         default_view="camera", event_limit=400)
        self._state: str = "IDLE"
        self.native_route: Any = None

    def _on_frame_locked(self, view: str, jpeg: bytes) -> None:
        # Mirror watch/wrist/grasp_shot to the single camera panel.
        self._jpegs["camera"] = jpeg

    def set_state(self, state: str) -> None:
        with self._lock:
            self._state = str(state)

    def add_event(self, text: str, level: str = "info", toast: bool = False) -> None:
        self._append_event(text, level, toast=bool(toast))

    def pop_setting(self) -> tuple[str, float] | None:
        return None

    def pop_click(self) -> tuple[int, int] | None:
        return None

    def _waiting_image(self, view: str) -> np.ndarray:
        canvas = np.full((360, 640, 3), 12, np.uint8)
        cv2.putText(canvas, "waiting for camera", (200, 188),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (110, 118, 130), 2)
        return canvas

    def create_app(self) -> Flask:
        from .routes import PAGE, register_native_routes

        app = super().create_app()
        if self.native_route is not None:
            register_native_routes(app, self.native_route)

        @app.route("/")
        def index():
            return PAGE.replace("__TITLE__", self.title)

        app.add_url_rule("/state", "state", self._poll_status)
        return app

    def start(self) -> str:
        url = super().start()
        print(f"[Console] Control panel at {url}")
        return url
