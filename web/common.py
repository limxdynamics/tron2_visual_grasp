"""Thread-safe producer API and HTTP services shared by the two web panels."""

from __future__ import annotations

import logging
import threading
import time
from abc import ABC, abstractmethod
from collections import deque
from typing import TYPE_CHECKING, Any
from urllib.parse import urlsplit

import cv2
import numpy as np

from .bind import LAN_HOST, LOOPBACK_HOST, validate_web_host
from .vision_tuning import VisionTuning

if TYPE_CHECKING:
    from flask import Flask, Response
    from werkzeug.serving import BaseWSGIServer


_STATE_CHANGING_METHODS = frozenset({"POST", "PUT", "PATCH", "DELETE"})


def encode_preview_jpeg(bgr: np.ndarray, max_width: int, quality: int) -> bytes | None:
    """Encode at display size: full-res JPEG stalls the caller's control loop."""
    height, width = bgr.shape[:2]
    if width > max_width:
        bgr = cv2.resize(bgr, (max_width, max(1, int(round(height * max_width / float(width))))),
                         interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    return buf.tobytes() if ok else None


def _netloc(url: str) -> str | None:
    try:
        return urlsplit(url).netloc.lower()
    except ValueError:
        return None


def _hostname(host: str) -> str | None:
    try:
        return (urlsplit(f"//{host}").hostname or "").lower().rstrip(".") or None
    except ValueError:
        return None


def is_cross_origin_request(request: Any) -> bool:
    """Return whether browser provenance headers point at another origin.

    Requests without provenance headers (curl, tests) are accepted. ``Origin: null``
    has no netloc and is therefore rejected, as are malformed URLs.
    """
    host = request.host.lower()
    origin = request.headers.get("Origin")
    if origin is not None:
        if _netloc(origin) != host:
            return True
    else:
        referer = request.headers.get("Referer")
        if referer is not None and _netloc(referer) != host:
            return True
    return request.headers.get("Sec-Fetch-Site") == "cross-site"


def register_same_origin_guard(app: Flask, *, allowed_hosts: set[str] | None = None) -> None:
    """Reject disallowed Host names and cross-site state-changing requests."""
    from flask import jsonify, request

    @app.before_request
    def same_origin_guard():
        if allowed_hosts is not None and _hostname(request.host) not in allowed_hosts:
            return jsonify(error="Host not allowed"), 403
        if request.method in _STATE_CHANGING_METHODS and is_cross_origin_request(request):
            return jsonify(error="Cross-origin request rejected"), 403


class Console(ABC):
    """Publish frames, status and events from a mission to its in-process panel."""

    def __init__(self, port: int, title: str, max_width: int, quality: int, *,
                 default_view: str, event_limit: int, host: str = LOOPBACK_HOST) -> None:
        self.port = int(port)
        self.title = title
        self.host = validate_web_host(host)
        self.vision = VisionTuning()
        self._default_view = default_view
        self._max_width = int(max_width)
        self._quality = int(quality)
        self._lock = threading.Lock()
        self._jpegs: dict[str, bytes] = {}
        self._placeholders: dict[str, bytes] = {}
        self._status: dict[str, Any] = {}
        self._events: deque[dict[str, Any]] = deque(maxlen=event_limit)
        self._event_seq = 0
        self._app: Flask | None = None
        self._server: BaseWSGIServer | None = None

    def set_frame(self, bgr: np.ndarray, view: str | None = None) -> None:
        name = view or self._default_view
        frame = self._preview_frame(bgr, name)
        if frame is None:
            return
        data = encode_preview_jpeg(frame, self._max_width, self._quality)
        if data is None:
            return
        with self._lock:
            self._jpegs[name] = data
            self._on_frame_locked(name, data)

    def _preview_frame(self, bgr: np.ndarray, view: str) -> np.ndarray | None:
        return self.vision.draw_roi(bgr)

    @abstractmethod
    def _on_frame_locked(self, view: str, jpeg: bytes) -> None:
        """Mirror or signal a new frame atomically with its publication."""

    def record_frame(self, bgr: np.ndarray, view: str) -> None:
        """Record a raw frame only on panels with a recorder."""

    def pop_command(self) -> str | None:
        return None

    def set_status(self, status: dict[str, Any]) -> None:
        with self._lock:
            self._status = dict(status)

    def add_event(self, text: str, level: str = "info") -> None:
        self._append_event(text, level)

    def _append_event(self, text: str, level: str, **fields: Any) -> None:
        with self._lock:
            self._events.append({"text": f"[{time.strftime('%H:%M:%S')}] {text}",
                                 "level": level, **fields})
            self._event_seq += 1

    def _poll_status(self) -> Response:
        from flask import jsonify, request

        since = request.args.get("since", type=int) or 0
        with self._lock:
            events = list(self._events)
            seq = self._event_seq
            status = dict(self._status)
        base = seq - len(events)
        return jsonify(status=status, events=events[max(0, since - base):], next=seq)

    @abstractmethod
    def _waiting_image(self, view: str) -> np.ndarray:
        """Render the panel's placeholder until a view has a real frame."""

    def _placeholder(self, view: str) -> bytes:
        with self._lock:
            cached = self._placeholders.get(view)
        if cached is not None:
            return cached
        ok, buf = cv2.imencode(".jpg", self._waiting_image(view))
        jpeg = buf.tobytes() if ok else b""
        with self._lock:
            return self._placeholders.setdefault(view, jpeg)

    def create_app(self) -> Flask:
        """Build a fresh app without opening a socket or starting background work."""
        from flask import Flask, Response

        app = Flask(type(self).__module__)
        # A loopback-only console must not accept a DNS name rebound to 127.0.0.1.
        allowed_hosts = ({"localhost", LOOPBACK_HOST}
                         if self.host == LOOPBACK_HOST else None)
        register_same_origin_guard(app, allowed_hosts=allowed_hosts)
        self.vision.register(app)

        @app.get("/snapshot/<view>")
        def snapshot(view: str):
            with self._lock:
                jpeg = self._jpegs.get(view)
            if jpeg is None:
                jpeg = self._placeholder(view)
            return Response(jpeg, mimetype="image/jpeg", headers={"Cache-Control": "no-store"})

        return app

    def start(self) -> str:
        from werkzeug.serving import make_server

        logging.getLogger("werkzeug").setLevel(logging.ERROR)
        self._app = self.create_app()
        self._server = make_server(self.host, self.port, self._app, threaded=True)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        if self.host == LAN_HOST:
            print(
                "[Web] WARNING: console is listening on all interfaces without "
                "authentication or TLS. Use it only on a trusted isolated network."
            )
        local_host = LOOPBACK_HOST if self.host == LAN_HOST else self.host
        return f"http://{local_host}:{self.port}/"

    def stop(self) -> None:
        if self._server is not None:
            try:
                self._server.shutdown()
            except Exception:
                pass
            self._server = None
