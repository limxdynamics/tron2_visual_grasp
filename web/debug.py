"""Minimal MJPEG + status web console for headless runs.

Serves a single page with one annotated stream per camera, a live status table
and the same commands the terminal accepts, so the scripts stay usable without
an X display. Missions that switch cameras mid-run declare one view per camera
so each panel keeps its own picture instead of overwriting a shared one.
"""

from __future__ import annotations

import threading
import time
from collections import deque
from pathlib import Path
from typing import TYPE_CHECKING, Any, Optional, Sequence

import cv2
import numpy as np

from .common import Console
from .bind import LOOPBACK_HOST

if TYPE_CHECKING:
    from flask import Flask

_PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>{title}</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
 body{{background:#14161a;color:#d8dce3;font:14px/1.5 ui-monospace,Menlo,Consolas,monospace;margin:0;padding:16px}}
 h1{{font-size:16px;margin:0 0 12px;color:#8ab4f8}}
 .row{{display:flex;gap:16px;flex-wrap:wrap;align-items:flex-start}}
 img{{background:#000;border:1px solid #2a2f38;border-radius:6px;max-width:100%}}
 .panel{{flex:1;min-width:min(320px,100%)}}
 .cams{{display:flex;gap:12px;flex-wrap:wrap;max-width:100%}}
 figure{{margin:0;max-width:100%}}
 figcaption{{color:#8b93a1;padding-bottom:4px}}
 figcaption a{{color:#8b93a1;text-decoration:none}}
 figcaption a:hover{{color:#8ab4f8}}
 table{{border-collapse:collapse;width:100%}}
 td{{padding:3px 8px;border-bottom:1px solid #23272f;vertical-align:top}}
 td:first-child{{color:#8b93a1;white-space:nowrap;width:1%}}
 button{{background:#232833;color:#d8dce3;border:1px solid #39404d;border-radius:5px;
   padding:7px 14px;margin:4px 6px 4px 0;cursor:pointer;font:inherit}}
 button:hover{{background:#2d3441;border-color:#4a5464}}
 .ctl{{display:block;margin:8px 0;color:#8b93a1}}
 .ctl input[type=range]{{width:100%;margin-top:2px}}
 #log{{background:#0e1013;border:1px solid #23272f;border-radius:6px;padding:8px;
   height:220px;overflow:auto;white-space:pre-wrap;margin-top:10px}}
 .warn{{color:#e6a23c}} .err{{color:#f56c6c}} .ok{{color:#67c23a}}
</style></head><body>
<h1>{title}</h1>
<div class="row">
  <div class="cams">{views}</div>
  <div class="panel">
    <table id="st"></table>
    <div id="btns"></div>
    <div id="ctrls"></div>
    <iframe src="/vision" title="Exposure and white balance" style="width:100%;height:440px;border:0"></iframe>
    <div id="log"></div>
  </div>
</div>
<script>
const btns = {buttons};
document.getElementById('btns').innerHTML =
  btns.map(b => `<button onclick="send('${{b[0]}}')">${{b[1]}}</button>`).join('');
function send(c){{ fetch('/cmd/' + c, {{method:'POST'}}); }}
function setv(n, v){{ fetch('/set/' + n + '/' + v, {{method:'POST'}}); }}
document.getElementById('ctrls').innerHTML =
  {toggles}.map(t => `<label class="ctl"><input type="checkbox" ${{t[2] ? 'checked' : ''}}`
    + ` onchange="setv('${{t[0]}}', this.checked ? 1 : 0)"> ${{t[1]}}</label>`).join('')
  + {sliders}.map(s => `<div class="ctl">${{s[1]}} <output id="o_${{s[0]}}">${{s[5]}}</output>`
    + `<input type="range" min="${{s[2]}}" max="${{s[3]}}" step="${{s[4]}}" value="${{s[5]}}"`
    + ` oninput="document.getElementById('o_${{s[0]}}').textContent=this.value"`
    + ` onchange="setv('${{s[0]}}', this.value)"></div>`).join('');
function click_(e, view){{
  const i = e.target;
  if (!i.naturalWidth) return;
  const x = Math.round(e.offsetX / i.clientWidth * i.naturalWidth);
  const y = Math.round(e.offsetY / i.clientHeight * i.naturalHeight);
  fetch(`/click/${{view}}/${{x}}/${{y}}`, {{method:'POST'}});
}}
// One request per frame: a stalled MJPEG connection would freeze until a manual reload.
function startView(name){{
  const img = document.getElementById('v_' + name);
  const next = () => {{ img.src = '/snapshot/' + name + '?t=' + Date.now(); }};
  img.onload = () => setTimeout(next, 40);
  img.onerror = () => setTimeout(next, 500);
  next();
}}
for (const v of {view_names}) startView(v);
let seen = 0;
async function poll(){{
  try{{
    const r = await fetch('/status?since=' + seen);
    const j = await r.json();
    document.getElementById('st').innerHTML =
      Object.entries(j.status).map(([k,v]) => `<tr><td>${{k}}</td><td>${{v}}</td></tr>`).join('');
    const log = document.getElementById('log');
    for (const e of j.events){{
      const d = document.createElement('div');
      d.className = e.level; d.textContent = e.text; log.appendChild(d);
    }}
    if (j.events.length){{ log.scrollTop = log.scrollHeight; }}
    seen = j.next;
  }}catch(e){{}}
  setTimeout(poll, 400);
}}
poll();
</script></body></html>"""

_VIEW_PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>{label}</title>
<style>
 body{{background:#14161a;color:#d8dce3;font:14px/1.5 ui-monospace,Menlo,Consolas,monospace;
   margin:0;padding:8px;display:flex;flex-direction:column;height:100vh;box-sizing:border-box}}
 h1{{font-size:14px;margin:0 0 6px;color:#8ab4f8}}
 img{{background:#000;border:1px solid #2a2f38;border-radius:6px;
   flex:1;min-height:0;width:100%;object-fit:contain}}
</style></head><body>
<h1>{label}</h1>
<img id="v">
<script>
const img = document.getElementById('v');
const next = () => {{ img.src = '/snapshot/{name}?t=' + Date.now(); }};
img.onload = () => setTimeout(next, 40);
img.onerror = () => setTimeout(next, 500);
next();
</script></body></html>"""


class _StreamRecorder:
    """Write the annotated streams to disk from a background thread.

    The producer is the control loop, so it must never block: frames go into a
    bounded queue and are dropped when the writer falls behind. A run that
    stutters the servo to keep its video is the wrong trade.

    Each view gets its own file plus a timestamps CSV, because the panels update
    at different rates -- the live views at camera rate, grasp_shot once per
    grasp -- and a fixed-fps video alone cannot be lined up against the log.
    """

    def __init__(self, directory: str, views: Sequence[str], fps: float = 15.0,
                 queue_size: int = 32) -> None:
        self.dir = Path(directory) / time.strftime("%Y%m%d_%H%M%S")
        self._views = {str(v) for v in views}
        self._fps = max(1.0, float(fps))
        self._queue: deque = deque(maxlen=max(1, int(queue_size)))
        self._writers: dict[str, Any] = {}
        self._stamps: dict[str, Any] = {}
        self._sizes: dict[str, tuple[int, int]] = {}
        self.dropped = 0
        self.written = 0
        self._started = time.monotonic()
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="web-recorder", daemon=True)

    def start(self) -> None:
        self.dir.mkdir(parents=True, exist_ok=True)
        self._thread.start()

    def offer(self, view: str, bgr) -> None:
        if view not in self._views:
            return
        with self._lock:
            if len(self._queue) == self._queue.maxlen:
                self.dropped += 1
            self._queue.append((view, time.monotonic() - self._started, bgr.copy()))
        self._wake.set()

    def _run(self) -> None:
        while not self._stop.is_set() or self._queue:
            self._wake.wait(timeout=0.2)
            self._wake.clear()
            while True:
                with self._lock:
                    if not self._queue:
                        break
                    view, stamp, frame = self._queue.popleft()
                try:
                    self._write(view, stamp, frame)
                except Exception as exc:
                    print(f"[Record] {view} write failed: {exc}")

    def _write(self, view: str, stamp: float, frame) -> None:
        writer = self._writers.get(view)
        height, width = frame.shape[:2]
        if writer is None:
            self._sizes[view] = (width, height)
            writer = cv2.VideoWriter(
                str(self.dir / f"{view}.mp4"),
                cv2.VideoWriter_fourcc(*"mp4v"), self._fps, (width, height))
            if not writer.isOpened():
                raise RuntimeError("VideoWriter refused to open")
            self._writers[view] = writer
            self._stamps[view] = open(self.dir / f"{view}_timestamps.csv", "w", encoding="utf-8")
            self._stamps[view].write("frame,seconds\n")
        if (width, height) != self._sizes[view]:
            frame = cv2.resize(frame, self._sizes[view], interpolation=cv2.INTER_AREA)
        writer.write(frame)
        index = self.written
        self.written += 1
        self._stamps[view].write(f"{index},{stamp:.3f}\n")

    def close(self) -> None:
        self._stop.set()
        self._wake.set()
        if self._thread.ident is not None:
            self._thread.join(timeout=5.0)
        for writer in self._writers.values():
            try:
                writer.release()
            except Exception:
                pass
        for handle in self._stamps.values():
            try:
                handle.close()
            except Exception:
                pass


class WebDebug(Console):
    """Serve the annotated frame, a status table and command buttons."""

    def __init__(self, port: int = 8888, title: str = "TRON2 Visual Grasping",
                 buttons: Optional[list[tuple[str, str]]] = None,
                 views: Optional[list[tuple[str, str]]] = None,
                 toggles: Optional[list[tuple[str, str, bool]]] = None,
                 sliders: Optional[list[tuple[str, str, float, float, float, float]]] = None,
                 max_width: int = 640, quality: int = 70,
                 frames: bool = True,
                 record_dir: Optional[str] = None,
                 record_views: Optional[Sequence[str]] = None,
                 record_fps: float = 15.0,
                 record_queue: int = 32,
                 host: str = LOOPBACK_HOST) -> None:
        self.views = [(str(name), str(label)) for name, label in (views or [("main", "Camera")])]
        super().__init__(port, title, max_width, quality, host=host,
                         default_view=self.views[0][0], event_limit=300)
        # Encoding a frame per loop costs real milliseconds; the status rows are
        # cheap, so the two are switched separately.
        self.frames = bool(frames)
        self.buttons = buttons or []
        self.toggles = toggles or []
        self.sliders = sliders or []
        self._seq: dict[str, int] = {}
        self._commands: deque = deque(maxlen=32)
        self._settings: deque = deque(maxlen=32)
        self._click: Optional[tuple[int, int]] = None
        self._frame_ready = threading.Condition(self._lock)
        self._recorder: Optional[_StreamRecorder] = (
            _StreamRecorder(record_dir, record_views or [n for n, _ in self.views],
                            record_fps, record_queue)
            if record_dir else None
        )

    @property
    def recording_dir(self) -> Optional[str]:
        return None if self._recorder is None else str(self._recorder.dir)

    def recording_stats(self) -> str:
        if self._recorder is None:
            return "off"
        return f"{self._recorder.written} frames, {self._recorder.dropped} dropped"

    # Producer side

    def _preview_frame(self, bgr: np.ndarray, view: str) -> np.ndarray | None:
        if not self.frames and self._recorder is None:
            return None
        frame = super()._preview_frame(bgr, view)
        if frame is not None:
            self.record_frame(frame, view)
        return frame if self.frames else None

    def _on_frame_locked(self, view: str, jpeg: bytes) -> None:
        self._seq[view] = self._seq.get(view, 0) + 1
        self._frame_ready.notify_all()

    def record_frame(self, bgr: np.ndarray, view: str) -> None:
        """Send a frame to the recorder without giving it a page panel.

        The streams the page shows are all annotated. A raw copy is what can be
        re-run through a detector afterwards or turned into training data, and
        it answers the question the annotated one cannot: whether the model saw
        nothing, or the drawing code dropped it.
        """
        if self._recorder is not None:
            self._recorder.offer(view, bgr)

    def _waiting_image(self, view: str) -> np.ndarray:
        label = dict(self.views).get(view, view)
        canvas = np.zeros((360, 640, 3), np.uint8)
        cv2.putText(canvas, f"waiting for {label}", (24, 188),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (140, 148, 161), 2)
        return canvas

    def pop_command(self) -> Optional[str]:
        with self._lock:
            return self._commands.popleft() if self._commands else None

    def pop_setting(self) -> Optional[tuple[str, float]]:
        with self._lock:
            return self._settings.popleft() if self._settings else None

    def pop_click(self) -> Optional[tuple[int, int]]:
        with self._lock:
            click, self._click = self._click, None
            return click

    # Server

    def create_app(self) -> Flask:
        from flask import Response

        app = super().create_app()

        @app.route("/")
        def index():
            import json as _json
            views = "".join(
                f'<figure><figcaption>'
                f'<a href="/view/{name}" target="_blank">{label} &#8599;</a></figcaption>'
                f'<img id="v_{name}" width="640" '
                f"onclick=\"click_(event, '{name}')\"></figure>"
                for name, label in self.views
            )
            return _PAGE.format(title=self.title, views=views,
                                view_names=_json.dumps([n for n, _ in self.views]),
                                toggles=_json.dumps(self.toggles),
                                sliders=_json.dumps(self.sliders),
                                buttons=_json.dumps(self.buttons))

        @app.route("/view/<view>")
        def single_view(view: str):
            return _VIEW_PAGE.format(label=dict(self.views).get(view, view), name=view)

        @app.route("/stream")
        @app.route("/stream/<view>")
        def stream(view: Optional[str] = None):
            name = view or self._default_view
            def frames():
                last_seq = -1
                while True:
                    with self._frame_ready:
                        if self._seq.get(name, 0) == last_seq:
                            # Wake on the next frame; the timeout only keeps the
                            # connection alive while a camera is still closed.
                            self._frame_ready.wait(1.0)
                        last_seq = self._seq.get(name, 0)
                        jpeg = self._jpegs.get(name)
                    if jpeg is None:
                        jpeg = self._placeholder(name)
                    yield (b"--f\r\nContent-Type: image/jpeg\r\n"
                           b"Content-Length: " + str(len(jpeg)).encode() +
                           b"\r\n\r\n" + jpeg + b"\r\n")
            return Response(frames(), mimetype="multipart/x-mixed-replace; boundary=f",
                            headers={"Cache-Control": "no-store"})

        app.add_url_rule("/status", "status", self._poll_status)

        @app.route("/cmd/<name>", methods=["POST"])
        def cmd(name: str):
            with self._lock:
                self._commands.append(name)
            return ("", 204)

        @app.route("/set/<name>/<value>", methods=["POST"])
        def set_value(name: str, value: str):
            try:
                parsed = float(value)
            except ValueError:
                return ("", 400)
            with self._lock:
                self._settings.append((name, parsed))
            return ("", 204)

        @app.route("/click/<int:x>/<int:y>", methods=["POST"])
        @app.route("/click/<view>/<int:x>/<int:y>", methods=["POST"])
        def click(x: int, y: int, view: Optional[str] = None):
            with self._lock:
                self._click = (x, y)
            return ("", 204)

        return app

    def start(self) -> str:
        if self._recorder is not None:
            self._recorder.start()
            print(f"[Web] Recording streams to {self._recorder.dir}")
        return super().start()

    def stop(self) -> None:
        if self._recorder is not None:
            self._recorder.close()
            self._recorder = None
        super().stop()
