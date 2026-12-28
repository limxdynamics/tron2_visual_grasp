"""Shared live perception controls for the debug and mission consoles."""

from __future__ import annotations

import math
import threading
from typing import Any

import numpy as np


_PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Exposure / White balance</title>
<style>
*{box-sizing:border-box}body{margin:0;padding:12px;color:#d8dce3;background:#14161a;
font:14px/1.5 ui-monospace,Menlo,Consolas,monospace;letter-spacing:0}
h2{font-size:14px;margin:0 0 8px}fieldset{border:0;padding:0;margin:0 0 16px;min-width:0}
legend{padding:0;margin-bottom:6px;color:#8ab4f8}
.control{display:grid;grid-template-columns:64px minmax(60px,1fr) 58px;gap:8px;align-items:center;margin:5px 0}
input[type=range]{width:100%;min-width:0;accent-color:#70bdb1}output{text-align:right;font-size:12px}
.automatic{display:block;margin-bottom:8px}#error{color:#f56c6c;overflow-wrap:anywhere}
.muted{color:#8b93a1}input:focus-visible{outline:2px solid #8ab4f8}
</style></head><body>
<h2>Exposure / White balance</h2><div id="controls"></div><div id="error" role="status"></div>
<script>
const root = document.getElementById('controls');
const error = document.getElementById('error');
let signature = '', pending = 0, requests = Promise.resolve();
function slider(parent, id, label, min, max, step, value, payload) {
  const row = document.createElement('label'); row.className = 'control';
  const name = document.createElement('span'); name.textContent = label;
  const input = document.createElement('input'); input.type = 'range'; input.id = id;
  Object.assign(input, {min, max, step, value});
  const output = document.createElement('output'); output.id = id + '_value';
  output.htmlFor = id; output.textContent = value;
  input.oninput = () => { output.textContent = input.value; };
  input.onchange = () => save({...payload, value:Number(input.value)});
  row.append(name, input, output); parent.appendChild(row);
}
function section(label) {
  const field = document.createElement('fieldset');
  const legend = document.createElement('legend'); legend.textContent = label;
  field.appendChild(legend); root.appendChild(field); return field;
}
function update(id, value, min, max) {
  const input = document.getElementById(id);
  if (!input || input === document.activeElement) return;
  input.value = value;
  if (min !== undefined) { input.min = min; input.max = max; }
  document.getElementById(id + '_value').textContent = value;
}
function render(state) {
  const next = JSON.stringify(
    state.cameras.map(cam => [cam.name, !!cam.controls, cam.error, !!cam.white_balance]));
  if (signature !== next) {
    signature = next; root.replaceChildren();
    for (const cam of state.cameras) {
      const field = section(cam.name + ' / Exposure (us)');
      if (!cam.controls) {
        const note = document.createElement('div'); note.className = 'muted';
        note.textContent = cam.error || 'Exposure unavailable'; field.appendChild(note);
      } else {
        const label = document.createElement('label'); label.className = 'automatic';
        const toggle = document.createElement('input'); toggle.type = 'checkbox';
        toggle.id = 'auto_' + cam.name;
        toggle.onchange = () => save({kind:'auto', camera:cam.name, value:toggle.checked});
        label.append(toggle, ' Auto exposure'); field.appendChild(label);
        const values = cam.controls;
        slider(field, 'exp_' + cam.name, 'us', values.min, values.max, values.step,
          values.value, {kind:'exposure', camera:cam.name});
      }
      if (!cam.white_balance) continue;
      const wbField = section(cam.name + ' / White balance (K)');
      const wbLabel = document.createElement('label'); wbLabel.className = 'automatic';
      const wbToggle = document.createElement('input'); wbToggle.type = 'checkbox';
      wbToggle.id = 'autowb_' + cam.name;
      wbToggle.onchange = () => save({kind:'auto_wb', camera:cam.name, value:wbToggle.checked});
      wbLabel.append(wbToggle, ' Auto white balance'); wbField.appendChild(wbLabel);
      const wb = cam.white_balance;
      slider(wbField, 'wb_' + cam.name, 'K', wb.min, wb.max, wb.step, wb.value,
        {kind:'white_balance', camera:cam.name});
    }
    if (!state.cameras.length) root.textContent = 'Waiting for camera';
  }
  for (const cam of state.cameras) {
    if (cam.white_balance) {
      document.getElementById('autowb_' + cam.name).checked = cam.white_balance.auto;
      update('wb_' + cam.name, cam.white_balance.value);
    }
    if (!cam.controls) continue;
    document.getElementById('auto_' + cam.name).checked = cam.controls.auto;
    update('exp_' + cam.name, cam.controls.value);
  }
}
function save(payload) {
  pending++;
  requests = requests.then(async () => {
    try {
      const response = await fetch('/vision/settings', {method:'POST',
        headers:{'Content-Type':'application/json'}, body:JSON.stringify(payload)});
      const state = await response.json();
      if (!response.ok) throw new Error(state.error || response.statusText);
      error.textContent = '';
      if (pending === 1) render(state);
    } catch (failure) { error.textContent = failure.message; }
    finally { pending--; }
  });
  return requests;
}
async function poll() {
  try {
    if (!pending) {
      const response = await fetch('/vision/state', {cache:'no-store'});
      if (!response.ok) throw new Error(response.statusText);
      const state = await response.json();
      if (!pending) render(state);
    }
  } catch (failure) { error.textContent = failure.message; }
  setTimeout(poll, 1000);
}
poll();
</script></body></html>"""


class VisionTuning:
    def __init__(self) -> None:
        self._model: Any = None
        self._cameras: dict[str, Any] = {}
        self._lock = threading.RLock()

    def bind(self, model: Any, cameras: dict[str, Any]) -> None:
        with self._lock:
            self._model = model
            self._cameras = dict(cameras)

    def draw_roi(self, image: np.ndarray) -> np.ndarray:
        with self._lock:
            draw = getattr(self._model, "draw_roi", None)
        return image if draw is None else draw(image)

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            cameras = []
            for name, camera in self._cameras.items():
                entry = {"name": name, "controls": None, "white_balance": None}
                try:
                    entry["controls"] = camera.get_exposure_controls()
                except (RuntimeError, NotImplementedError) as exc:
                    entry["error"] = str(exc)
                wb_getter = getattr(camera, 'get_white_balance_controls', None)
                if wb_getter is not None:
                    try:
                        entry["white_balance"] = wb_getter()
                    except (RuntimeError, NotImplementedError) as exc:
                        entry["white_balance_error"] = str(exc)
                cameras.append(entry)
            return {"cameras": cameras}

    def apply(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            kind = payload.get("kind")
            if kind in ("auto", "exposure", "auto_wb", "white_balance"):
                camera = self._cameras.get(payload.get("camera"))
                if camera is None:
                    raise ValueError("Unknown camera")
                if kind in ("auto", "auto_wb"):
                    if type(payload.get("value")) is not bool:
                        raise ValueError("Automatic mode requires a boolean")
                    if kind == "auto":
                        camera.set_auto_exposure(payload["value"])
                    else:
                        setter = getattr(camera, 'set_auto_white_balance', None)
                        if setter is None:
                            raise NotImplementedError("Camera does not support white balance control")
                        setter(payload["value"])
                else:
                    value = float(payload["value"])
                    if kind == "exposure":
                        controls, label = camera.get_exposure_controls(), "Exposure"
                    else:
                        getter = getattr(camera, 'get_white_balance_controls', None)
                        controls, label = (getter() if getter else None), "White balance"
                    if (controls is None or not math.isfinite(value)
                            or not controls["min"] <= value <= controls["max"]):
                        raise ValueError(f"{label} is outside the camera range")
                    steps = (value - controls["min"]) / controls["step"]
                    if not math.isclose(steps, round(steps), abs_tol=1e-6):
                        raise ValueError(f"{label} does not match the camera step")
                    if kind == "exposure":
                        camera.set_exposure_us(value)
                    else:
                        camera.set_white_balance_k(value)
            else:
                raise ValueError("Unknown vision setting")
            return self.snapshot()

    def register(self, app: Any) -> None:
        from flask import jsonify, request

        @app.get('/vision')
        def vision_page():
            return _PAGE

        @app.get('/vision/state')
        def vision_state():
            return jsonify(self.snapshot())

        @app.post('/vision/settings')
        def vision_settings():
            payload = request.get_json(silent=True)
            if not isinstance(payload, dict):
                return jsonify(error="Expected a JSON object"), 400
            try:
                return jsonify(self.apply(payload))
            except (KeyError, TypeError, ValueError, OverflowError) as exc:
                return jsonify(error=str(exc)), 400
            except (RuntimeError, NotImplementedError) as exc:
                return jsonify(error=str(exc)), 409