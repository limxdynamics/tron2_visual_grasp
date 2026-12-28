"""HTTP boundary for the native route mode of the existing mission console."""

from __future__ import annotations

import logging
import os
from pathlib import Path
from urllib.parse import urlsplit

from flask import Response, jsonify, request

from navigation.protocol import RouteError, require

PAGE = Path(__file__).with_name("route_console.html").read_text(encoding="utf-8")


def register_native_routes(app, mission) -> None:
    app.config["MAX_CONTENT_LENGTH"] = 262144

    @app.before_request
    def native_boundary():
        if request.method == "POST":
            if not request.path.startswith(("/native/", "/vision/")):
                return jsonify(error="Only /native/ and /vision/ controls are accepted"), 409
            origin = request.headers.get("Origin")
            if origin and urlsplit(origin).netloc != request.host:
                return jsonify(error="Cross-origin control rejected"), 403

    def failure(exc):
        if isinstance(exc, RouteError):
            logging.warning("Native route operation rejected: %s", exc)
        else:
            logging.exception("Native route HTTP operation failed")
        mission.console.add_event(str(exc), "err", toast=True)
        return jsonify(error=str(exc)), 409

    @app.get("/native/state")
    def native_state():
        return jsonify({**mission.snapshot(), "process_id": os.getpid()})

    @app.get("/native/settings")
    def native_settings():
        return jsonify(mission.settings.snapshot())

    @app.post("/native/claim", endpoint="native_claim")
    def claim():
        try:
            return jsonify(token=mission.claim())
        except Exception as exc:
            return failure(exc)

    @app.post("/native/heartbeat", endpoint="native_heartbeat")
    def heartbeat():
        try:
            mission.heartbeat(request.headers.get("X-Route-Token", ""))
            return jsonify(ok=True)
        except Exception as exc:
            return failure(exc)

    @app.get("/native/maps", endpoint="native_maps")
    def maps():
        try:
            names = mission.client.list_maps()
            selected = mission.client.snapshot()["context"].get("map") or \
                (mission.cfg.get("navigation") or {}).get("map_name", "")
            return jsonify(maps=names, selected=selected)
        except Exception as exc:
            return failure(exc)

    @app.get("/native/map", endpoint="native_metadata")
    def metadata():
        try:
            data, _ = mission.files.preview(request.args.get("name", ""))
            return jsonify(data)
        except Exception as exc:
            return failure(exc)

    @app.get("/native/map.png", endpoint="native_image")
    def image():
        try:
            _, data = mission.files.preview(request.args.get("name", ""))
            return Response(data, mimetype="image/png", headers={"Cache-Control": "no-store"})
        except Exception as exc:
            return failure(exc)

    @app.post("/native/<action>", endpoint="native_action")
    def action(action):
        try:
            data = request.get_json()
            require(isinstance(data, dict), "JSON object required")
            return jsonify(mission.dispatch(action, data, request.headers.get("X-Route-Token", "")))
        except Exception as exc:
            return failure(exc)
