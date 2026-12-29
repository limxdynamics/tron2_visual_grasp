"""Camera-only preview for exposure and white-balance tuning (no robot)."""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import Callable

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from drivers.camera import CameraDriver, make_camera
from utils.camera_utils import load_config
from utils.termination import install_sigterm_cleanup
from web.bind import WEB_HOSTS, validate_web_host
from web.debug import WebDebug


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Open a camera-only web preview for exposure and white-balance tuning")
    parser.add_argument("--config", default="config/default.yaml")
    parser.add_argument("--web-port", type=int, help="web preview port; default mission.web_port")
    parser.add_argument("--web-host", choices=WEB_HOSTS, default=None,
                        help="web bind address; default mission.web_host (127.0.0.1). "
                             "0.0.0.0 exposes the unauthenticated page to the LAN")
    return parser.parse_args()


def pump_preview(camera: CameraDriver, web: WebDebug, should_stop: Callable[[], bool]) -> None:
    """Copy fresh camera frames to the web preview until asked to stop."""
    while not should_stop():
        color_bgr, _ = camera.get_frame()
        if color_bgr is not None:
            web.set_frame(color_bgr, "camera")
        time.sleep(0.01)


def main() -> int:
    args = parse_args()
    config_path = Path(args.config)
    if not config_path.is_absolute():
        config_path = PROJECT_ROOT / config_path
    cfg = load_config(config_path)
    mission = cfg.get("mission") or {}
    web_port = int(args.web_port if args.web_port is not None else mission.get("web_port", 8888))
    if web_port <= 0:
        raise SystemExit("vision requires a positive --web-port")
    web_host = validate_web_host(args.web_host or mission.get("web_host", "127.0.0.1"))

    camera = make_camera(cfg)
    web = WebDebug(web_port, "TRON2 Vision Tuning",
                   buttons=[("stop", "Close preview")],
                   views=[("camera", "Camera")], host=web_host)
    try:
        camera.open()
        camera.warm_up(20)
        web.vision.bind(None, {"camera": camera})
        web_url = web.start()
        print(f"[Vision] Camera-only preview: {web_url} (no TRON2 connection)")
        print("[Vision] Use the exposure/white-balance panel; close the page button or press Ctrl+C to exit.")
        pump_preview(camera, web,
                     lambda: web.pop_command() in ("stop", "q"))
    finally:
        web.stop()
        camera.close()
    return 0


if __name__ == "__main__":
    install_sigterm_cleanup()
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nInterrupted.")
        raise SystemExit(130)
