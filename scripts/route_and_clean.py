"""Web route patrol over ROS 2 navigation; actuators initialize only after explicit task start."""

from __future__ import annotations

import argparse
import logging
import sys
import threading
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from navigation.client import NavRouteClient
from route.maps import RouteFiles
from route.mission import NativeRouteMission
from utils.camera_utils import load_config
from web.bind import WEB_HOSTS, validate_web_host
from web.console import MissionConsole


class OfflineClient:
    def __init__(self, files):
        self.files = files

    def list_maps(self):
        return self.files.maps()

    def snapshot(self):
        return {"offline": True, "connected": False, "runtime_ok": False, "manager_online": False,
                "clock_ready": False, "clock_error": "Offline preview has no ROS 2 connection",
                "read_only": True, "motion_allowed": False, "context": {}, "context_ready": False,
                "status": {}, "status_fresh": False, "pose": None, "pose_fresh": False,
                "guard": {}, "guard_fresh": False, "guard_age_s": None, "owned_route": None, "fault": "",
                "obstacle_avoidance": None, "robot_type": None}

    def close(self):
        return


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/default.yaml")
    parser.add_argument("--web-port", type=int)
    parser.add_argument("--web-host", choices=WEB_HOSTS, default=None,
                        help="Web bind address; default navigation.web_host (127.0.0.1). "
                             "0.0.0.0 exposes the unauthenticated page to the LAN")
    parser.add_argument("--allow-motion", action="store_true", help="Permit explicit web confirmation of real motion")
    parser.add_argument("--offline", action="store_true", help="Map/draft preview only; no ROS 2 or actuator initialization")
    args = parser.parse_args()
    if args.offline and args.allow_motion:
        parser.error("--offline cannot be combined with --allow-motion")
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    cfg = load_config(PROJECT_ROOT / args.config)
    nav = cfg.get("navigation") or {}
    settings = dict(nav.get("ros2") or {})
    files = RouteFiles(PROJECT_ROOT / settings.get("map_catalog", "config/nav_maps"),
                       PROJECT_ROOT / settings.get("route_directory", "config/drawn_routes"))
    web_host = validate_web_host(args.web_host or nav.get("web_host", "127.0.0.1"))
    console = MissionConsole(port=args.web_port or nav.get("web_port", 8899),
                             title="巡线网球拾取", host=web_host)
    client = OfflineClient(files) if args.offline else NavRouteClient(
        cfg, files, allow_motion=args.allow_motion, log_dir=PROJECT_ROOT / "captures/nav")
    warm_yolo = args.allow_motion
    detector_ready = threading.Event()
    detector = None
    mission = None
    try:
        if not args.offline:
            client.start(read_only=False)

        def backend_factory(wrapper, should_abort):
            from route.backend import TennisBackend
            return TennisBackend(cfg, console, robot_wrapper=wrapper, should_abort=should_abort,
                                 route_settings=mission.settings, prepared_detector=detector)

        def scanner(layout, should_abort):
            from route.court_scan import scan_court
            return scan_court(cfg, client, detector, console, layout, should_abort)

        mission = NativeRouteMission(client, files, backend_factory, console, cfg,
                                     config_path=PROJECT_ROOT / args.config,
                                     detector_ready=detector_ready.is_set if warm_yolo else None,
                                     scanner=None if args.offline else scanner)
        console.native_route = mission
        console.start()
        if warm_yolo:
            console.add_event("YOLO is warming up; confirm the route when ready", "info")
            from utils.yolo_utils import load_yolo
            started = time.monotonic()
            detector = load_yolo(cfg)
            detector_ready.set()
            console.add_event(
                f"YOLO warm-up complete ({time.monotonic() - started:.1f} s); ready to confirm the route", "ok")
        print("No task started. Open the console, acquire control, localize, draw and confirm.")
        if not mission.snapshot()["browser_heartbeat_required"]:
            print("Browser disconnect does not end a healthy task. Reopen and claim control; "
                  "native/SDK watchdogs remain enabled. Use Stop or the hardware emergency stop to halt.")
        if not args.allow_motion:
            print("Real motion is disabled; restart with --allow-motion to permit web-confirmed motion.")
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        return 0
    except Exception:
        logging.exception("Native route application failed")
        return 2
    finally:
        try:
            if mission is not None:
                mission.close()
        finally:
            console.stop()
            client.close()


if __name__ == "__main__":
    raise SystemExit(main())
