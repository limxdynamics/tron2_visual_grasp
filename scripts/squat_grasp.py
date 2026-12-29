"""Watch, approach, then grasp and drop nearby targets while crouched before standing.

The approach is a visual servo on the watch camera (mission.approach); with it
disabled the base never moves and the target must already be within reach.

Usage:
    ./run.sh grasp
    ./run.sh dry-run
"""

from __future__ import annotations

import argparse
import contextlib
import copy
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable, Iterator

import cv2
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from drivers.camera import make_camera
from drivers.robot import make_robot
from grasping.approach import run_approach, wait_for_target
from grasping.pickup import DropState, run_crouched_grasps
from grasping.posture import crouched
from grasping.preview import preview_pump, stop_requested
from grasping.servo import ApproachControlConfig
from utils.camera_utils import load_config
from utils.targets import ImageTargetLock, normalize_target_classes
from utils.termination import install_sigterm_cleanup
from utils.yolo_utils import YoloDetection, detect_objects, load_yolo, release_model
from web.bind import WEB_HOSTS, validate_web_host
from web.debug import WebDebug


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Watch, squat, grasp/drop nearby targets, stand up")
    parser.add_argument("--config", default="config/default.yaml")
    parser.add_argument("--target-class", default=None, help="Object class to grasp")
    parser.add_argument("--dry-run", action="store_true", help="Run perception without moving the robot")
    parser.add_argument("--display", action="store_true", help="Enable local OpenCV preview windows")
    parser.add_argument("--web-port", type=int, default=None, help="Web debug port; 0 disables it")
    parser.add_argument("--web-host", choices=WEB_HOSTS, default=None,
                        help="Web bind address; default mission.web_host (127.0.0.1). "
                             "0.0.0.0 exposes the unauthenticated page to the LAN")
    parser.add_argument("--grasp-timeout", type=float, default=None, metavar="SECONDS")
    parser.add_argument("--sim", action="store_true", help="Hardware-free demo with simulated TRON2 and camera")
    parser.add_argument("--cycles", type=int, default=None, help="Stop after N pickup cycles (demo)")
    return parser.parse_args()


@contextlib.contextmanager
def scene_pump(robot: Any, web: Any) -> Iterator[None]:
    """Stream simulator-only views such as the MuJoCo robot view and top-down map."""
    views = robot.debug_views() if hasattr(robot, "debug_views") else []
    stop = threading.Event()

    def run(name: str, render: Callable[[], np.ndarray], hz: float) -> None:
        while not stop.is_set():
            started = time.monotonic()
            try:
                web.set_frame(render(), name)
            except Exception as exc:
                print(f"[Web] View {name!r} stopped: {exc}")
                return
            stop.wait(max(0.0, 1.0 / hz - (time.monotonic() - started)))

    threads = [threading.Thread(target=run, args=(name, render, hz), name=f"view-{name}", daemon=True)
               for name, _, render, hz in views]
    for thread in threads:
        thread.start()
    try:
        yield
    finally:
        stop.set()
        for thread in threads:
            thread.join(timeout=5.0)


def _camera_config(cfg: dict[str, Any], camera_cfg: dict[str, Any]) -> dict[str, Any]:
    configured = copy.deepcopy(cfg)
    base_camera = dict(configured.get("camera") or {})
    base_camera.update(camera_cfg)
    configured["camera"] = base_camera
    return configured


def main() -> int:
    args = parse_args()
    config_path = Path(args.config)
    if not config_path.is_absolute():
        config_path = PROJECT_ROOT / config_path
    cfg = load_config(config_path)
    if args.sim:
        from drivers.sim import sim_config
        cfg = sim_config(cfg)
        print("[Mission] SIMULATION: no physical robot or camera is used")
    mission_cfg = cfg.get("mission") or {}

    target_classes = normalize_target_classes(args.target_class or mission_cfg.get("target_class"))
    if not target_classes:
        raise ValueError("Set mission.target_class or pass --target-class")
    priority = str(mission_cfg.get("target_priority", "nearest")).lower()
    image_lock = ImageTargetLock(
        float(mission_cfg.get("target_lock_step_ratio", 0.15)),
        enabled=mission_cfg.get("grasp_target_lock_enabled", True),
    )
    target_label = ", ".join(target_classes)
    print(f"[Mission] Targets: {target_label} (priority={priority}, "
          f"image lock={'on' if image_lock.enabled else 'off'})")
    posture_cfg = mission_cfg.get("posture") or {}
    ready_cfg = (cfg.get("robot") or {}).get("ready_pose") or {}
    grasp_timeout = float(args.grasp_timeout or mission_cfg.get("grasp_timeout_s", 15.0))
    repeat = not args.dry_run and bool(mission_cfg.get("repeat", False))
    cycle_delay_s = float(mission_cfg.get("cycle_delay_s", 0.5))
    web_port = int(args.web_port if args.web_port is not None else mission_cfg.get("web_port", 8888))
    web_host = validate_web_host(args.web_host or mission_cfg.get("web_host", "127.0.0.1"))
    show_window = args.display and bool(os.environ.get("DISPLAY"))

    watch_camera_cfg = _camera_config(cfg, mission_cfg.get("watch_camera") or {})
    # One device serves both stages unless the watch camera really differs.
    share_camera = watch_camera_cfg.get("camera") == (cfg.get("camera") or {})
    watch_camera = make_camera(watch_camera_cfg)
    grasp_camera = watch_camera if share_camera else make_camera(cfg)
    robot = None if args.dry_run else make_robot(cfg)
    stop = threading.Event()
    model = None
    web = None
    scene = contextlib.ExitStack()

    try:
        if web_port:
            record_cfg = mission_cfg.get("web_record") or {}
            views = [
                ("watch", "Watch camera"),
                ("wrist", "Wrist camera (grasp)"),
                ("grasp_shot", "Last grasp detection"),
            ]
            if args.sim and hasattr(robot, "debug_views"):
                views[0:0] = [(name, label) for name, label, _, _ in robot.debug_views()]
            web = WebDebug(
                web_port,
                "TRON2 Squat and Grasp" + (" (simulation)" if args.sim else ""),
                buttons=[("stop", "Stop mission")],
                views=views,
                frames=bool(mission_cfg.get("web_frames", True)),
                record_dir=(
                    str(record_cfg.get("dir", "captures/runs"))
                    if record_cfg.get("enabled") else None
                ),
                record_views=record_cfg.get("views") or None,
                record_fps=float(record_cfg.get("fps", 15.0)),
                record_queue=int(record_cfg.get("queue", 32)),
                host=web_host,
            )
            web_url = web.start()
            web.set_status({
                "stage": "initializing",
                "mode": "dry-run" if args.dry_run else "execute",
                "target": target_label,
            })
            print(f"[Web] Debug console: {web_url}")
            if args.sim:
                print(f"[Web] Open {web_url} in a browser to watch the demo")
                scene.enter_context(scene_pump(robot, web))

        print(f"[Mission] Open watch camera: {watch_camera_cfg['camera']['type']}")
        watch_camera.open()
        watch_camera.warm_up(10)
        if args.sim:
            from utils.detection import detect_objects as detect_sim_objects, load_detector
            model, detector_options = load_detector(cfg)
        else:
            model, detector_options = load_yolo(cfg)
        if web is not None:
            cameras = {"Watch / wrist" if share_camera else "Watch": watch_camera}
            if not share_camera:
                cameras["Wrist"] = grasp_camera
            web.vision.bind(model, cameras)

        if args.sim:
            def detect(color_bgr: np.ndarray) -> tuple[Any, list[YoloDetection]]:
                return detect_sim_objects(model, color_bgr, detector_options)
        else:
            def detect(color_bgr: np.ndarray) -> tuple[Any, list[YoloDetection]]:
                return detect_objects(model, color_bgr, detector_options)

        if robot is not None:
            print("[Mission] Connect TRON2")
            robot.start(require_posture=True)
            watch_joints = mission_cfg.get("watch_joints")
            if watch_joints is not None:
                print(f"[Mission] Hold watch pose {list(watch_joints)}")
                with preview_pump(watch_camera, web, "watch"):
                    if not robot.move_joints(np.asarray(watch_joints, float)):
                        raise RuntimeError("Unable to reach the watch pose")
            robot.open_gripper()
        else:
            print("[Mission] dry-run: skip TRON2 connection")

        cycle = 0
        drop_state = DropState()
        while not stop_requested(stop, web):
            cycle += 1
            print(f"[Mission] Cycle {cycle}")
            image_lock.reset()
            if not wait_for_target(
                watch_camera, detect, target_classes, priority,
                int(mission_cfg.get("detect_on_frames", 3)),
                int(mission_cfg.get("detect_window_frames", 0)),
                show_window, web, stop, image_lock=image_lock,
            ):
                print("[Mission] Stopped while watching")
                return 0

            approach_cfg = mission_cfg.get("approach") or {}
            if approach_cfg.get("enabled", False) and not args.dry_run:
                if not run_approach(
                    watch_camera, detect,
                    robot,
                    target_classes, priority,
                    ApproachControlConfig.from_dict(approach_cfg.get("control") or {}),
                    float(approach_cfg.get("timeout_s", 30.0)),
                    float(approach_cfg.get("twist_hz", 30.0)),
                    show_window, web, stop, image_lock=image_lock,
                ):
                    if stop_requested(stop, web):
                        print("[Mission] Stopped while approaching")
                        return 0
                    message = ("Approach did not arrive; returning to watch without squatting"
                               if repeat else "Approach did not arrive; ending without squatting")
                    print(f"[Mission] {message}")
                    if web is not None:
                        web.add_event(message, "warn" if repeat else "err")
                    if not repeat:
                        return 3
                    stop.wait(cycle_delay_s)
                    continue
            elif args.dry_run and approach_cfg.get("enabled", False):
                print("[Mission] dry-run: skipping the approach arrival gate")

            if stop_requested(stop, web):
                return 0
            with crouched(robot, posture_cfg, ready_cfg, camera=watch_camera, web=web,
                          should_abort=lambda: stop_requested(stop, web)) as ready:
                if not ready:
                    return 0
                if not share_camera:
                    watch_camera.close()
                    time.sleep(float(mission_cfg.get("camera_switch_delay_s", 1.0)))
                    grasp_camera.open()
                    grasp_camera.warm_up(15)
                collected = run_crouched_grasps(
                    cfg, grasp_camera, detect, robot, target_classes,
                    grasp_timeout, args.dry_run, show_window, web, stop,
                    drop_state=drop_state,
                )
            success = collected > 0
            print(f"[Mission] Perception found {collected} target(s)" if args.dry_run
                  else f"[Mission] Dropped {collected} object(s) before standing")

            if robot is not None:
                print("[Mission] Standing again")
            if web is not None:
                web.add_event(f"Cycle {cycle} {'complete' if success else 'failed'}: "
                              f"{collected} {'detected' if args.dry_run else 'dropped'}",
                              "ok" if success else "err")
            if stop.is_set():
                return 0
            if not repeat:
                return 0 if success else 3
            if args.cycles is not None and cycle >= args.cycles:
                return 0 if success else 3
            if not share_camera:
                grasp_camera.close()
                time.sleep(float(mission_cfg.get("camera_switch_delay_s", 1.0)))
                watch_camera.open()
                watch_camera.warm_up(10)
            if stop.wait(cycle_delay_s) or stop_requested(stop, web):
                return 0
            watch_joints = mission_cfg.get("watch_joints")
            if robot is not None and watch_joints is not None:
                with preview_pump(watch_camera, web, "watch"):
                    if not robot.move_joints(np.asarray(watch_joints, float)):
                        raise RuntimeError("Unable to return to the watch pose")
        return 0
    finally:
        scene.close()
        for camera in [watch_camera] if share_camera else [watch_camera, grasp_camera]:
            try:
                camera.close()
            except Exception as exc:
                print(f"[Exit] Unable to close camera: {exc}")
        if model is not None:
            release_model(model)
        if robot is not None:
            try:
                robot.end()
            except Exception as exc:
                print(f"[Exit] Unable to close robot: {exc}")
        if web is not None:
            web.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    install_sigterm_cleanup()
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nInterrupted.")
