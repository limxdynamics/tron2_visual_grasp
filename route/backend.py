"""Wrist-camera perception and squat pickup driven by the native route mission."""

from __future__ import annotations

import copy
import logging
import math
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from drivers.camera import make_camera
from drivers.robot import make_robot
from grasping.approach import run_approach
from grasping.pickup import DropState, run_crouched_grasps
from grasping.posture import crouched
from grasping.servo import ApproachControlConfig
from navigation.protocol import require
from utils.camera_utils import compose_cam_to_base_transform, load_hand_eye
from utils.targets import ImageTargetLock, match_target_class, normalize_target_classes
from utils.yolo_utils import detect_objects, load_yolo, release_model
from .camera import CachedCamera
from .pickup import BallLock, camera_to_map, pickup_settings, ranked_balls
from .settings import RouteSettings, set_value

PROJECT_ROOT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class ScanFrame:
    confirmed: bool
    frame_wait_s: float
    detect_s: float


class TennisBackend:
    """Attach the route's target lock and live settings to the shared grasp cycle."""

    def __init__(self, cfg: dict[str, Any], console: Any, *, robot_wrapper: Any = None,
                 should_abort: Any = None, route_settings: RouteSettings | None = None,
                 prepared_detector: tuple[Any, dict[str, Any]] | None = None) -> None:
        self._strict = robot_wrapper is not None
        self._route_pickup = None
        self._drop_state = DropState()
        self._console = console
        self._cfg = cfg
        self._route_settings = route_settings
        mission_cfg = cfg.get("mission") or {}
        self._image_lock = ImageTargetLock(float(mission_cfg.get("target_lock_step_ratio", 0.15)))
        self._posture = mission_cfg.get("posture") or {}
        approach_cfg = mission_cfg.get("approach") or {}
        self._approach_cfg = approach_cfg
        self._control = ApproachControlConfig.from_dict(approach_cfg.get("control") or {})
        self._targets = normalize_target_classes(mission_cfg.get("target_class"))
        if not self._targets:
            raise ValueError("Set mission.target_class")
        self._priority = str(mission_cfg.get("target_priority", "nearest")).lower()
        self._watch_joints = mission_cfg.get("watch_joints")
        self._ready_cfg = (cfg.get("robot") or {}).get("ready_pose") or {}
        self._grasp_timeout = float(mission_cfg.get("grasp_timeout_s", 15.0))
        self._scan_needed = max(1, int(mission_cfg.get("detect_on_frames", 3)))
        self._scan_hits: deque[bool] = deque(
            maxlen=max(self._scan_needed, int(mission_cfg.get("detect_window_frames", 0))))
        self._scan_log_t = 0.0

        cam_type = str((cfg.get("camera") or {}).get("type", "")).lower()
        hand_eye, mode = load_hand_eye(PROJECT_ROOT, cam_type, cfg)
        if hand_eye is None or mode != "eye_in_hand":
            raise RuntimeError(f"Eye-in-hand calibration unavailable for {cam_type}")
        self._hand_eye = hand_eye

        self._camera = self._model = self._robot = None
        real_camera = make_camera(cfg)
        try:
            started = time.monotonic()
            real_camera.open()
            real_camera.warm_up(10)
            self._camera = CachedCamera(real_camera, console)
            self._camera.start()
            self._camera.warm_up(10)
            logging.info("Pickup camera ready in %.2f s", time.monotonic() - started)
            self._model, self._options = prepared_detector if prepared_detector is not None else load_yolo(cfg)
            console.vision.bind(self._model, {"Wrist": real_camera})
            if should_abort is not None and should_abort():
                raise RuntimeError("Pickup initialization cancelled before actuator connection")
            self._robot = make_robot(cfg)
            self._robot.start(require_posture=True)
            if robot_wrapper is not None:
                self._robot = robot_wrapper(self._robot)
            if should_abort is not None and should_abort():
                raise RuntimeError("Pickup initialization cancelled before arm preparation")
            self._move_watch()
            if should_abort is not None and should_abort():
                raise RuntimeError("Pickup initialization cancelled before gripper preparation")
            self._robot.open_gripper()
        except Exception:
            try:
                if self._camera is None:
                    real_camera.close()
                self.close()
            except Exception:
                logging.exception("Pickup initialization cleanup failed")
            raise

    def _detect(self, frame):
        options = self._options
        if self._route_settings is not None:
            values = self._route_settings.consume("detection")
            if "detection.conf_threshold" in values:
                options = {**options, "conf": values["detection.conf_threshold"]}
        return detect_objects(self._model, frame, options)

    def _action_config(self, group: str, cfg: dict[str, Any]) -> dict[str, Any]:
        if self._route_settings is None:
            return cfg
        result = copy.deepcopy(cfg)
        for path, value in self._route_settings.consume(group).items():
            set_value(result, path, value)
        return result

    def _refresh_scan_settings(self) -> None:
        if self._route_settings is None:
            return
        mission = self._action_config("scan", self._cfg).get("mission") or {}
        needed = int(mission.get("detect_on_frames", 3))
        window = max(needed, int(mission.get("detect_window_frames", 0)))
        if needed != self._scan_needed or window != self._scan_hits.maxlen:
            self._scan_needed = needed
            self._scan_hits = deque(maxlen=window)
            if self._route_pickup is not None:
                self._scan_anchor = None

    def _grasp_config(self) -> dict[str, Any]:
        cfg = self._basket_cfg if self._route_pickup is not None else self._cfg
        return self._action_config("grasp", cfg)

    def _move_watch(self) -> None:
        if self._watch_joints is not None:
            reached = self._robot.move_joints(np.asarray(self._watch_joints, float))
            if self._strict and not reached:
                raise RuntimeError("Observe posture was not reached")

    def on_state(self, state: str) -> None:
        # Keep the wrist camera looking at the floor ahead while the base drives.
        if state == "PATROL":
            try:
                self._move_watch()
            except Exception as exc:
                if self._strict:
                    raise
                print(f"[Route] Watch pose failed: {exc}")

    def scan_frame(self) -> ScanFrame | None:
        """Process one fresh frame, or return None if no detection ran."""
        self._refresh_scan_settings()
        court_scan = self._route_pickup is not None and self._corridor.area is not None
        started = time.monotonic()
        color, depth = self._camera.get_frame()
        if color is None:
            return None
        ready = time.monotonic()
        _, detections = self._detect(color)
        detected = time.monotonic()
        if self._route_pickup is not None and not court_scan:
            confirmed = self._scan_nearest_ball(detections, depth)
        else:
            confirmed = self._scan_visible_ball(detections, depth, color.shape[1], first_hit=court_scan)
        return ScanFrame(confirmed, ready - started, detected - ready)

    def _scan_visible_ball(self, detections, depth, frame_width: int, *, first_hit: bool) -> bool:
        if first_hit:
            visible = any(match_target_class(d.class_name, self._targets) is not None for d in detections)
            hits, needed = int(visible), 1
        else:
            visible = self._image_lock.select(
                detections, depth, self._targets, priority=self._priority, frame_width=frame_width,
            ) is not None
            self._scan_hits.append(visible)
            hits, needed = sum(self._scan_hits), self._scan_needed
            if not hits:
                self._image_lock.reset()
        now = time.monotonic()
        if now - self._scan_log_t >= 1.0:
            self._scan_log_t = now
            seen = ", ".join(sorted({d.class_name for d in detections})) or "nothing"
            print(f"[Scan] saw: {seen} hits={hits}/{needed}")
        return visible and hits >= needed

    def configure_route_pickup(self, client: Any, corridor: Any) -> None:
        settings = pickup_settings(self._cfg)
        self._route_pickup = settings
        self._route_client, self._corridor = client, corridor
        self._ball_lock = BallLock(settings["match_radius_m"], 0.0 if corridor.area is not None
                                  else settings["suppression_s"])
        self._scan_anchor = None
        self._scan_hits.clear()
        self._basket_cfg = copy.deepcopy(self._cfg)
        self._basket_cfg["mission"]["drop_joints"] = settings["basket_joints"]
        self._basket_cfg["mission"].setdefault("crouched_pick", {})["enabled"] = False

    def _map_observation(self, cam_to_arm=None):
        snapshot = self._route_client.snapshot()
        require(snapshot["pose_fresh"] and snapshot["context_ready"] and not snapshot["fault"],
                "Fresh valid localization required to select/approach a ball")
        require(self._robot.tcp_pose_api_available, "TCP frame unavailable; ball projection cannot use flange fallback")
        if cam_to_arm is None:
            cam_to_arm = compose_cam_to_base_transform(self._robot.get_tcp_pose(), self._hand_eye, self._cfg)
            # Reading arm feedback may block; do not renew an old map observation.
            after = self._route_client.snapshot()
            require(after["pose_fresh"] and after["context"]["session"] == snapshot["context"]["session"],
                    "Localization changed during camera/arm transform")
            snapshot = after
        return snapshot["pose"], camera_to_map(snapshot["pose"], cam_to_arm,
                                              self._route_pickup["arm_base_in_body"])

    def _rank_balls(self, detections, depth):
        pose, transform = self._map_observation()
        candidates, counts = ranked_balls(detections, depth, self._camera.K, transform,
                                          pose, self._corridor, self._targets)
        self._console.set_status({
            "pickup_policy": ("nearest visible ball" if self._corridor.area is not None
                              else "nearest visible ball in original route corridor"),
            "corridor_half_width_m": self._corridor.half_width,
            "eligible_balls": len(candidates), "ignored_outside": counts["outside"],
            "ignored_no_depth": counts["no_depth"],
            "ordered_distances_m": [round(c.distance_m, 3) for c in candidates],
        })
        return candidates

    def _scan_nearest_ball(self, detections, depth) -> bool:
        candidates = self._ball_lock.eligible(self._rank_balls(detections, depth))
        target = candidates[0] if candidates else None
        if target is None:
            self._scan_hits.clear()
            self._scan_anchor = None
            return False
        if self._scan_anchor is None or math.dist(target.map_point[:2], self._scan_anchor[:2]) > \
                self._route_pickup["match_radius_m"]:
            self._scan_hits.clear()
            self._scan_anchor = target.map_point
        self._scan_hits.append(True)
        return sum(self._scan_hits) >= self._scan_needed

    def _locked_approach_target(self, detections, depth):
        if self._robot.gate.snapshot()["boundary_blocked"]:
            return None
        candidate = self._ball_lock.match(self._rank_balls(detections, depth))
        return candidate.target if candidate else None

    def _locked_grasp(self, grasps, cam_to_arm):
        _, transform = self._map_observation(cam_to_arm)
        anchor = self._ball_lock.anchor
        if anchor is None:
            return None
        matches = []
        for grasp in grasps:
            if not grasp.is_valid:
                continue
            point = transform @ np.array([*grasp.position, 1.0], dtype=float)
            if np.isfinite(point).all() and self._corridor.contains(point[:2]) and \
                    math.dist(point[:2], anchor[:2]) <= self._route_pickup["match_radius_m"]:
                matches.append((math.dist(point[:2], anchor[:2]), grasp))
        matches.sort(key=lambda item: item[0])
        if not matches or (len(matches) > 1 and matches[1][0] - matches[0][0] < 0.05):
            return None
        return matches[0][1]

    def _check_pickup_pose(self, should_abort):
        if should_abort():
            return False
        snapshot = self._route_client.snapshot()
        require(snapshot["pose_fresh"] and snapshot["context_ready"] and not snapshot["fault"],
                "Localization lost before pickup/next ball")
        require(self._corridor.permits(snapshot["pose"], (0, 0, 0)),
                "Pickup base center is outside original route corridor")
        return True

    def collect_nearest_batch(self, should_abort, on_collected) -> int:
        """One approach/squat/configured-drop/stand per locked ball; then re-rank."""
        self._scan_hits.clear()
        collected = 0
        while not should_abort():
            self._refresh_scan_settings()
            self._robot.gate.select("hold")
            if not self._check_pickup_pose(should_abort):
                break
            self._move_watch()
            # Discard a frame after the wrist moves before selecting a world-space target.
            self._camera.get_frame()
            self._scan_hits.clear()
            self._scan_anchor = None
            deadline = time.monotonic() + self._route_pickup["rescan_s"]
            selected = None
            stable_anchor, stable_hits = None, 0
            while time.monotonic() < deadline and not should_abort():
                color, depth = self._camera.get_frame()
                _, detections = self._detect(color)
                candidates = self._rank_balls(detections, depth)
                selected = self._ball_lock.choose(candidates)
                if selected is None:
                    stable_anchor, stable_hits = None, 0
                    continue
                if stable_anchor is None or math.dist(selected.map_point[:2], stable_anchor[:2]) > \
                        self._route_pickup["match_radius_m"]:
                    stable_anchor, stable_hits = selected.map_point, 0
                stable_hits += 1
                if stable_hits >= self._scan_needed:
                    break
                selected = None
            if selected is None or should_abort():
                self._console.add_event("No localizable pickup target confirmed; returning to the original route", "info")
                break
            self._console.add_event(
                f"Nearest tennis ball: {selected.distance_m:.2f} m away, {selected.offset_m:.2f} m from the "
                "original route; locking it and picking balls individually with the existing drop behavior", "info")
            self._robot.gate.select("vision")
            try:
                count = self.approach_and_collect(should_abort, single_pick=True)
            finally:
                self._robot.gate.select("hold")
            self._ball_lock.finish()
            if count:
                collected += count
                on_collected(count)
            if should_abort():
                break
            if not count:
                blocked = self._robot.gate.snapshot()["boundary_blocked"]
                self._console.add_event(
                    blocked or "Locked-ball pickup failed; stopping the chase for this cycle and returning to the route",
                    "warn")
                break
        return collected

    def approach_and_collect(self, should_abort: Any = None, *, single_pick: bool = False) -> int:
        self._scan_hits.clear()
        stop = threading.Event()
        done = threading.Event()

        def cancelled() -> bool:
            if should_abort is not None and should_abort():
                stop.set()
            return stop.is_set()

        def watch_abort() -> None:
            while not done.wait(0.1):
                if cancelled():
                    return

        abort_thread = threading.Thread(target=watch_abort, name="abort-watch", daemon=True)
        abort_thread.start()
        robot = self._robot
        self._camera.preview = False
        locked = self._route_pickup is not None
        try:
            if cancelled():
                return 0
            if self._approach_cfg.get("enabled", False):
                control = self._control
                approach = self._approach_cfg
                if self._route_settings is not None:
                    approach = self._action_config("approach", self._cfg)["mission"]["approach"]
                    control = ApproachControlConfig.from_dict(approach.get("control") or {})
                arrived = run_approach(
                    self._camera, self._detect, robot, self._targets, self._priority,
                    control,
                    float(approach.get("timeout_s", 30.0)),
                    float(approach.get("twist_hz", 30.0)),
                    False, self._console, stop,
                    target_selector=self._locked_approach_target if locked else None,
                    image_lock=None if locked else self._image_lock,
                )
                if not arrived:
                    return 0
            if cancelled():
                return 0
            if locked:
                self._robot.gate.select("hold")
                if not self._check_pickup_pose(stop.is_set):
                    return 0
            with crouched(robot, self._posture, self._ready_cfg, should_abort=cancelled) as ready:
                if not ready:
                    return 0
                collected = run_crouched_grasps(
                    self._basket_cfg if locked else self._cfg,
                    self._camera, self._detect, robot, self._targets,
                    self._grasp_timeout, False, False, self._console, stop,
                    single_pick=single_pick,
                    drop_state=self._drop_state,
                    grasp_selector=self._locked_grasp if locked else None,
                    config_provider=self._grasp_config if self._route_settings is not None else None,
                )
            if robot.uses_kneel_posture and not cancelled():
                # Reacquire the arm while the gate still has no velocity owner.
                self._move_watch()
            if not collected and not stop.is_set():
                robot.open_gripper()
            return collected
        finally:
            done.set()
            abort_thread.join(timeout=1.0)
            self._camera.preview = True
            if not locked:
                self._image_lock.reset()

    def close(self) -> None:
        failures = []
        for resource, cleanup in (
            (self._camera, lambda: self._camera.close()),
            (self._model, lambda: release_model(self._model)),
            (self._robot, lambda: self._robot.end(park=not self._strict)),
        ):
            if resource is not None:
                try:
                    cleanup()
                except Exception as exc:
                    logging.exception("Pickup resource cleanup failed")
                    failures.append(str(exc))
        if failures and self._strict:
            raise RuntimeError("; ".join(failures))
