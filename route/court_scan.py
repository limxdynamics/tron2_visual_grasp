"""Whole-court scan from the raised wrist camera, and one pickup route through every ball.

The robot stands on the court's long side, raises the arm to `scan_joints`,
projects each detection's viewing ray onto the ground plane in the map frame
(D405 depth is useless at court range), then plans one route through all balls.
The route is confirmed and executed by the existing native route + corridor pickup.
"""

from __future__ import annotations

import copy
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Sequence

import cv2
import numpy as np

from navigation.protocol import fields, number, require, route_options, text
from utils.targets import match_target_class, normalize_target_classes
from .court_planner import PlannerConfig, plan_route
from .pickup import camera_to_map, pickup_settings

PROJECT_ROOT = Path(__file__).resolve().parent.parent
BALL_RADIUS_M = 0.033


def _polygon(value: Any, label: str) -> list[list[float]]:
    require(isinstance(value, list) and 3 <= len(value) <= 64, f"{label} needs 3..64 points")
    out = []
    for pair in value:
        require(isinstance(pair, list) and len(pair) == 2, f"{label} point must be [x, y]")
        out.append([number(v, f"{label} coordinate", -100000, 100000) for v in pair])
    return out


def validate_layout(data: dict[str, Any]) -> dict[str, Any]:
    fields(data, {"map", "area", "obstacles"}, {"confirmation"})
    area = data["area"]
    obstacles = data["obstacles"]
    require(isinstance(obstacles, list) and len(obstacles) <= 32, "at most 32 no-go zones")
    return {"map": text(data["map"], "map"),
            "area": _polygon(area, "pick area") if area else [],
            "obstacles": [_polygon(p, "no-go zone") for p in obstacles]}


def scan_settings(cfg: dict[str, Any]) -> dict[str, Any]:
    s = dict((cfg.get("navigation") or {}).get("court_scan") or {})
    joints = s.get("scan_joints")
    require(isinstance(joints, list) and len(joints) == 6,
            "Configure all 6 raised-arm scan joints in navigation.court_scan.scan_joints first")
    planner = s.get("planner") or {}
    require(s.get("ground_z_in_body_m") is not None,
            "First measure and configure navigation.court_scan.ground_z_in_body_m "
            "(ground height relative to the localized body)")
    return {
        "scan_joints": [number(v, "scan joint", -2 * math.pi, 2 * math.pi) for v in joints],
        "settle_s": number(s.get("settle_s", 1.0), "settle_s", 0, 10),
        "frames": int(number(s.get("frames", 10), "frames", 1, 100)),
        "min_hits": int(number(s.get("min_hits", 5), "min_hits", 1, 100)),
        "merge_radius_m": number(s.get("merge_radius_m", 0.15), "merge_radius_m", 0.02, 1),
        "ground_z_in_body_m": number(s["ground_z_in_body_m"], "ground_z_in_body_m", -3, 3),
        "max_range_m": number(s.get("max_range_m", 20.0), "max_range_m", 1, 60),
        "conf": number(s.get("conf_threshold", 0.3), "conf_threshold", 0.01, 1),
        "imgsz": int(number(s.get("imgsz", 1280), "imgsz", 320, 4096)),
        "max_det": int(number(s.get("max_det", 100), "max_det", 1, 300)),
        "end_at_start": bool(s.get("end_at_start", False)),
        "planner": PlannerConfig(
            robot_radius_m=number(planner.get("robot_radius_m", 0.45), "robot_radius_m", 0, 2),
            approach_offset_m=0.0,
            turn_cost_m_per_rad=number(planner.get("turn_cost_m_per_rad", 0.5), "turn_cost_m_per_rad", 0, 10)),
    }


@dataclass
class CourtBall:
    x: float
    y: float
    conf: float
    hits: int


def merge_detections(frames: Sequence[Sequence[tuple[float, float, float]]],
                     merge_radius_m: float, min_hits: int) -> list[CourtBall]:
    """Cluster per-frame (x, y, conf) detections; keep balls seen in >= min_hits frames."""
    clusters: list[list[tuple[float, float, float]]] = []
    for frame in frames:
        for x, y, conf in frame:
            best, best_d = None, merge_radius_m
            for cluster in clusters:
                cx = sum(p[0] for p in cluster) / len(cluster)
                cy = sum(p[1] for p in cluster) / len(cluster)
                d = math.hypot(x - cx, y - cy)
                if d <= best_d:
                    best, best_d = cluster, d
            if best is None:
                clusters.append([(x, y, conf)])
            else:
                best.append((x, y, conf))
    balls = []
    for cluster in clusters:
        n = len(cluster)
        if n >= min_hits:
            balls.append(CourtBall(sum(p[0] for p in cluster) / n, sum(p[1] for p in cluster) / n,
                                   sum(p[2] for p in cluster) / n, n))
    return balls


def ground_points(detections: Sequence[Any], K: np.ndarray, D: np.ndarray, cam_to_map: np.ndarray,
                  plane_z: float, max_range_m: float, wanted: Sequence[str]) -> list[tuple[float, float, float]]:
    """Intersect each detection's centre ray with the horizontal plane z = plane_z (map frame)."""
    dets = [d for d in detections if match_target_class(d.class_name, wanted) is not None]
    if not dets:
        return []
    uv = np.array([[(d.bbox_xyxy[0] + d.bbox_xyxy[2]) / 2.0, (d.bbox_xyxy[1] + d.bbox_xyxy[3]) / 2.0]
                   for d in dets], dtype=np.float64)
    rays = cv2.undistortPoints(uv.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    R, origin = cam_to_map[:3, :3], cam_to_map[:3, 3]
    out = []
    for (xn, yn), det in zip(rays, dets):
        direction = R @ np.array([xn, yn, 1.0])
        if direction[2] >= -1e-6:
            continue  # at or above the horizon
        t = (plane_z - origin[2]) / direction[2]
        if t <= 0:
            continue
        p = origin + t * direction
        if math.hypot(p[0] - origin[0], p[1] - origin[1]) <= max_range_m:
            out.append((float(p[0]), float(p[1]), float(det.conf)))
    return out


def _convex_hull(polygon: Sequence[Sequence[float]]) -> list[tuple[float, float]]:
    hull = cv2.convexHull(np.asarray(polygon, dtype=np.float32)).reshape(-1, 2)
    return [(float(x), float(y)) for x, y in hull]


def plan_court_route(pose: dict[str, Any], balls: Sequence[CourtBall], layout: dict[str, Any],
                     settings: dict[str, Any]) -> dict[str, Any]:
    start = (float(pose["x"]), float(pose["y"]), float(pose["yaw"]))
    # Drawn no-go zones may be concave; their hull is a conservative convex obstacle.
    obstacles = [_convex_hull(p) for p in layout["obstacles"]]
    plan = plan_route(start, [(b.x, b.y) for b in balls],
                      end=start[:2] if settings["end_at_start"] else None,
                      obstacles=obstacles, pick_area=layout["area"], cfg=settings["planner"])
    require(bool(plan.order), f"No pickable tennis balls found ({len(balls)} detected, all skipped)")
    points: list[list[float]] = []
    for x, y in plan.path:
        # Do not round or shortcut fence/obstacle vertices.
        if not points or points[-1] != [x, y]:
            points.append([x, y])
    require(len(points) >= 2, "All balls are under the robot; no route needed")
    route_options(points, 0.1, False, 1, 0)
    return {"map": layout["map"], "created": time.strftime("%H:%M:%S"),
            "balls": [[round(b.x, 3), round(b.y, 3), b.hits] for b in balls],
            "order": plan.order, "skipped": [[i, reason] for i, reason in plan.skipped],
            "route": points, "pick_area": layout["area"], "length_m": round(plan.length_m, 2),
            "turn_deg": round(math.degrees(plan.turn_rad)),
            "obstacles": [[[round(x, 3), round(y, 3)] for x, y in poly] for poly in plan.obstacles]}


def _wide_view(model: Any, settings: dict[str, Any]) -> Any:
    # Shallow copy shares the loaded network; only the per-call options differ.
    wide = copy.copy(model)
    if isinstance(getattr(wide, "predict_kwargs", None), dict):
        wide.predict_kwargs = {**wide.predict_kwargs, "imgsz": settings["imgsz"], "max_det": settings["max_det"]}
    for attr, value in (("roi_side_margin_ratio", 0.0), ("reject_edge", False)):
        if hasattr(wide, attr):
            setattr(wide, attr, value)
    return wide


def capture_balls(cfg: dict[str, Any], client: Any, detector: Any, console: Any,
                  should_abort: Callable[[], bool]) -> tuple[list[CourtBall], dict[str, Any]]:
    """Raise the arm, project detections from several frames, then lower the arm to watch pose."""
    from drivers.camera import make_camera
    from drivers.robot import make_robot
    from utils.camera_utils import compose_cam_to_base_transform, load_hand_eye
    from utils.yolo_utils import detect_objects, load_yolo

    settings = scan_settings(cfg)
    arm_base = pickup_settings(cfg)["arm_base_in_body"]
    mission = cfg.get("mission") or {}
    wanted = normalize_target_classes(mission.get("target_class"))
    require(bool(wanted), "Set mission.target_class")
    cam_type = str((cfg.get("camera") or {}).get("type", "")).lower()
    hand_eye, mode = load_hand_eye(PROJECT_ROOT, cam_type, cfg)
    require(hand_eye is not None and mode == "eye_in_hand", f"{cam_type} is missing eye-in-hand calibration")
    model, options = detector if detector is not None else load_yolo(cfg)
    model = _wide_view(model, settings)
    options = {**options, "conf": settings["conf"]}

    camera = make_camera(cfg)
    robot = None
    frames: list[list[tuple[float, float, float]]] = []
    pose: dict[str, Any] = {}
    try:
        camera.open()
        camera.warm_up(10)
        robot = make_robot(cfg)
        robot.start()
        require(robot.tcp_pose_api_available, "TCP pose is unavailable; cannot project scan results")
        require(not should_abort(), "Scan cancelled")
        require(robot.move_joints(np.asarray(settings["scan_joints"], float)), "Robot arm did not reach the scan pose")
        time.sleep(settings["settle_s"])
        camera.get_frame()  # drop a frame exposed while the arm was moving
        while len(frames) < settings["frames"]:
            require(not should_abort(), "Scan cancelled")
            color, _ = camera.get_frame()
            if color is None:
                continue
            snap = client.snapshot()
            require(snap["pose_fresh"] and snap["context_ready"] and not snap["fault"],
                    "Localization was lost during the scan")
            pose = snap["pose"]
            cam_to_arm = compose_cam_to_base_transform(robot.get_tcp_pose(), hand_eye, cfg)
            transform = camera_to_map(pose, cam_to_arm, arm_base)
            _, detections = detect_objects(model, color, options)
            plane_z = float(pose["z"]) + settings["ground_z_in_body_m"] + BALL_RADIUS_M
            frames.append(ground_points(detections, camera.K, camera.D, transform, plane_z,
                                        settings["max_range_m"], wanted))
            preview = color.copy()
            for det in detections:
                x1, y1, x2, y2 = det.bbox_xyxy
                cv2.rectangle(preview, (x1, y1), (x2, y2), (0, 255, 0), 1)
            console.set_frame(preview, "camera")
    finally:
        try:
            if robot is not None:
                watch = mission.get("watch_joints")
                if watch is not None and robot.is_running:
                    robot.move_joints(np.asarray(watch, float))
                robot.end(park=False)
        finally:
            camera.close()
    return merge_detections(frames, settings["merge_radius_m"], settings["min_hits"]), pose


def scan_court(cfg: dict[str, Any], client: Any, detector: Any, console: Any,
               layout: dict[str, Any], should_abort: Callable[[], bool]) -> dict[str, Any]:
    settings = scan_settings(cfg)
    balls, pose = capture_balls(cfg, client, detector, console, should_abort)
    require(bool(balls), "No tennis balls found in the scan")
    return plan_court_route(pose, balls, layout, settings)
