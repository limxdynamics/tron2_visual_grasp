"""Metric ball selection for scan routes and hand-drawn route corridors."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Sequence

import numpy as np
from shapely.geometry import LineString

from navigation.protocol import number, require, route_options
from utils.grasp_geometry import get_depth_mm
from utils.targets import Target, match_target_class
from utils.transforms import pose6d_to_mat4, quat_to_mat4
from .pick_region import center_region, pick_polygon


class RouteCorridor:
    """Scan polygons constrain only the planned route; hand-drawn corridors also bound pickup."""

    @classmethod
    def from_draft(cls, draft: dict[str, Any], cfg: dict[str, Any]) -> RouteCorridor:
        area = draft.get("pick_area")
        settings = pickup_settings(cfg)
        planner = ((cfg.get("navigation") or {}).get("court_scan") or {}).get("planner") or {}
        radius = number(planner.get("robot_radius_m", 0.45), "robot_radius_m", 0, 2) if area else 0
        return cls(draft["points"], pick_area=area, robot_radius_m=radius,
                   half_width=settings["half_width_m"], margin=settings["stop_margin_m"],
                   prediction_s=settings["prediction_s"])

    def __init__(self, points: Sequence[Sequence[float]], *, half_width: float = 1.0,
                 margin: float = 0.10, prediction_s: float = 0.75,
                 pick_area=None, robot_radius_m: float = 0.0) -> None:
        validated = route_options(points, 0.1, True, 0, 0)["points"]
        self.points = tuple(tuple(p) for p in validated)
        self.area = pick_polygon(pick_area) if pick_area is not None else None
        if self.area is not None:
            region = center_region(self.area, robot_radius_m)
            require(region.covers(LineString(self.points)),
                    "Route extends outside the pick area's chassis safety boundary; replan the route")
        width = number(half_width, "pickup corridor half width", 0.1, 1.0)
        self.half_width = width if self.area is None else None
        self.margin = number(margin, "pickup corridor margin", 0.01, width / 2)
        self.prediction_s = number(prediction_s, "pickup prediction seconds", 0.25, 2.0)
        array = np.asarray(self.points)
        self._start, self._delta = array[:-1], np.diff(array, axis=0)
        self._length2 = np.sum(self._delta * self._delta, axis=1)

    def check_start(self, navigation: dict[str, Any]) -> None:
        pose = navigation["pose"]
        require(navigation["pose_fresh"] and pose is not None, "Starting a pickup route requires fresh localization")
        if self.half_width is not None:
            require(self.distance(pose["x"], pose["y"]) <= self.half_width - self.margin,
                    "Chassis center must be inside the drawn original route corridor before starting; "
                    "place point A near the robot")

    def distance(self, x: float, y: float) -> float:
        point = np.asarray([number(float(x), "map x", -100000, 100000),
                            number(float(y), "map y", -100000, 100000)])
        t = np.clip(np.sum((point - self._start) * self._delta, axis=1) / self._length2, 0, 1)
        return float(np.min(np.linalg.norm(point - (self._start + t[:, None] * self._delta), axis=1)))

    def contains(self, point: Sequence[float]) -> bool:
        """Whether the live pickup policy accepts this target position."""
        return self.half_width is None or self.distance(point[0], point[1]) <= self.half_width

    def permits(self, pose: dict[str, Any], command: tuple[float, float, float]) -> bool:
        """Bound the constant-twist swept center only for hand-drawn corridors.

        The endpoint/path-length allowance bounds between-sample distances,
        since distance to a polyline is 1-Lipschitz. This is not a brake model.
        """
        x, y, yaw = (number(pose[k], f"pose.{k}", -100000, 100000) for k in ("x", "y", "yaw"))
        if self.half_width is None:
            return True
        vx, vy, omega = command
        speed = math.hypot(vx, vy)
        steps = max(1, math.ceil(self.prediction_s / 0.05))
        dt = self.prediction_s / steps

        def predicted_centers():
            for i in range(1, steps + 1):
                t = i * dt
                if abs(omega) < 1e-8:
                    dx, dy = vx * t, vy * t
                else:
                    a = omega * t
                    dx = (vx * math.sin(a) + vy * (math.cos(a) - 1)) / omega
                    dy = (vx * (1 - math.cos(a)) + vy * math.sin(a)) / omega
                yield x + math.cos(yaw) * dx - math.sin(yaw) * dy, y + math.sin(yaw) * dx + math.cos(yaw) * dy

        initial = self.distance(x, y)
        if initial > self.half_width or speed == 0:
            return initial <= self.half_width
        budget = self.half_width - self.margin
        limit = max(initial, budget)
        previous = initial
        for xy in predicted_centers():
            distance = self.distance(*xy)
            if (previous + distance + speed * dt) / 2 > limit + 1e-10:
                return False
            previous = distance
        # Already in the soft-stop band: only allow movement returning toward
        # the same fixed route, never increase the allowed offset after pickup.
        return initial <= budget or previous < initial - 1e-6

    def snapshot(self) -> dict[str, Any]:
        return {"half_width_m": self.half_width, "stop_margin_m": self.margin if self.half_width is not None else None,
                "prediction_s": self.prediction_s, "points": self.points}


def pickup_settings(cfg: dict[str, Any]) -> dict[str, Any]:
    settings = dict((cfg.get("navigation") or {}).get("route_pickup") or {})
    settings["half_width_m"] = number(settings.get("half_width_m", 1.0), "half width", 0.1, 1.0)
    settings["stop_margin_m"] = number(settings.get("stop_margin_m", 0.10), "stop margin", 0.01, 0.5)
    settings["prediction_s"] = number(settings.get("prediction_s", 0.75), "prediction", 0.25, 2)
    settings["match_radius_m"] = number(settings.get("match_radius_m", 0.18), "target match radius", 0.03, 0.3)
    settings["rescan_s"] = number(settings.get("rescan_s", 1.0), "rescan", 0.1, 5)
    settings["suppression_s"] = number(settings.get("suppression_s", 15.0), "target suppression", 1, 120)
    offset = settings.get("arm_base_in_body", [0.0] * 6)
    require(isinstance(offset, (list, tuple)) and len(offset) == 6, "arm_base_in_body needs [x,y,z,roll,pitch,yaw]")
    settings["arm_base_in_body"] = [number(v, "arm base transform", -10, 10) for v in offset]
    joints = (cfg.get("mission") or {}).get("drop_joints")
    require(isinstance(joints, (list, tuple)) and len(joints) == 6,
            "native basket pickup needs six explicitly configured mission.drop_joints")
    settings["basket_joints"] = [number(v, "basket joint", -2 * math.pi, 2 * math.pi) for v in joints]
    require(settings["stop_margin_m"] <= settings["half_width_m"] / 2, "corridor margin exceeds half width")
    return settings


@dataclass(frozen=True)
class BallCandidate:
    target: Target
    map_point: tuple[float, float, float]
    distance_m: float
    offset_m: float


def camera_to_map(pose: dict[str, Any], cam_to_arm: np.ndarray,
                  arm_base_in_body: Sequence[float]) -> np.ndarray:
    quaternion = pose.get("orientation_xyzw")
    require(isinstance(quaternion, (list, tuple)) and len(quaternion) == 4,
            "full map orientation is required for ball projection")
    transform = quat_to_mat4(pose["x"], pose["y"], pose["z"], *quaternion)
    arm = np.asarray(cam_to_arm, dtype=float)
    require(arm.shape == (4, 4) and np.isfinite(arm).all(), "invalid hand-eye camera transform")
    return transform @ pose6d_to_mat4(*arm_base_in_body) @ arm


def ranked_balls(detections: Sequence[Any], depth: np.ndarray | None, K: np.ndarray,
                 cam_to_map: np.ndarray, pose: dict[str, Any], corridor: RouteCorridor,
                 wanted: Sequence[str]) -> tuple[list[BallCandidate], dict[str, int]]:
    counts = {"no_depth": 0, "outside": 0}
    if depth is None:
        counts["no_depth"] = len(detections)
        return [], counts
    require(depth.ndim == 2, "aligned depth image must be 2D")
    require(K.shape == (3, 3) and np.isfinite(K).all() and K[0, 0] > 0 and K[1, 1] > 0,
            "invalid camera intrinsics")
    require(cam_to_map.shape == (4, 4) and np.isfinite(cam_to_map).all(), "invalid camera/map transform")
    candidates = []
    height, width = depth.shape
    for detection in detections:
        if match_target_class(detection.class_name, wanted) is None:
            continue
        x1, y1, x2, y2 = detection.bbox_xyxy
        u, v = (x1 + x2) // 2, (y1 + y2) // 2
        if not (0 <= u < width and 0 <= v < height):
            counts["no_depth"] += 1
            continue
        # Keep depth sampling inside the detected silhouette to avoid nearby floor pixels.
        left, right = max(0, u - 4), min(width, u + 5)
        top, bottom = max(0, v - 4), min(height, v + 5)
        roi = np.asarray(depth[top:bottom, left:right], dtype=float).copy()
        roi[~np.isfinite(roi)] = 0
        if detection.mask is not None:
            require(detection.mask.shape == depth.shape, "detection and depth must be aligned")
            roi[detection.mask[top:bottom, left:right] <= 0] = 0
        if np.count_nonzero(roi > 0) < 3:
            counts["no_depth"] += 1
            continue
        meters = get_depth_mm(roi, u - left, v - top, 9) / 1000.0
        point = cam_to_map @ np.array([(u - K[0, 2]) * meters / K[0, 0],
                                       (v - K[1, 2]) * meters / K[1, 1], meters, 1])
        require(np.isfinite(point).all(), "invalid projected ball point")
        if not corridor.contains(point[:2]):
            counts["outside"] += 1
            continue
        offset = corridor.distance(float(point[0]), float(point[1]))
        target = Target(detection, (u, v), meters)
        candidates.append(BallCandidate(target, tuple(float(v) for v in point[:3]),
                                        math.hypot(point[0] - pose["x"], point[1] - pose["y"]), offset))
    return sorted(candidates, key=lambda ball: (ball.distance_m, -ball.target.detection.conf)), counts


class BallLock:
    """Lock one world-space ball; do not chase a changing per-frame nearest ball."""

    def __init__(self, radius: float, suppression_s: float, clock=time.monotonic) -> None:
        self.radius, self.suppression_s, self.clock = radius, suppression_s, clock
        self.anchor: tuple[float, float, float] | None = None
        self._ignored: list[tuple[tuple[float, float, float], float]] = []

    def eligible(self, candidates: Sequence[BallCandidate]) -> list[BallCandidate]:
        now = self.clock()
        self._ignored = [(p, expiry) for p, expiry in self._ignored if now < expiry]
        return [ball for ball in candidates if not any(
            math.dist(ball.map_point[:2], p[:2]) <= min(0.06, self.radius) for p, _ in self._ignored)]

    def choose(self, candidates: Sequence[BallCandidate]) -> BallCandidate | None:
        eligible = self.eligible(candidates)
        selected = min(eligible, key=lambda ball: ball.distance_m) if eligible else None
        self.anchor = selected.map_point if selected else None
        return selected

    def match(self, candidates: Sequence[BallCandidate]) -> BallCandidate | None:
        if self.anchor is None:
            return None
        nearby = [ball for ball in candidates if math.dist(ball.map_point[:2], self.anchor[:2]) <= self.radius]
        nearby.sort(key=lambda ball: math.dist(ball.map_point[:2], self.anchor[:2]))
        if not nearby:
            return None
        # A distinct neighboring ball must not cause target switching; an
        # ambiguous association stops, while separable adjacent balls remain pickable.
        if len(nearby) > 1 and (math.dist(nearby[1].map_point[:2], self.anchor[:2]) -
                                math.dist(nearby[0].map_point[:2], self.anchor[:2])) < 0.05:
            return None
        return nearby[0]

    def finish(self) -> None:
        if self.anchor is not None and self.suppression_s > 0:
            self._ignored.append((self.anchor, self.clock() + self.suppression_s))
            self._ignored = self._ignored[-256:]
        self.anchor = None
