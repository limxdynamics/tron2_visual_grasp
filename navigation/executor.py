"""Polyline interpolation and route progress, independent of ROS and the transport."""

from __future__ import annotations

import math
from typing import Any, Callable, Sequence


def densify(points: Sequence[Sequence[float]], step: float) -> list[tuple[float, float]]:
    result = [tuple(points[0][:2])]
    for a, b in zip(points, points[1:]):
        length = math.dist(a[:2], b[:2])
        count = max(1, math.ceil(length / step))
        result.extend((a[0] + (b[0] - a[0]) * i / count, a[1] + (b[1] - a[1]) * i / count)
                      for i in range(1, count + 1))
    return result


def _project(point: Sequence[float], a: Sequence[float], b: Sequence[float]) -> tuple[float, tuple[float, float], float]:
    """Distance to segment ab, closest point, and its fraction along ab."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 <= 0 else max(0.0, min(1.0, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length2))
    closest = (a[0] + t * dx, a[1] + t * dy)
    return math.dist(point[:2], closest), closest, t


class RouteExecutor:
    """Leg sequencing (approach, outbound, return, dwell, round trips) over a fixed polyline."""

    def __init__(self, options: dict[str, Any], *, goal_tolerance: float, approach_threshold: float,
                 rejoin_tolerance: float, clock: Callable[[], float]) -> None:
        self.points = [tuple(p) for p in options["points"]]
        self.return_to_start = options["return_to_start"]
        self.round_trips = options["round_trips"]
        self.dwell_s = options["endpoint_dwell"]
        self.goal_tolerance, self.approach_threshold = goal_tolerance, approach_threshold
        self.rejoin_tolerance, self._clock = rejoin_tolerance, clock
        self.leg = "outbound"
        self.completed_round_trips = 0
        self.segment = 0
        self.rejoining = False
        self.dwelling_until: float | None = None
        self.finished = False

    def _leg_points(self) -> list[tuple[float, float]]:
        if self.leg == "return":
            return self.points[::-1]
        return self.points

    def _original_segment(self, index: int) -> int:
        return len(self.points) - 2 - index if self.leg == "return" else index

    def begin(self, pose: dict[str, Any]) -> list[tuple[float, float]]:
        if math.dist((pose["x"], pose["y"]), self.points[0]) > self.approach_threshold:
            self.leg = "approach"
            return [(pose["x"], pose["y"]), self.points[0]]
        self.leg = "outbound"
        return list(self.points)

    def rejoin(self, pose: dict[str, Any]) -> list[tuple[float, float]]:
        """Path from the current pose back onto the unfinished part of the current leg."""
        here = (pose["x"], pose["y"])
        if self.leg == "approach":
            return [here, self.points[0]]
        leg = self._leg_points()
        local = self._local_segment(leg)
        _, closest, _ = _project(here, leg[local], leg[local + 1])
        self.rejoining = True
        return [here, closest, *leg[local + 1:]]

    def _local_segment(self, leg: list[tuple[float, float]]) -> int:
        start = self._original_segment(self.segment) if self.leg == "return" else self.segment
        return max(0, min(start, len(leg) - 2))

    def _advance(self) -> list[tuple[float, float]] | None:
        """Leg finished: return the next leg's path, or None when the route is complete."""
        self.rejoining = False
        if self.leg == "approach":
            self.leg, self.segment = "outbound", 0
            return list(self.points)
        if self.leg == "outbound":
            if not self.return_to_start:
                self.completed_round_trips = 1
                self.finished = True
                return None
            self.leg, self.segment = "return", len(self.points) - 2
            return self.points[::-1]
        self.completed_round_trips += 1
        if self.round_trips and self.completed_round_trips >= self.round_trips:
            self.finished = True
            return None
        self.leg, self.segment = "outbound", 0
        return list(self.points)

    def update(self, pose: dict[str, Any]) -> tuple[str, list[tuple[float, float]] | None]:
        """Returns ("track", None) to keep going, ("path", pts) for a new leg, ("dwell"/"done", None)."""
        now = self._clock()
        if self.finished:
            return "done", None
        if self.dwelling_until is not None:
            if now < self.dwelling_until:
                return "dwell", None
            self.dwelling_until = None
            path = self._advance()
            return ("path", path) if path is not None else ("done", None)
        here = (pose["x"], pose["y"])
        if self.leg == "approach":
            if math.dist(here, self.points[0]) <= self.goal_tolerance:
                return "path", self._advance()
            return "track", None
        leg = self._leg_points()
        local = self._local_segment(leg)
        # The segment index only moves forward, so a closed loop cannot finish at its start.
        best = (math.inf, local)
        for index in range(local, min(local + 3, len(leg) - 1)):
            distance, _, _ = _project(here, leg[index], leg[index + 1])
            if distance < best[0] - 1e-9:
                best = (distance, index)
        local = best[1]
        self.segment = self._original_segment(local)
        if self.rejoining and best[0] <= self.rejoin_tolerance:
            self.rejoining = False
        if local == len(leg) - 2 and math.dist(here, leg[-1]) <= self.goal_tolerance:
            another_leg = ((self.leg == "outbound" and self.return_to_start) or
                           (self.leg == "return" and not (self.round_trips and
                                                          self.completed_round_trips + 1 >= self.round_trips)))
            if self.dwell_s > 0 and another_leg:
                self.dwelling_until = now + self.dwell_s
                return "dwell", None
            path = self._advance()
            return ("path", path) if path is not None else ("done", None)
        return "track", None
