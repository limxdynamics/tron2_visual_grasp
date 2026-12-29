"""One-pass pickup route over all balls on the court (map frame, metres/radians).

Obstacles (net, posts, benches) are convex polygons inflated by the robot
radius; collision-free paths come from a visibility graph, and the visiting
order is an open TSP (fixed start, optional fixed end) whose cost is path
length plus a per-radian heading-change penalty.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from typing import Optional, Sequence

from shapely.geometry import Point as MapPoint

from .pick_region import center_region, pick_polygon, segment_shape

Point = tuple[float, float]
Polygon = list[Point]

_GRAPH_MARGIN_M = 0.02
_INF = float("inf")


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _cross(o: Point, a: Point, b: Point) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def inflate_convex(polygon: Sequence[Point], r: float) -> Polygon:
    """Offset each edge of a convex polygon outward by r (mitred corners)."""
    pts = [(float(x), float(y)) for x, y in polygon]
    if len(pts) < 3:
        raise ValueError("obstacle polygon needs >= 3 vertices")
    area2 = sum(pts[i][0] * pts[i - 1][1] - pts[i - 1][0] * pts[i][1] for i in range(len(pts)))
    if area2 > 0:  # make it counter-clockwise
        pts.reverse()
    n = len(pts)
    lines = []
    for i in range(n):
        (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        nx, ny = dy / length, -dx / length  # outward normal of a CCW polygon
        lines.append(((x1 + nx * r, y1 + ny * r), (dx, dy)))
    out: Polygon = []
    for i in range(n):
        (p, d), (q, e) = lines[i - 1], lines[i]
        det = d[0] * e[1] - d[1] * e[0]
        if abs(det) < 1e-12:
            out.append(q)
            continue
        t = ((q[0] - p[0]) * e[1] - (q[1] - p[1]) * e[0]) / det
        out.append((p[0] + d[0] * t, p[1] + d[1] * t))
    return out


def _strictly_inside(p: Point, poly: Sequence[Point]) -> bool:
    n = len(poly)
    signs = [_cross(poly[i], poly[(i + 1) % n], p) for i in range(n)]
    return all(s > 1e-9 for s in signs) or all(s < -1e-9 for s in signs)


def _segments_cross(a: Point, b: Point, c: Point, d: Point) -> bool:
    d1, d2 = _cross(a, b, c), _cross(a, b, d)
    d3, d4 = _cross(c, d, a), _cross(c, d, b)
    return d1 * d2 < -1e-12 and d3 * d4 < -1e-12


def segment_free(a: Point, b: Point, obstacles: Sequence[Sequence[Point]]) -> bool:
    for poly in obstacles:
        if _strictly_inside(a, poly) or _strictly_inside(b, poly):
            return False
        n = len(poly)
        if any(_segments_cross(a, b, poly[i], poly[(i + 1) % n]) for i in range(n)):
            return False
        mid = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)
        if _strictly_inside(mid, poly):
            return False
    return True


def _nearest_on_boundary(p: Point, poly: Sequence[Point]) -> Point:
    best, best_d = poly[0], _INF
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
        q = (a[0] + dx * t, a[1] + dy * t)
        d = math.hypot(q[0] - p[0], q[1] - p[1])
        if d < best_d:
            best, best_d = q, d
    return best


@dataclass
class PlannerConfig:
    robot_radius_m: float = 0.45
    approach_offset_m: float = 0.6
    turn_cost_m_per_rad: float = 0.5
    max_passes: int = 50

    @classmethod
    def from_cfg(cls, cfg: dict) -> "PlannerConfig":
        return cls(robot_radius_m=float(cfg.get("robot_radius_m", 0.45)),
                   approach_offset_m=float(cfg.get("approach_offset_m", 0.6)),
                   turn_cost_m_per_rad=float(cfg.get("turn_cost_m_per_rad", 0.5)))


@dataclass
class CourtPlan:
    order: list[int]                          # ball indices in visiting order
    goals: list[tuple[float, float, float]]   # approach pose (x, y, yaw) per visited ball
    path: list[Point]                         # full polyline start -> ... -> end
    length_m: float
    turn_rad: float
    obstacles: list[Polygon] = field(default_factory=list)  # inflated
    skipped: list[tuple[int, str]] = field(default_factory=list)


@dataclass
class _Leg:
    points: list[Point]
    length: float
    dep: float
    arr: float
    inner_turn: float


def _leg(points: list[Point]) -> _Leg:
    segs = [(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:])
            if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-9]
    if not segs:
        return _Leg(points, 0.0, 0.0, 0.0, 0.0)
    heads = [math.atan2(dy, dx) for dx, dy in segs]
    inner = sum(abs(_wrap(h2 - h1)) for h1, h2 in zip(heads, heads[1:]))
    return _Leg(points, sum(math.hypot(dx, dy) for dx, dy in segs), heads[0], heads[-1], inner)


def _all_pairs_legs(keys: list[Point], vertices: list[Point],
                    obstacles: list[Polygon], region=None) -> list[list[Optional[_Leg]]]:
    nodes = keys + vertices
    n, k = len(nodes), len(keys)
    adj: list[list[tuple[int, float]]] = [[] for _ in range(n)]
    for i in range(n):
        for j in range(i + 1, n):
            if (region is None or region.covers(segment_shape(nodes[i], nodes[j]))) and \
                    segment_free(nodes[i], nodes[j], obstacles):
                d = math.hypot(nodes[i][0] - nodes[j][0], nodes[i][1] - nodes[j][1])
                adj[i].append((j, d))
                adj[j].append((i, d))
    legs: list[list[Optional[_Leg]]] = [[None] * k for _ in range(k)]
    for src in range(k):
        dist = [_INF] * n
        prev = [-1] * n
        dist[src] = 0.0
        heap = [(0.0, src)]
        while heap:
            d, u = heapq.heappop(heap)
            if d > dist[u]:
                continue
            # Other balls are not waypoints; only obstacle vertices relay a path.
            if u != src and u < k:
                continue
            for v, w in adj[u]:
                if d + w < dist[v]:
                    dist[v], prev[v] = d + w, u
                    heapq.heappush(heap, (d + w, v))
        for dst in range(k):
            if dst == src or dist[dst] == _INF:
                continue
            chain, u = [], dst
            while u != -1:
                chain.append(nodes[u])
                u = prev[u]
            legs[src][dst] = _leg(chain[::-1])
    return legs


def _route_cost(seq: Sequence[int], legs: list[list[Optional[_Leg]]],
                start_yaw: Optional[float], w: float) -> float:
    total, heading = 0.0, start_yaw
    for a, b in zip(seq, seq[1:]):
        leg = legs[a][b]
        if leg is None:
            return _INF
        if leg.length <= 0.0:
            continue
        turn = leg.inner_turn + (0.0 if heading is None else abs(_wrap(leg.dep - heading)))
        total += leg.length + w * turn
        heading = leg.arr
    return total


def _improve(seq: list[int], fixed_end: bool, cost, max_passes: int) -> list[int]:
    """2-opt reversals plus single-node relocation, first improvement."""
    best = cost(seq)
    last = len(seq) - (2 if fixed_end else 1)
    for _ in range(max_passes):
        improved = False
        for i in range(1, last):
            for j in range(i + 1, last + 1):
                cand = seq[:i] + seq[i:j + 1][::-1] + seq[j + 1:]
                c = cost(cand)
                if c < best - 1e-9:
                    seq, best, improved = cand, c, True
        for i in range(1, last + 1):
            node = seq[i]
            rest = seq[:i] + seq[i + 1:]
            for j in range(1, last + 1):
                if j == i:
                    continue
                cand = rest[:j] + [node] + rest[j:]
                c = cost(cand)
                if c < best - 1e-9:
                    seq, best, improved = cand, c, True
                    break
        if not improved:
            break
    return seq


def _point_before(points: list[Point], distance: float) -> Point:
    """Point `distance` back along a polyline from its end."""
    remaining = distance
    for b, a in zip(points[::-1], points[-2::-1]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg >= remaining and seg > 0:
            t = remaining / seg
            return (b[0] + (a[0] - b[0]) * t, b[1] + (a[1] - b[1]) * t)
        remaining -= seg
    return points[0]


def plan_route(start: Sequence[float], balls: Sequence[Point], *,
               end: Optional[Sequence[float]] = None,
               obstacles: Sequence[Sequence[Point]] = (),
               pick_area: Optional[Sequence[Point]] = None,
               cfg: Optional[PlannerConfig] = None) -> CourtPlan:
    cfg = cfg or PlannerConfig()
    r = cfg.robot_radius_m
    blocked = [inflate_convex(p, r) for p in obstacles]
    graph_polys = [inflate_convex(p, r + _GRAPH_MARGIN_M) for p in obstacles]
    vertices = [v for poly in graph_polys for v in poly]
    start_xy = (float(start[0]), float(start[1]))
    start_yaw = float(start[2]) if len(start) > 2 and start[2] is not None else None
    area = pick_polygon(pick_area) if pick_area is not None else None
    region = center_region(area, r) if area is not None else None
    if region is not None:
        if not region.covers(MapPoint(start_xy)):
            raise ValueError(
                "Place the robot inside the pick area with at least one chassis radius of clearance from the boundary")
        # Only the connected component containing the robot is reachable.
        if region.geom_type == "MultiPolygon":
            region = next(p for p in region.geoms if p.covers(MapPoint(start_xy)))
        vertices = [v for v in vertices if region.covers(MapPoint(v))]
        vertices.extend(region.exterior.coords[:-1])
        vertices.append(start_xy)  # Any two reachable targets can at least retrace via the start.

    skipped: list[tuple[int, str]] = []
    targets: list[Point] = []
    ball_ids: list[int] = []
    for idx, (bx, by) in enumerate(balls):
        if area is not None and not area.covers(MapPoint(bx, by)):
            skipped.append((idx, "outside pick_area"))
            continue
        target = (float(bx), float(by))
        for poly, graph_poly in zip(blocked, graph_polys):
            if _strictly_inside(target, poly):
                # Too close to an obstacle for the base: stop on its clearance boundary.
                target = _nearest_on_boundary(target, graph_poly)
        if region is not None and not region.covers(MapPoint(target)):
            skipped.append((idx, "pick point is outside the chassis-feasible area"))
            continue
        if not segment_free(target, target, blocked):
            skipped.append((idx, "inside obstacle clearance"))
            continue
        targets.append(target)
        ball_ids.append(idx)

    keys = [start_xy] + targets
    if end is not None:
        keys.append((float(end[0]), float(end[1])))
    legs = _all_pairs_legs(keys, vertices, blocked, region)

    reachable = [i for i in range(1, len(targets) + 1) if legs[0][i] is not None]
    for i in range(1, len(targets) + 1):
        if i not in reachable:
            skipped.append((ball_ids[i - 1], "no collision-free path"))
    end_key = len(keys) - 1 if end is not None else None
    if end_key is not None and legs[0][end_key] is None:
        raise ValueError("end point is unreachable from start")

    w = cfg.turn_cost_m_per_rad

    def cost(seq: Sequence[int]) -> float:
        return _route_cost(seq, legs, start_yaw, w)

    # Nearest-neighbour seed, then local search.
    seq, todo = [0], set(reachable)
    while todo:
        nxt = min(todo, key=lambda j: cost(seq + [j]))
        seq.append(nxt)
        todo.discard(nxt)
    if end_key is not None:
        seq.append(end_key)
    seq = _improve(seq, end_key is not None, cost, cfg.max_passes)

    path: list[Point] = [start_xy]
    goals: list[tuple[float, float, float]] = []
    order: list[int] = []
    turn = 0.0
    heading = start_yaw
    for a, b in zip(seq, seq[1:]):
        leg = legs[a][b]
        path.extend(leg.points[1:])
        if leg.length > 0.0:
            turn += leg.inner_turn + (0.0 if heading is None else abs(_wrap(leg.dep - heading)))
            heading = leg.arr
        if b == end_key:
            continue
        ball_idx = ball_ids[b - 1]
        ball = (float(balls[ball_idx][0]), float(balls[ball_idx][1]))
        back = max(0.0, cfg.approach_offset_m - math.hypot(ball[0] - keys[b][0], ball[1] - keys[b][1]))
        gx, gy = _point_before(leg.points, back) if leg.length > 0.0 else keys[b]
        yaw = math.atan2(ball[1] - gy, ball[0] - gx) if math.hypot(ball[0] - gx, ball[1] - gy) > 1e-6 \
            else (heading if heading is not None else 0.0)
        goals.append((gx, gy, yaw))
        order.append(ball_idx)

    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
    return CourtPlan(order, goals, path, length, turn, blocked, skipped)
