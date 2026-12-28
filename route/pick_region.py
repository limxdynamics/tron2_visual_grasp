"""Map geometry for scan route planning and pickup target selection."""

from __future__ import annotations

from shapely.geometry import LineString, Point, Polygon

from navigation.protocol import number, require


def pick_polygon(points) -> Polygon:
    require(isinstance(points, (list, tuple)) and 3 <= len(points) <= 64,
            "请先画拾取区域（3～64 个顶点）")
    coords = []
    for p in points:
        require(isinstance(p, (list, tuple)) and len(p) == 2, "拾取区域顶点必须为 [x, y]")
        coords.append(tuple(number(v, "拾取区域坐标", -100000, 100000) for v in p))
    polygon = Polygon(coords)
    require(polygon.is_valid and polygon.area > 0, "拾取区域不能自交或退化成线")
    return polygon


def center_region(polygon: Polygon, radius: float):
    region = polygon.buffer(-radius, join_style="mitre")
    require(not region.is_empty, "拾取区域过窄，无法容纳底盘")
    return region


def segment_shape(a, b):
    return Point(a) if tuple(a) == tuple(b) else LineString([a, b])
