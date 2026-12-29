"""Map geometry for scan route planning and pickup target selection."""

from __future__ import annotations

from shapely.geometry import LineString, Point, Polygon

from navigation.protocol import number, require


def pick_polygon(points) -> Polygon:
    require(isinstance(points, (list, tuple)) and 3 <= len(points) <= 64,
            "Draw a pick area first (3-64 vertices)")
    coords = []
    for p in points:
        require(isinstance(p, (list, tuple)) and len(p) == 2, "Pick-area vertices must be [x, y]")
        coords.append(tuple(number(v, "pick-area coordinate", -100000, 100000) for v in p))
    polygon = Polygon(coords)
    require(polygon.is_valid and polygon.area > 0, "Pick area must not self-intersect or collapse to a line")
    return polygon


def center_region(polygon: Polygon, radius: float):
    region = polygon.buffer(-radius, join_style="mitre")
    require(not region.is_empty, "Pick area is too narrow to fit the chassis")
    return region


def segment_shape(a, b):
    return Point(a) if tuple(a) == tuple(b) else LineString([a, b])
