"""Route message validation shared by navigation, planning and the web console."""

from __future__ import annotations

import json
import math
from typing import AbstractSet, Any, Sequence


class RouteError(RuntimeError):
    """Route operation failed or its execution prerequisites were lost."""


def require(condition: bool, message: str) -> None:
    if not condition:
        raise RouteError(message)


def text(value: Any, label: str, *, empty: bool = False) -> str:
    require(isinstance(value, str), f"{label} must be a string")
    require((empty or bool(value)) and len(value.encode("utf-8")) <= 128,
            f"invalid {label} length")
    require(all(ord(c) >= 32 and ord(c) != 127 for c in value), f"invalid {label}")
    return value


def number(value: Any, label: str, low: float, high: float) -> float:
    require(type(value) in (float, int), f"{label} must be numeric")
    try:
        result = float(value)
    except OverflowError as exc:
        raise RouteError(f"{label} is too large") from exc
    require(math.isfinite(result) and low <= result <= high, f"{label} out of bounds")
    return result


def integer(value: Any, label: str, low: int, high: int) -> int:
    require(type(value) is int and low <= value <= high, f"{label} must be an integer in {low}..{high}")
    return value


def boolean(value: Any, label: str) -> bool:
    require(type(value) is bool, f"{label} must be boolean")
    return value


def _unique_pairs(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        require(key not in result, f"duplicate JSON field: {key}")
        result[key] = value
    return result


def _invalid_constant(value: str) -> None:
    raise RouteError(f"nonfinite JSON value: {value}")


def decode(contents: str, *, max_bytes: int = 4096) -> dict[str, Any]:
    require(isinstance(contents, str) and 0 < len(contents.encode("utf-8")) <= max_bytes,
            "invalid JSON message size")
    try:
        result = json.loads(contents, object_pairs_hook=_unique_pairs, parse_constant=_invalid_constant)
    except (ValueError, RecursionError) as exc:
        raise RouteError(f"invalid JSON message: {exc}") from exc
    require(isinstance(result, dict), "JSON object required")
    return result


def fields(data: dict[str, Any], required: AbstractSet[str], optional: AbstractSet[str] = frozenset()) -> None:
    require(required <= data.keys(), f"missing fields: {sorted(required - data.keys())}")
    require(data.keys() <= required | optional, f"unsupported fields: {sorted(data.keys() - required - optional)}")


def identity(data: dict[str, Any], *, empty: bool = False) -> tuple[str, str, str]:
    return (text(data.get("map"), "map", empty=empty),
            text(data.get("session"), "session", empty=empty),
            text(data.get("route_id"), "route_id", empty=empty))


def route_options(points: Sequence[Sequence[float]], speed: float, return_to_start: bool,
                  round_trips: int, endpoint_dwell: float) -> dict[str, Any]:
    require(isinstance(points, (list, tuple)) and 2 <= len(points) <= 2048, "route needs 2..2048 points")
    validated = []
    length = 0.0
    for pair in points:
        require(isinstance(pair, (list, tuple)) and len(pair) == 2, "point must be [x, y]")
        point = [number(v, "coordinate", -100000, 100000) for v in pair]
        if validated:
            segment = math.dist(validated[-1], point)
            require(segment >= 1e-4, "duplicate/too-short adjacent segment")
            length += segment
        validated.append(point)
    require(length <= 500, "route exceeds 500 m")
    speed = number(speed, "speed", 0, 1)
    require(speed > 0, "speed must be positive; use stop_route to stop")
    boolean(return_to_start, "return_to_start")
    integer(round_trips, "round_trips", 0, 100)
    require(return_to_start or round_trips == 1, "single direction requires round_trips=1")
    require(length * (2 * max(1, round_trips) if return_to_start else 1) <= 50000,
            "route travel budget exceeded")
    return {"points": validated, "speed": speed, "return_to_start": return_to_start,
            "round_trips": round_trips, "endpoint_dwell": number(endpoint_dwell, "endpoint_dwell", 0, 600)}
