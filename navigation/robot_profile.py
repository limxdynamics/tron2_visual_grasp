"""Chassis type (WF wheel-foot / SF sole-foot) detection and per-type navigation limits."""

from __future__ import annotations

import json
import time
from typing import Any

from drivers.robot.chassis import ROBOT_TYPES, chassis_from_accid, configured_chassis
from .protocol import RouteError, number, require


def robot_type_from_accid(accid: str) -> str:
    chassis = chassis_from_accid(accid)
    if chassis is None:
        raise RouteError(f"Cannot determine robot type from chassis identity {accid!r} "
                         "(expected WF_/SF_ prefix); set navigation.ros2.robot_type explicitly")
    return chassis


def detect_accid(cfg: dict[str, Any], timeout: float = 5.0) -> str:
    """Read the identity the robot announces on connect; sends nothing."""
    import websocket

    tron2 = (cfg.get("robot") or {}).get("tron2") or {}
    if tron2.get("accid"):
        return str(tron2["accid"])
    url = f"ws://{tron2.get('robot_ip', '10.192.1.2')}:{int(tron2.get('port', 5000))}"
    deadline = time.monotonic() + timeout
    try:
        connection = websocket.create_connection(url, timeout=timeout)
    except Exception as exc:
        raise RouteError(f"Cannot connect to {url} to read chassis identity: {exc}") from exc
    try:
        while time.monotonic() < deadline:
            connection.settimeout(max(0.1, deadline - time.monotonic()))
            try:
                message = json.loads(connection.recv())
            except (ValueError, TypeError):
                continue
            except websocket.WebSocketTimeoutException:
                break
            if isinstance(message, dict) and message.get("accid"):
                return str(message["accid"])
    finally:
        connection.close()
    raise RouteError(f"No chassis identity received from {url} within {timeout:.0f} s; "
                     "set navigation.ros2.robot_type explicitly")


def resolve_profile(cfg: dict[str, Any], *, accid: str | None = None) -> dict[str, Any]:
    ros2 = (cfg.get("navigation") or {}).get("ros2") or {}
    configured = configured_chassis(cfg)
    if configured == "AUTO":
        accid = accid or detect_accid(cfg)
        robot_type = robot_type_from_accid(accid)
    else:
        require(configured in ROBOT_TYPES, "navigation.ros2.robot_type must be auto, WF, or SF")
        robot_type = configured
    profile = dict((ros2.get("profiles") or {}).get(robot_type) or {})
    require(profile, f"navigation.ros2.profiles is missing the {robot_type} profile")
    profile["type"] = robot_type
    profile["accid"] = accid
    number(profile.get("max_linear_mps"), f"{robot_type}.max_linear_mps", 0.05, 0.8)
    number(profile.get("max_angular_rps"), f"{robot_type}.max_angular_rps", 0.05, 1.0)
    number(profile.get("max_reverse_mps", 0.0), f"{robot_type}.max_reverse_mps", 0.0, 0.3)
    number(profile.get("base_yaw_offset_deg"), f"{robot_type}.base_yaw_offset_deg", -180, 180)
    profile["allow_lateral"] = bool(profile.get("allow_lateral", False))
    return profile
