from __future__ import annotations

from .base import RobotDriver
from .chassis import configured_chassis
from .tron2_driver import Tron2Driver

__all__ = ["RobotDriver", "Tron2Driver", "make_robot"]


def make_robot(cfg: dict) -> RobotDriver:
    """Create a robot driver from config/default.yaml."""
    robot_cfg = cfg.get("robot") or {}
    robot_type = str(robot_cfg.get("type", "")).lower()
    if robot_type == "tron2_sim":
        from drivers.sim import SimTron2Driver, get_world
        return SimTron2Driver(robot_cfg, get_world(cfg), cfg.get("sim"))
    if robot_type != "tron2":
        raise ValueError(f"Unsupported robot.type {robot_type!r}; expected 'tron2' or 'tron2_sim'")
    return Tron2Driver(robot_cfg, chassis=configured_chassis(cfg))
