"""Continuous crouched pickup with a per-mission drop sequence."""

from __future__ import annotations

import random
import threading
from dataclasses import dataclass
from typing import Any, Callable, Optional, Sequence

import numpy as np

from drivers.camera import CameraDriver
from drivers.robot import RobotDriver
from utils.yolo_utils import Detector
from web.common import Console
from .preview import preview_pump, stop_requested
from .wrist import run_single_grasp


@dataclass
class DropState:
    completed: int = 0


def _select_drop_joints(
    mission_cfg: dict[str, Any], completed_drops: int = 0,
) -> Optional[np.ndarray]:
    configured = mission_cfg.get("drop_joints")
    if configured is None:
        return None
    joints = np.array(configured, dtype=float, copy=True)
    if joints.shape != (6,) or not np.isfinite(joints).all():
        raise ValueError("mission.drop_joints must contain six finite joint angles")
    if mission_cfg.get("drop_alternate_side", False):
        if completed_drops % 2:
            joints[0] = -joints[0]
    elif mission_cfg.get("drop_random_side", False):
        joints[0] = random.choice((-1.0, 1.0)) * abs(joints[0])
    return joints


def run_crouched_grasps(
    cfg: dict[str, Any],
    camera: CameraDriver,
    detect: Detector,
    robot: Optional[RobotDriver],
    target_classes: Sequence[str],
    timeout_s: float,
    dry_run: bool,
    show_window: bool,
    web: Optional[Console],
    stop: threading.Event,
    *,
    single_pick: bool = False,
    grasp_selector: Optional[Callable[..., Any]] = None,
    config_provider: Optional[Callable[[], dict[str, Any]]] = None,
    drop_state: Optional[DropState] = None,
) -> int:
    """Start at observe, grasp/drop/reobserve until exhausted; caller handles standing."""
    mission_cfg = cfg.get("mission") or {}
    collect_cfg = mission_cfg.get("crouched_pick") or {}
    repeat = bool(collect_cfg.get("enabled", False)) and not single_pick
    next_timeout = float(collect_cfg.get("next_target_timeout_s", 1.0))
    if not np.isfinite(next_timeout) or next_timeout <= 0.0:
        raise ValueError("mission.crouched_pick.next_target_timeout_s must be positive and finite")
    if not dry_run and robot is None:
        raise ValueError("Crouched grasp execution requires a robot")
    ready_cfg = (cfg.get("robot") or {}).get("ready_pose") or {}
    if drop_state is None:
        drop_state = DropState()
    collected = 0
    while not stop_requested(stop, web):
        success = run_single_grasp(
            cfg, camera, detect, None if dry_run else robot, target_classes,
            timeout_s if collected == 0 else next_timeout,
            dry_run, show_window, web, stop,
            grasp_selector=grasp_selector,
            config_provider=config_provider,
        )
        if not success:
            print(f"[Mission] End crouched pickup after {collected} drops: "
                  "no valid target, grasp failed, or stopped")
            break
        if dry_run:
            return 1
        if stop_requested(stop, web):
            break
        assert robot is not None
        with preview_pump(camera, web, "wrist"):
            if robot.is_holding_object() is False:
                print("[Mission] Gripper empty after grasp; skip drop")
                if web is not None:
                    web.add_event("Gripper empty after grasp; drop skipped", "warn")
                break
            drop_joints = _select_drop_joints(mission_cfg, drop_state.completed)
            if drop_joints is not None:
                print(f"[Mission] Move to crouched drop pose {list(drop_joints)}")
                if not robot.move_joints(drop_joints):
                    raise RuntimeError("Drop pose not reached; keeping the object")
            if stop_requested(stop, web):
                break
            print("[Mission] Release gripper before standing")
            robot.release_gripper()
            drop_state.completed += 1
        collected += 1
        print(f"[Mission] Crouched pickup: {collected} dropped")
        if web is not None:
            web.set_status({"stage": "crouched pickup", "collected": collected})
            web.add_event(f"Crouched pickup: {collected} dropped", "ok")
        if not repeat or stop_requested(stop, web):
            break
        with preview_pump(camera, web, "wrist"):
            if not robot.move_park():
                raise RuntimeError("Arm not parked; cannot return from drop to observe")
            if stop_requested(stop, web):
                break
            if not robot.move_ready(ready_cfg):
                raise RuntimeError("Unable to return to the observe pose for another grasp")
    return collected
