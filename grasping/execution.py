"""Solve wrist-camera grasps and execute Cartesian picks on the arm."""

from __future__ import annotations

import os
from typing import Any, Optional

import numpy as np

from drivers.robot import RobotDriver
from utils.camera_utils import compose_cam_to_base_transform
from utils.transforms import (
    class_grasp_offset_m,
    grasp_clearance_reason,
    offset_pose6d,
    rotation_matrix_to_euler_zyx,
    transform_grasp_pose_to_base,
)


def _dump_grasp_solve(tcp_to_base, hand_eye, camera_to_base, best) -> None:
    """Print the camera->base solve so a mis-aimed grasp can be traced to its
    source (arm TCP pose, hand-eye, or the back-projected object point).
    Set GRASP_DEBUG=0 to silence."""
    def _rpy_deg(T):
        return np.degrees(rotation_matrix_to_euler_zyx(np.asarray(T)[:3, :3]))

    p_cam = np.asarray(best.position, dtype=float).reshape(3)
    cb = np.asarray(camera_to_base, float)
    p_base = (cb @ np.array([*p_cam, 1.0]))[:3]
    cam_pos = cb[:3, 3]
    optical = cb[:3, 2]  # camera +Z (optical/depth axis) in base
    optical = optical / max(np.linalg.norm(optical), 1e-9)
    pitch_deg = float(np.degrees(np.arcsin(-optical[2])))  # +down tilt of the view ray
    print("[Solve] ---- camera->base grasp solve ----")
    print(f"[Solve] arm TCP  pos={np.round(tcp_to_base[:3, 3], 4).tolist()} "
          f"rpy_deg={np.round(_rpy_deg(tcp_to_base), 1).tolist()}")
    print(f"[Solve] hand_eye pos={np.round(np.asarray(hand_eye)[:3, 3], 4).tolist()} "
          f"rpy_deg={np.round(_rpy_deg(hand_eye), 1).tolist()}")
    print(f"[Solve] camera   pos={np.round(cam_pos, 4).tolist()} "
          f"optical_axis(+Z)_in_base={np.round(optical, 3).tolist()} downtilt={pitch_deg:+.0f}deg")
    print(f"[Solve] object   cam={np.round(p_cam, 4).tolist()} base={np.round(p_base, 4).tolist()}")
    print("[Solve] sanity: base +x=forward +y=left +z=up. A look-down wrist should give "
          "optical_axis ~[+0.6..0.8, ~0, -0.6..-0.8] (downtilt ~+40-60deg); object base +x "
          "forward, +y ~0 for a centred target, +z near the floor.")


def solve_grasp_pose(
    best: Any,
    tcp_to_base: np.ndarray,
    hand_eye: np.ndarray,
    cfg: dict[str, Any],
    grasp_cfg: dict[str, Any],
    quiet: bool = False,
) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """Camera-frame grasp -> base-frame (grasp6d, pregrasp6d), class offset included."""
    camera_to_base = compose_cam_to_base_transform(tcp_to_base, hand_eye, cfg)
    if not quiet and os.environ.get("GRASP_DEBUG", "1") != "0":
        _dump_grasp_solve(tcp_to_base, hand_eye, camera_to_base, best)
    min_base_z_m = float(grasp_cfg.get("min_base_z_m", 0.0))
    grasp6d, pregrasp6d = transform_grasp_pose_to_base(
        best.position,
        best.tcp_rotation,
        camera_to_base,
        float(grasp_cfg.get("pregrasp_offset_m", 0.08)),
        insertion_depth_m=float(grasp_cfg.get("insertion_depth_m", 0.0)),
        top_down=bool(grasp_cfg.get("top_down", True)),
        current_tool_rotation=tcp_to_base[:3, :3],
        min_base_z_m=min_base_z_m,
        orientation_mode=str(grasp_cfg.get("orientation_mode", "keep")).lower(),
        hand_eye_rotation=hand_eye[:3, :3],
        open_flip=bool(grasp_cfg.get("gripper_open_flip", False)),
    )
    class_offset = class_grasp_offset_m(grasp_cfg, best.class_name)
    if any(class_offset):
        grasp6d = offset_pose6d(grasp6d, class_offset, min_base_z_m)
        pregrasp6d = offset_pose6d(pregrasp6d, class_offset, min_base_z_m)
        if not quiet:
            print(
                f"[Grasp] {best.class_name} offset "
                f"dx={class_offset[0]:+.3f} dy={class_offset[1]:+.3f} "
                f"dz={class_offset[2]:+.3f} m"
            )
    return grasp6d, pregrasp6d


def execute_grasp(
    robot: RobotDriver,
    grasp6d: tuple[float, ...],
    pre6d: tuple[float, ...],
    *,
    dry_run: bool,
    outcome: Optional[dict[str, Any]] = None,
    move_duration_s: float = 1.5,
    open_first: bool = True,
    min_base_x_m: Optional[float] = None,
) -> bool:
    """Run one grasp; outcome["reason"] explains a failure for the caller's UI."""
    def _record(reason: str) -> None:
        if outcome is not None:
            outcome["reason"] = reason

    xg, yg, zg, rxg, ryg, rzg = grasp6d
    xp, yp, zp, rxp, ryp, rzp = pre6d

    print(f"[Grasp] pregrasp  xyz=({xp:+.3f},{yp:+.3f},{zp:+.3f})  rpy=({rxp:+.3f},{ryp:+.3f},{rzp:+.3f})")
    print(f"[Grasp] grasp     xyz=({xg:+.3f},{yg:+.3f},{zg:+.3f})  rpy=({rxg:+.3f},{ryg:+.3f},{rzg:+.3f})")

    clearance_failure = grasp_clearance_reason(grasp6d[:3], min_base_x_m)
    if clearance_failure is not None:
        print(f"[Grasp] Skip: {clearance_failure}")
        _record(clearance_failure)
        return False

    if dry_run:
        print("[Grasp] dry run; skip motion")
        _record("dry run; no motion attempted")
        return False

    if open_first:
        print("[Grasp] Open gripper")
        robot.open_gripper()

    # The pregrasp pose is diagnostic only; the tested motion goes directly to grasp.
    print("[Grasp] Move to grasp")
    if not robot.move_to_pose(xg, yg, zg, rxg, ryg, rzg, duration=move_duration_s):
        print("[Grasp] Grasp unreachable")
        _record(
            f"grasp pose unreachable: xyz=({xg:+.3f},{yg:+.3f},{zg:+.3f}) "
            f"rpy=({rxg:+.3f},{ryg:+.3f},{rzg:+.3f})"
        )
        return False

    print("[Grasp] Closing")
    ok = robot.grasp()
    print("[Grasp] Holding object" if ok else "[Grasp] Empty grasp")
    _record("holding object" if ok else "jaws closed empty; object missed or too thin")

    # Hold the object during retraction; the mission decides where to release it.
    print("[Grasp] Return to arm zero")
    if not robot.move_park():
        raise RuntimeError("Arm not parked after grasp; cannot proceed to drop or stand")
    return ok
