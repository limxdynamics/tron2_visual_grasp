"""TRON2 joint limits and quaternion math. Quaternion order is w, x, y, z."""

from __future__ import annotations

import math
from typing import Any, Optional

import numpy as np


# Joint-space (request_yg_servoj) motion, mirroring the reference pregrasp_pose.py.
JOINT_TOL_RAD = math.radians(3.0)
JOINT_SETTLE_RAD = math.radians(0.5)

# piper_x travel, from pyAgxArm ROBOT_JOINT_JOINT_LIMIT_PRESET_RAD. Feedback can
# read a hair past these, so a pose recorded off the real arm is not necessarily
# a pose the arm will accept back.
_JOINT_LIMITS_RAD = (
    (-2.617994, 2.617994),
    (0.0, 3.141593),
    (-2.967060, 0.0),
    (-1.553344, 1.553344),
    (-1.553344, 1.553344),
    (-3.141593, 3.141593),
)

def rpy_to_quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Intrinsic ZYX euler angles to a wxyz quaternion."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    q = np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ], float)
    return q / (np.linalg.norm(q) + 1e-12)


def joint_gap_text(measured: Optional[np.ndarray], goal: np.ndarray) -> str:
    """Per-joint shortfall, so a stall points at the joint that stopped."""
    if measured is None:
        return ""
    gaps = [
        f"j{i + 1} {math.degrees(measured[i]):+.1f} vs {math.degrees(goal[i]):+.1f}"
        for i in range(6)
        if abs(measured[i] - goal[i]) > JOINT_TOL_RAD
    ]
    return f" ({'; '.join(gaps)})" if gaps else ""


def clamp_joints(q: np.ndarray) -> np.ndarray:
    """Hold a joint target inside the arm's travel, warning about what moved.

    The controller will not honour a target it cannot reach, so an out-of-range
    waypoint reads back as "unreachable" even when only one joint is a degree
    past its stop.
    """
    lo = np.array([limit[0] for limit in _JOINT_LIMITS_RAD])
    hi = np.array([limit[1] for limit in _JOINT_LIMITS_RAD])
    clamped = np.clip(q, lo, hi)
    off = np.flatnonzero(np.abs(clamped - q) > 1e-9)
    if off.size:
        detail = ", ".join(
            f"j{int(i) + 1} {math.degrees(q[i]):+.2f}->{math.degrees(clamped[i]):+.2f}deg"
            for i in off
        )
        print(f"[Tron2Driver] Joint target outside travel, clamped: {detail}")
    return clamped


def quat_to_mat3(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q / (np.linalg.norm(q) + 1e-12)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product of two wxyz quaternions (a then b, i.e. a * b)."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], float)


def quat_conj(q: np.ndarray) -> np.ndarray:
    """Conjugate (== inverse for a unit quaternion) of a wxyz quaternion."""
    return np.array([q[0], -q[1], -q[2], -q[3]], float)


def quat_angle(qa: np.ndarray, qb: np.ndarray) -> float:
    d = abs(float(np.dot(qa, qb)) / ((np.linalg.norm(qa) * np.linalg.norm(qb)) + 1e-12))
    return 2.0 * math.acos(min(1.0, d))


def slerp(qa: np.ndarray, qb: np.ndarray, t: float) -> np.ndarray:
    qa = qa / (np.linalg.norm(qa) + 1e-12)
    qb = qb / (np.linalg.norm(qb) + 1e-12)
    dot = float(np.dot(qa, qb))
    if dot < 0.0:
        qb, dot = -qb, -dot
    if dot > 0.9995:
        return (qa + t * (qb - qa)) / (np.linalg.norm(qa + t * (qb - qa)) + 1e-12)
    theta = math.acos(min(1.0, dot))
    s = math.sin(theta)
    return (math.sin((1 - t) * theta) / s) * qa + (math.sin(t * theta) / s) * qb


def parse_prepare_ee_pose(value: Any) -> Optional[tuple[np.ndarray, np.ndarray]]:
    """Parse an explicit prepare_ee_pose config value into (position, wxyz quat)."""
    if value is None:
        return None
    arr = np.asarray(value, float).reshape(-1)
    if arr.size == 7:
        q = arr[3:]
        return arr[:3].copy(), q / (np.linalg.norm(q) + 1e-12)
    if arr.size == 6:
        return arr[:3].copy(), rpy_to_quat(*arr[3:])
    raise ValueError(
        "robot.tron2.prepare_ee_pose must be [x,y,z,qw,qx,qy,qz] or "
        "[x,y,z,roll,pitch,yaw]"
    )
