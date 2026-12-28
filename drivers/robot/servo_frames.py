"""Map TRON2 separate-arm ServoP packets to and from the arm's base frame."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from . import kinematics as kin

Pose = tuple[np.ndarray, np.ndarray]


def configured_protocol(cfg: dict[str, Any]) -> str:
    if "servo_pose_protocol" not in cfg:
        # Old configurations deliberately supported a raw pass-through switch.
        offset = cfg.get("apply_prepare_offset", True)
        if not isinstance(offset, bool):
            raise ValueError("robot.tron2.apply_prepare_offset must be boolean")
        return "prepare" if offset else "raw"
    if "apply_prepare_offset" in cfg:
        raise ValueError("Remove apply_prepare_offset when setting robot.tron2.servo_pose_protocol")
    protocol = str(cfg["servo_pose_protocol"]).strip().lower()
    if protocol not in ("prepare", "mixed", "base_link"):
        raise ValueError("robot.tron2.servo_pose_protocol must be prepare, mixed or base_link")
    return protocol


def checked_pose(position: Any, quaternion: Any) -> Pose:
    p = np.asarray(position, dtype=float)
    q = np.asarray(quaternion, dtype=float)
    if p.shape != (3,) or q.shape != (4,) or not np.isfinite(p).all():
        raise ValueError("Expected finite XYZ and a wxyz quaternion")
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm < 1e-8:
        raise ValueError("Invalid wxyz quaternion")
    return p, q / norm


@dataclass(frozen=True)
class ServoFrames:
    protocol: str
    mount: np.ndarray
    prepare: Pose | None

    @classmethod
    def resolve(cls, protocol: str, mounts: Any, chassis: str | None, prepare: Pose | None) -> ServoFrames:
        mount = np.zeros(3)
        if protocol in ("base_link", "mixed"):
            if not isinstance(mounts, dict) or chassis not in mounts:
                raise ValueError(f"Missing robot.tron2.arm_mount_xyz for chassis {chassis}")
            mount = np.asarray(mounts[chassis], dtype=float)
            if mount.shape != (3,) or not np.isfinite(mount).all():
                raise ValueError(f"robot.tron2.arm_mount_xyz.{chassis} must contain three finite metres")
        if protocol in ("prepare", "mixed"):
            if prepare is None:
                raise ValueError(f"ServoP protocol {protocol} requires robot.tron2.prepare_ee_pose")
            prepare = checked_pose(*prepare)
        else:
            prepare = None
        return cls(protocol, mount, prepare)

    def from_feedback(self, p: np.ndarray, q: np.ndarray) -> Pose:
        if self.protocol == "prepare":
            assert self.prepare is not None
            p0, q0 = self.prepare
            # The legacy translation is along the arm base axes, not the TCP axes.
            return p0 + p, kin.quat_mul(q0, q)
        return p - self.mount, q

    def to_servop(self, target: np.ndarray) -> list[float]:
        p, q = checked_pose(target[:3], target[3:])
        if self.prepare is not None:  # Both legacy and mixed controllers take offsets.
            p0, q0 = self.prepare
            p, q = p - p0, kin.quat_mul(kin.quat_conj(q0), q)
        else:
            p = p + self.mount
        return np.concatenate((p, q)).tolist()
