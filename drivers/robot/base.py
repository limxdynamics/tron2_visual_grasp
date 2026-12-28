"""Shared robot arm interface.

RobotDriver:
  start() / end(): connect and enable, or park and release the arm.
  move_to_pose(): blocking Cartesian TCP move; False when the target is unreachable.
  get_tcp_pose(): current TCP pose as a 4x4 matrix (T_tcp2base).
  set_gripper() / open_gripper() / grasp() / release_gripper(): jaw control.

Units are meters and radians everywhere; orientations are intrinsic ZYX
(roll, pitch, yaw), matching utils.transforms.pose6d_to_mat4.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any, Optional

import numpy as np


class RobotDriver(ABC):
    """Minimal arm and gripper contract used by the vision grasping scripts."""

    MAX_DISTANCE_M: float = 0.09

    # Lifecycle

    @abstractmethod
    def start(self, *, read_only: bool = False, require_posture: bool = False) -> None:
        """Connect, resolving the body posture capability before enabling pickup motion."""

    @abstractmethod
    def end(self, park: bool = True) -> None:
        """Park the arm if possible and release the connection. Safe to call twice.

        Set park=False when the caller only borrowed the connection and must not
        move the arm.
        """

    @property
    @abstractmethod
    def is_running(self) -> bool:
        """True once start() succeeded and end() has not run."""

    # Motion

    @abstractmethod
    def move_to_pose(
        self,
        x: float,
        y: float,
        z: float,
        roll: float,
        pitch: float,
        yaw: float,
        duration: float = 2.0,
    ) -> bool:
        """Move the TCP to a base-frame pose and block until it arrives.

        Args:
            x, y, z: target translation in meters.
            roll, pitch, yaw: intrinsic ZYX Euler angles in radians.
            duration: expected motion time in seconds, used to size the wait.

        Returns:
            True when the target is reached; False when it is unreachable or times out.
        """

    @abstractmethod
    def get_tcp_pose(self) -> np.ndarray:
        """Return T_tcp2base in the arm base frame, not the chassis or world frame."""

    @property
    @abstractmethod
    def tcp_pose_api_available(self) -> bool:
        """False when a read-only session reports the FK flange instead of the TCP."""

    @abstractmethod
    def get_joint_positions(self) -> np.ndarray | None:
        """Request measured joint angles in radians."""

    @abstractmethod
    def move_joints(self, q_target: Any, duration: float = 0.0) -> bool:
        """Move the arm to the target joint angles in radians."""

    @abstractmethod
    def move_ready(self, ready_cfg: dict[str, Any]) -> bool:
        """Move to the configured observation pose."""

    def servo_pose(
        self,
        x: float,
        y: float,
        z: float,
        roll: float,
        pitch: float,
        yaw: float,
        max_speed_m_s: float = 0.2,
        max_rot_speed_rad_s: float = 1.0,
    ) -> None:
        """Set a streamed TCP goal without blocking; the driver slews toward it at the
        given speeds. Call stop_servo() when done."""
        raise NotImplementedError(f"{type(self).__name__} does not support streamed servoing")

    def stop_servo(self) -> None:
        """End a servo_pose() stream and hold the current pose."""
        raise NotImplementedError(f"{type(self).__name__} does not support streamed servoing")

    def move_park(self) -> bool:
        """Fold the arm to its stowed pose before the body moves or shuts down.

        False means the driver has no stowed pose configured, so the caller can
        tell "folded" apart from "left exactly where it was".
        """
        return False

    # Mobile base and body posture, used by whole-body task pipelines

    def set_base_twist(self, x: float, y: float, yaw: float) -> None:
        """Command mobile-base forward, lateral, and yaw velocities."""
        raise NotImplementedError(f"{type(self).__name__} does not support mobile-base control")

    @property
    def chassis_type(self) -> str:
        """Resolved chassis identity for cross-checking the navigation profile."""
        raise NotImplementedError(f"{type(self).__name__} does not report a chassis type")

    @property
    def uses_kneel_posture(self) -> bool:
        """Whether the body kneels in one action rather than stepping its height."""
        raise NotImplementedError(f"{type(self).__name__} does not support crouching")

    def kneel(self) -> None:
        """Request the kneeling posture and wait for acceptance."""
        raise NotImplementedError(f"{type(self).__name__} does not support kneeling")

    def stand(self) -> None:
        """Request standing from a kneel and wait for acceptance."""
        raise NotImplementedError(f"{type(self).__name__} does not support standing from a kneel")

    def adjust_base_height(self, direction: int) -> None:
        """Move the body one height increment: -1 down, +1 up."""
        raise NotImplementedError(f"{type(self).__name__} does not support body-height control")

    def set_body_pitch(self, pitch: float) -> None:
        """Set the body pitch in radians."""
        raise NotImplementedError(f"{type(self).__name__} does not support body-pitch control")

    def reset_body_pitch(self) -> None:
        """Level the body again."""
        raise NotImplementedError(f"{type(self).__name__} does not support body-pitch control")

    # Gripper

    @abstractmethod
    def set_gripper(self, distance_m: float, force: Optional[float] = None) -> None:
        """Command a jaw opening in meters without waiting for it to settle."""

    @abstractmethod
    def open_gripper(self, distance_m: Optional[float] = None, timeout: float = 3.0) -> None:
        """Open the jaws to a distance in meters and wait for them to settle."""

    @abstractmethod
    def grasp(self, force: Optional[float] = None, timeout: float = 5.0) -> bool:
        """Close the jaws with force control.

        Returns:
            True when the jaws stopped on an object; False on an empty grasp.
        """

    @abstractmethod
    def release_gripper(self, timeout: float = 4.0) -> None:
        """Open the jaws to drop the payload and return them to rest."""

    def is_holding_object(self) -> Optional[bool]:
        """Read the jaws now: True holding, False empty, None when it cannot be measured."""
        return None
