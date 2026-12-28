"""TRON2 arm observations: controller TCP pose or joint-state FK, never a mix."""

from __future__ import annotations

import threading
from typing import Any, Callable

import numpy as np

from .kinematics import rpy_to_quat
from .servo_frames import Pose, ServoFrames, checked_pose


class ArmFeedback:
    def __init__(self, send: Callable[[str], None], timeout_s: float, arm_model: str) -> None:
        self._send = send
        self._timeout_s = timeout_s
        self._arm_model = arm_model
        self._fk_robot: Any = None
        self._fk_notice_printed = False
        self._fk_warning_printed = False
        self._pose_ready = threading.Event()
        self._joints_ready = threading.Event()
        self.reset()

    def reset(self, *, allow_fk: bool = False) -> None:
        """A new connection must not inherit a stale TCP or a previous FK fallback."""
        self._pose_ready.clear()
        self._joints_ready.clear()
        self._joints: np.ndarray | None = None
        self.pose: Pose | None = None
        self.raw_pose: Pose | None = None
        self.error: str | None = None
        self._allow_fk = allow_fk
        self.using_fk = False

    def request(self) -> None:
        self._send("request_get_yg_arm_state" if self.using_fk else "request_get_yg_arm_pose")

    def on_pose(self, data: dict[str, Any], frames: ServoFrames) -> None:
        if self.using_fk:
            return  # A delayed TCP response must not replace an absolute flange pose.
        if isinstance(data, dict) and data.get("result") == "success":
            try:
                self.raw_pose = checked_pose(data.get("position"), data.get("quat"))
                self.pose = frames.from_feedback(*self.raw_pose)
                self.error = None
            except (ValueError, TypeError, OverflowError) as exc:
                self.error = f"invalid arm pose: {exc}"
        else:
            self.error = (str(data.get("result", "arm pose unavailable"))
                          if isinstance(data, dict) else "invalid arm pose reply")
            # Signaling's cache is empty until the controller publishes its first frame.
            if self.error == "fail_no_data" and self.pose is None:
                return
        if self.error is not None:
            self.pose = self.raw_pose = None
        self._pose_ready.set()

    def on_joints(self, data: dict[str, Any]) -> None:
        q = data.get("q")
        if data.get("result") == "success" and q and len(q) == 6:
            self._joints = np.asarray(q, float)
            if self.using_fk:
                pose = self.forward_kinematics(self._joints)
                if pose is not None:
                    self.pose = pose
                    self.error = None
        else:
            self._joints = None
            if self.using_fk:
                self.error = data.get("result", "arm state unavailable")
        if self.using_fk:
            self._pose_ready.set()
        self._joints_ready.set()

    def wait_pose(self) -> Pose | None:
        self._pose_ready.clear()
        if not self.using_fk:
            if self._pose_ready.wait(self._timeout_s) and self.error is None:
                return self.pose
            if not self._allow_fk or self.error != "fail_no_data":
                return None
            self.using_fk = True
        self._pose_ready.clear()
        try:
            self.request()
        except Exception as exc:
            self.error = f"arm state request failed: {exc}"
            return None
        return self.pose if self._pose_ready.wait(self._timeout_s) and self.error is None else None

    def wait_joints(self) -> np.ndarray | None:
        self._joints_ready.clear()
        try:
            self._send("request_get_yg_arm_state")
        except Exception as exc:
            print(f"[Tron2Driver] Joint feedback request failed: {exc}")
            return None
        if not self._joints_ready.wait(self._timeout_s):
            return None
        return self._joints

    def forward_kinematics(self, q: np.ndarray, *, preparing: bool = False) -> Pose | None:
        """Use the onboard arm model for math only, without connecting another driver."""
        try:
            if self._fk_robot is None:
                from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config

                cfg = create_agx_arm_config(
                    robot=getattr(ArmModel, self._arm_model),
                    firmeware_version=PiperFW.DEFAULT,  # spelling in the SDK
                    channel="can0",
                )
                self._fk_robot = AgxArmFactory.create_arm(cfg)
            flange = np.asarray(self._fk_robot.fk(q.tolist()), float).reshape(-1)
            if flange.size != 6 or not np.isfinite(flange).all():
                raise ValueError("joint-state FK returned an invalid pose")
        except Exception as exc:
            error = f"joint-state FK failed: {exc}"
            if not preparing:
                self.error = error
            if not self._fk_warning_printed:
                print(f"[Tron2Driver] {error}")
                self._fk_warning_printed = True
            return None
        if not preparing and not self._fk_notice_printed:
            print("[Tron2Driver] request_get_yg_arm_pose unavailable; "
                  f"using request_get_yg_arm_state + {self._arm_model} FK")
            self._fk_notice_printed = True
        return flange[:3], rpy_to_quat(*flange[3:])
