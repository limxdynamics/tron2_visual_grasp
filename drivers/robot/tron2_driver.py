"""TRON2 arm driver over the upper-layer WebSocket JSON protocol.

Only the documented request/response pairs are used:
  request_yg_get_control_mode  require separate mode; WBT shares the topics but uses world
  request_yg_servop        streaming ee_link target, data.pos = [x,y,z,qw,qx,qy,qz]
  request_yg_servoj        streaming joint target, data.q = six joint angles
  request_get_yg_arm_pose  data.position = [x,y,z], data.quat = [w,x,y,z]
  request_get_yg_arm_state data.q = six encoder joint angles, for joint moves and FK fallback
  request_set_yg_claw_cmd  data.position (normalised opening), data.max_effort
  request_get_yg_claw_state data.position (jaw opening in metres), data.max_effort
  request_base_height       SF step down/up, data.direction = -1 | +1
  request_wf_stand_kneel    WF posture, data.action = kneel | stand
  request_adjust_head_pitch body pitch
  request_twist            base velocity, data = {x, y, z(yaw)}

piperx_servo behind this protocol is a streaming controller, not a task API: it
has no command id, no accept response and no completion event. Two consequences
shape this driver:

  * The stream must never pause for longer than the controller command_timeout
    (0.2 s) or the arm latches a hold, so a publisher thread keeps resending the
    current target.
  * Unreachable targets are not rejected. The arm stretches toward them and
    stalls against a joint limit while the controller still reports success, so
    every streamed Cartesian target is clamped to a small lead over the measured pose and
    arrival is judged from feedback plus a stall check.
"""

from __future__ import annotations

import json
import math
import threading
import time
import uuid
from typing import Any, Optional

import numpy as np

from . import kinematics as kin
from .base import RobotDriver
from .chassis import ROBOT_TYPES, MatchedRequest, chassis_from_accid
from .feedback import ArmFeedback
from .servo_frames import ServoFrames, configured_protocol


# Controller-side command_timeout is 0.2 s; keep at least 2x timing margin.
_CMD_TIMEOUT_S = 0.2

# Upstream target constraint, mirroring piperx_twist max_lead_pos / max_lead_rot.
_MAX_LEAD_POS_M = 0.05
_MAX_LEAD_ROT_RAD = 0.3

# Arrival test, taken from the controller's own unreachable_pos_tol /
# unreachable_rot_tol. Its soft gains (kp=20) plus the output low-pass leave a
# steady-state error of roughly a centimetre, so a tighter test never passes.
_POS_TOL_M = 0.02
_ROT_TOL_RAD = 0.2

# Feedback movement below this counts as settled.
_SETTLE_POS_M = 0.0015
_SETTLE_ROT_RAD = 0.008
_SETTLE_SAMPLES = 6

# Look-down "observe" joints (piper_x). Joints=0 aims the wrist camera straight
# forward (flange +Z ~ [1,0,0]), so table objects land far ahead where a
# straight-down grasp exceeds the j4/j5 (+/-89 deg) wrist limits and the arm
# stalls at a side angle. This pose (from the reference pregrasp_pose.py
# PREGRASP_JOINTS) tilts the camera ~45 deg down so top-down grasps stay reachable.
# j4 kept just inside the 1.5533 rad (89 deg) wrist limit (reference uses 1.573).
_LOOKDOWN_JOINTS = (-0.046, 1.238, -1.931, 1.530, -0.023, 0.046)

_DEFAULTS = {
    "robot_ip": "10.192.1.2",
    "port": 5000,
    "accid": None,
    "stream_hz": 100.0,
    "feedback_hz": 30.0,
    "connect_timeout_s": 10.0,
    "feedback_timeout_s": 2.0,
    "posture_timeout_s": 30.0,
    "arm_reacquire_timeout_s": 15.0,
    "motion_timeout_extra_s": 4.0,
    "speed_percent": 50,
    "joint_speed_rad_s": 0.9,
    "observe_joints": list(_LOOKDOWN_JOINTS),
    "park_joints": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
}

_CLAW_DEFAULTS = {
    "max_distance_m": 0.09,
    "scale": 1.0,
    "invert": False,
    "default_effort": 10.0,
    "max_effort": 10.0,
    "grasp_min_width_m": 0.02,
    "settle_s": 1.0,
    "state_request": "request_get_yg_claw_state",
}


class Tron2Driver(RobotDriver):
    """PiperX arm reached through the TRON2 upper-layer WebSocket API."""

    def __init__(self, robot_cfg: Optional[dict[str, Any]] = None, *, chassis: str = "auto") -> None:
        robot_cfg = robot_cfg or {}
        cfg = {**_DEFAULTS, **(robot_cfg.get("tron2") or {})}
        ccfg = {**_CLAW_DEFAULTS, **((robot_cfg.get("gripper") or {}).get("tron2") or {})}

        self._url = f"ws://{cfg['robot_ip']}:{int(cfg['port'])}"
        self._configured_accid = cfg["accid"] or None
        self._accid = self._configured_accid
        self._chassis = chassis.strip().upper()
        if self._chassis not in ("AUTO", *ROBOT_TYPES):
            raise ValueError("navigation.ros2.robot_type must be auto, WF or SF")
        self._stand_kneel = MatchedRequest("request_wf_stand_kneel", float(cfg["posture_timeout_s"]))
        self._arm_reacquire_timeout_s = float(cfg["arm_reacquire_timeout_s"])
        if not math.isfinite(self._arm_reacquire_timeout_s) or self._arm_reacquire_timeout_s < 0:
            raise ValueError("robot.tron2.arm_reacquire_timeout_s must be non-negative and finite")
        self._after_wf_stand = False
        self._joint_rejected = threading.Event()
        self._pickup_accid: str | None = None
        self._stream_dt = 1.0 / max(float(cfg["stream_hz"]), 1.0)
        self._feedback_dt = 1.0 / max(float(cfg["feedback_hz"]), 1.0)
        self._connect_timeout_s = float(cfg["connect_timeout_s"])
        self._feedback_timeout_s = float(cfg["feedback_timeout_s"])
        self._control_mode = MatchedRequest("request_yg_get_control_mode", self._feedback_timeout_s)
        self._motion_timeout_extra_s = float(cfg["motion_timeout_extra_s"])
        # speed_percent scales every move duration: 50% -> twice as long -> half speed.
        self._speed_scale = 100.0 / float(np.clip(int(cfg["speed_percent"]), 1, 100))
        self._joint_speed_rad_s = float(cfg["joint_speed_rad_s"])
        if self._joint_speed_rad_s <= 0.0:
            raise ValueError("robot.tron2.joint_speed_rad_s must be positive")
        self._cartesian_limit = float(cfg.get("max_cartesian_velocity", 0.0))
        if not math.isfinite(self._cartesian_limit) or self._cartesian_limit < 0:
            raise ValueError("robot.tron2.max_cartesian_velocity must be non-negative and finite")
        self._observe_joints = np.asarray(cfg["observe_joints"], float).reshape(6)
        self._park_joints = np.asarray(cfg["park_joints"], float).reshape(6)
        arm_model = str(cfg.get("arm_model") or "piper_x").upper()
        self._feedback = ArmFeedback(self._send, self._feedback_timeout_s, arm_model)
        self._protocol = configured_protocol(cfg)
        self._mounts = cfg.get("arm_mount_xyz")
        self._prepare_cfg = cfg.get("prepare_ee_pose")
        self._prepare_joints = cfg.get("prepare_joints")
        self._frames: ServoFrames | None = None
        if self._stream_dt > _CMD_TIMEOUT_S / 2.0:
            raise ValueError(
                f"robot.tron2.stream_hz must be at least {2.0 / _CMD_TIMEOUT_S:.0f} Hz "
                "to stay inside the controller command timeout"
            )

        self.MAX_DISTANCE_M = float(ccfg["max_distance_m"])
        self._claw_scale = float(ccfg["scale"])
        self._claw_invert = bool(ccfg["invert"])
        self._default_effort = float(ccfg["default_effort"])
        self._max_effort = float(ccfg["max_effort"])
        self._grasp_min_width_m = float(ccfg["grasp_min_width_m"])
        self._claw_settle_s = float(ccfg["settle_s"])
        self._claw_state_request = str(ccfg["state_request"])
        self._claw_state_response = self._claw_state_request.replace("request_", "response_", 1)
        self._claw_position: Optional[float] = None
        self._claw_evt = threading.Event()

        self._ws: Any = None
        self._connected = threading.Event()
        self._running = False
        self._read_only = False
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._target: Optional[np.ndarray] = None
        self._target_is_joint = False
        self._servo_goal: Optional[np.ndarray] = None
        self._servo_speed = (0.2, 1.0)
        self._pitch_result: Optional[str] = None
        self._pitch_evt = threading.Event()
        self._threads: list[threading.Thread] = []

    # Lifecycle

    def start(self, *, read_only: bool = False, require_posture: bool = False) -> None:
        if self._running:
            if self._read_only != read_only:
                raise RuntimeError("Stop the driver before changing the connection mode")
            if require_posture:
                print(f"[Tron2Driver] Pickup chassis: {self.chassis_type}")
            return
        try:
            import websocket
        except ImportError as e:
            raise RuntimeError(
                f"websocket-client is not installed: {e}\n  pip install websocket-client"
            ) from e

        self._read_only = read_only
        self._accid = self._configured_accid
        self._frames = None
        self._feedback.reset(allow_fk=read_only)
        self._stop.clear()
        self._connected.clear()
        self._ws = websocket.WebSocketApp(
            self._url, on_open=self._on_open, on_message=self._on_message, on_close=self._on_close
        )
        started = False
        try:
            self._open_streams(require_posture)
            started = True
        finally:
            if not started:
                self.end(park=False)

    def _open_streams(self, require_posture: bool) -> None:
        self._spawn(self._ws.run_forever, "ws")
        if not self._connected.wait(self._connect_timeout_s):
            raise RuntimeError(f"Cannot reach the robot at {self._url}")
        self._wait_accid()
        if require_posture:
            if self._pickup_accid is not None and self._accid != self._pickup_accid:
                raise RuntimeError("TRON2 identity changed during pickup; refusing to resume")
            print(f"[Tron2Driver] Pickup chassis: {self.chassis_type}")
            self._pickup_accid = self._accid

        self._frames = self._resolve_frames()
        mode = self._control_mode.request(self._send, {}, "TRON2 separate control mode check").get("mode")
        if mode != "separate":
            raise RuntimeError(f"Expected TRON2 separate arm control, got {mode!r}; WBT world poses are unsupported")
        print(f"[Tron2Driver] separate ServoP: {self._protocol}, "
              f"arm mount xyz={self._frames.mount.tolist()} m")
        self._spawn(self._feedback_loop, "feedback")
        pose = self._feedback.wait_pose()
        if pose is None:
            raise RuntimeError(f"TRON2 TCP feedback unavailable: {self._feedback.error or 'timeout'}")
        self._running = True
        if self._read_only:
            if self._feedback.raw_pose is not None:
                raw = np.concatenate(self._feedback.raw_pose)
                print(f"[Tron2Driver] Wire xyz,wxyz: {np.round(raw, 6).tolist()}")
            print(f"[Tron2Driver] Reading feedback only ({self._url})")
            return
        # Anchor on the measured pose so the first streamed frame does not jump.
        self._set_target(*pose)
        self._spawn(self._stream_loop, "servop")
        print(f"[Tron2Driver] Ready ({self._url}, accid={self._accid}, "
              f"stream={1.0 / self._stream_dt:.0f}Hz)")

    def end(self, park: bool = True) -> None:
        if self._ws is None:
            return
        if self._running and park and not self._read_only and not self._after_wf_stand:
            try:
                self.move_park()
            except Exception as exc:
                print(f"[Tron2Driver] Park failed: {exc}")
        # Dropping the stream is the documented way to stop: the controller
        # latches a rigid hold on the measured joints after command_timeout.
        self._stop.set()
        self._running = False
        self._after_wf_stand = False
        self._control_mode.disconnected()
        self._stand_kneel.disconnected()
        for t in self._threads:
            if t.name != "ws":
                t.join(timeout=1.0)
        try:
            self._ws.close()
        except OSError as exc:
            print(f"[Tron2Driver] WebSocket close failed: {exc}")
        self._ws = None
        self._connected.clear()
        self._threads.clear()

    @property
    def is_running(self) -> bool:
        return self._running and self._connected.is_set() and not self._stop.is_set()

    # Motion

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
        self._ensure_running()
        goal_p = np.array([float(x), float(y), float(z)])
        goal_q = kin.rpy_to_quat(float(roll), float(pitch), float(yaw))
        # Interpolation, lead limits and arrival checks share the arm base frame.
        duration = float(duration) * self._speed_scale

        start = self._feedback.wait_pose()
        if start is None:
            print("[Tron2Driver] No arm pose feedback; refusing to move")
            return False
        p0, q0 = start

        if self._cartesian_limit:
            duration = max(duration, float(np.linalg.norm(goal_p - p0)) / self._cartesian_limit)
        steps = max(math.ceil(duration / self._stream_dt), 1)
        for i in range(1, steps + 1):
            if self._stop.is_set():
                return False
            s = i / steps
            self._set_target((1.0 - s) * p0 + s * goal_p, kin.slerp(q0, goal_q, s))
            time.sleep(self._stream_dt)

        self._set_target(goal_p, goal_q)
        ok = self._wait_arrival(goal_p, goal_q, float(duration) + self._motion_timeout_extra_s)
        self._latch_hold()
        return ok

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
        self._ensure_running()
        goal_p = np.array([float(x), float(y), float(z)])
        goal_q = kin.rpy_to_quat(float(roll), float(pitch), float(yaw))
        with self._lock:
            if self._target is None or self._target_is_joint:
                if self._feedback.pose is None:
                    return
                self._target = np.concatenate(self._feedback.pose)
                self._target_is_joint = False
            speed = float(max_speed_m_s)
            if self._cartesian_limit:
                speed = min(speed, self._cartesian_limit)
            self._servo_speed = (speed, float(max_rot_speed_rad_s))
            self._servo_goal = np.concatenate([goal_p, goal_q])

    def stop_servo(self) -> None:
        self._latch_hold()

    def move_joints(self, q_target: Any, duration: float = 0.0) -> bool:
        """Only the first joint move after an accepted WF stand may reacquire the arm."""
        if not self._after_wf_stand:
            return self._move_joints_once(q_target, duration)

        self._after_wf_stand = False
        deadline = time.monotonic() + self._arm_reacquire_timeout_s
        while True:
            self._joint_rejected.clear()
            if self.is_running:
                try:
                    if self._move_joints_once(q_target, duration):
                        return True
                except (RuntimeError, ConnectionError):
                    if self.is_running:
                        raise
                if self.is_running and not self._joint_rejected.is_set():
                    return False  # Do not retry a stalled or unreachable joint target.
            if self._stop.is_set() or not self._running or time.monotonic() >= deadline:
                print("[Tron2Driver] Arm control unavailable after WF stand")
                return False
            print("[Tron2Driver] Reconnecting arm stream after WF stand")
            self.end(park=False)
            time.sleep(0.5)
            if time.monotonic() >= deadline:
                return False
            self.start(require_posture=True)
            if time.monotonic() >= deadline:
                raise RuntimeError("Timed out reacquiring arm control after WF stand")

    def _move_joints_once(self, q_target: Any, duration: float) -> bool:
        """Stream request_yg_servoj, respecting the requested duration and joint speed limit."""
        self._ensure_running()
        q_goal = kin.clamp_joints(np.asarray(q_target, float).reshape(6))
        q0 = self._feedback.wait_joints()
        if q0 is None:
            print("[Tron2Driver] No joint feedback; refusing to move")
            return False
        max_delta = float(np.max(np.abs(q_goal - q0)))
        duration = max(float(duration), max_delta / self._joint_speed_rad_s) * self._speed_scale
        steps = max(int(duration / self._stream_dt), 1)
        for i in range(1, steps + 1):
            if self._stop.is_set():
                return False
            s = i / steps
            self._set_joint_target((1.0 - s) * q0 + s * q_goal)
            time.sleep(self._stream_dt)
        self._set_joint_target(q_goal)
        ok = self._wait_joint_arrival(q_goal, duration + self._motion_timeout_extra_s)
        self._latch_hold()
        return ok

    def move_ready(self, ready_cfg: dict[str, Any]) -> bool:
        """Move to the look-down observe pose, reached via request_yg_servoj.

        Joints=0 aims the wrist camera forward, which puts table objects far
        ahead where a straight-down grasp exceeds the wrist limits and the arm
        stalls at a side angle. The observe pose tilts the camera down so
        top-down grasps stay reachable.
        """
        duration = float((ready_cfg or {}).get("duration", 3.0))
        ok = self.move_joints(self._observe_joints, duration=duration)
        if ok:
            try:
                p = self.get_tcp_pose()[:3, 3]
                print(f"[Tron2Driver] Ready at observe pose, tcp "
                      f"xyz=({p[0]:+.3f},{p[1]:+.3f},{p[2]:+.3f})")
            except Exception as exc:
                print(f"[Tron2Driver] Unable to read TCP pose at observe pose: {exc}")
        return ok

    def move_park(self) -> bool:
        """Fold the arm to the stowed joints, by default the zero pose."""
        self._ensure_running()
        q = self._feedback.wait_joints()
        if q is not None and float(np.max(np.abs(q - self._park_joints))) <= kin.JOINT_TOL_RAD:
            return True
        print("[Tron2Driver] Fold the arm to the park joints")
        return self.move_joints(self._park_joints)

    def _resolve_frames(self) -> ServoFrames:
        chassis = self.chassis_type if self._protocol in ("base_link", "mixed") else None
        prepare = None
        if self._protocol in ("prepare", "mixed"):
            prepare = kin.parse_prepare_ee_pose(self._prepare_cfg)
            if self._protocol == "prepare" and prepare is None:
                joints = self._prepare_joints
                q = self._park_joints if joints is None else np.asarray(joints, float).reshape(6)
                prepare = self._feedback.forward_kinematics(q, preparing=True)
        return ServoFrames.resolve(self._protocol, self._mounts, chassis, prepare)

    def get_joint_positions(self) -> np.ndarray | None:
        self._ensure_running(feedback_only=True)
        return self._feedback.wait_joints()

    def get_tcp_pose(self) -> np.ndarray:
        self._ensure_running(feedback_only=True)
        pose = self._feedback.wait_pose()
        if pose is None:
            raise RuntimeError("TRON2 arm pose feedback is not ready")
        p, q = pose
        T = np.eye(4)
        T[:3, :3] = kin.quat_to_mat3(q)
        T[:3, 3] = p
        return T

    @property
    def tcp_pose_api_available(self) -> bool:
        """True while get_tcp_pose() reports the controller TCP frame.

        Only a read-only session may fall back to the FK flange pose.
        """
        return not self._feedback.using_fk

    def set_base_twist(self, x: float, y: float, yaw: float) -> None:
        self._ensure_running()
        self._send("request_twist", {"x": float(x), "y": float(y), "z": float(yaw)})

    @property
    def chassis_type(self) -> str:
        detected = chassis_from_accid(self._accid)
        if self._chassis == "AUTO":
            if detected is None:
                raise RuntimeError("Unknown TRON2 chassis; check accid or set navigation.ros2.robot_type to WF or SF")
            return detected
        if detected is not None and detected != self._chassis:
            raise RuntimeError(f"TRON2 reports {detected}, but navigation.ros2.robot_type is {self._chassis}")
        return self._chassis

    @property
    def uses_kneel_posture(self) -> bool:
        return self.chassis_type == "WF"

    def kneel(self) -> None:
        self._ensure_running()
        if not self.uses_kneel_posture:
            raise RuntimeError("Step-height chassis cannot kneel")
        self._stand_kneel.request(self._send, {"action": "kneel"}, "WF kneel")

    def stand(self) -> None:
        self._ensure_running()
        if not self.uses_kneel_posture:
            raise RuntimeError("Step-height chassis cannot stand from a kneel")
        self._stand_kneel.request(self._send, {"action": "stand"}, "WF stand")
        self._after_wf_stand = True

    def adjust_base_height(self, direction: int) -> None:
        self._ensure_running()
        if self.uses_kneel_posture:
            raise RuntimeError("WF requires kneel/stand, not height steps")
        if direction not in (-1, 1):
            raise ValueError("Base height direction must be -1 or +1")
        self._send("request_base_height", {"direction": int(direction)})

    def set_body_pitch(self, pitch: float) -> None:
        self._ensure_running()
        if not 0.0 <= float(pitch) <= 0.5:
            raise ValueError("Body pitch must be between 0.0 and 0.5 radians")
        self._send_body_pitch({"pitch": float(pitch)})

    def reset_body_pitch(self) -> None:
        """Level the body. Pitch is relative, so only reset returns it to zero."""
        self._ensure_running()
        self._send_body_pitch({"reset": True})

    def _send_body_pitch(self, data: dict[str, Any]) -> None:
        self._pitch_result = None
        self._pitch_evt.clear()
        self._send("request_adjust_head_pitch", data)
        # The controller answers success even when it will not move, so report
        # the raw reply instead of assuming the body followed.
        accepted = self._pitch_evt.wait(self._feedback_timeout_s)
        if not accepted or self._pitch_result != "success":
            reason = f"rejected: {self._pitch_result}" if accepted else "got no reply"
            if self.uses_kneel_posture:
                raise RuntimeError(f"WF body pitch command {reason}")
            print(f"[Tron2Driver] Body pitch command {reason}")

    # Gripper

    def set_gripper(self, distance_m: float, force: Optional[float] = None) -> None:
        self._ensure_running()
        frac = float(np.clip(float(distance_m) / max(self.MAX_DISTANCE_M, 1e-6), 0.0, 1.0))
        if self._claw_invert:
            frac = 1.0 - frac
        self._send("request_set_yg_claw_cmd", {
            "position": frac * self._claw_scale,
            "max_effort": self._clamp_effort(force),
        })

    def open_gripper(self, distance_m: Optional[float] = None, timeout: float = 3.0) -> None:
        self.set_gripper(self.MAX_DISTANCE_M if distance_m is None else distance_m)
        time.sleep(min(self._claw_settle_s, max(0.0, timeout)))

    def grasp(self, force: Optional[float] = None, timeout: float = 5.0) -> bool:
        self.set_gripper(0.0, force=force)
        time.sleep(min(self._claw_settle_s, max(0.0, timeout)))
        # Empty grasps are caught by is_holding_object() right before the drop.
        return True

    def release_gripper(self, timeout: float = 4.0) -> None:
        self.open_gripper(timeout=min(2.0, timeout))

    def is_holding_object(self) -> Optional[bool]:
        self._ensure_running()
        self._claw_position = None
        self._claw_evt.clear()
        self._send(self._claw_state_request)
        if not self._claw_evt.wait(self._feedback_timeout_s) or self._claw_position is None:
            print("[Tron2Driver] Claw state unavailable; cannot confirm the grasp")
            return None
        # Unlike the 0..1 command, the state reply reports the jaw opening in metres.
        width = self._claw_position
        holding = width > self._grasp_min_width_m
        print(f"[Tron2Driver] Claw width={width * 1000:.0f}mm -> "
              f"{'holding' if holding else 'empty'}")
        return holding

    # Internals

    def _ensure_running(self, *, feedback_only: bool = False) -> None:
        if not self.is_running:
            raise RuntimeError("Tron2Driver is not started or its WebSocket is disconnected")
        if self._read_only and not feedback_only:
            raise RuntimeError("The TRON2 feedback connection is read-only")

    def _spawn(self, fn: Any, name: str) -> None:
        t = threading.Thread(target=fn, name=name, daemon=True)
        t.start()
        self._threads.append(t)

    def _clamp_effort(self, force: Optional[float]) -> float:
        value = self._default_effort if force is None else float(force)
        return float(np.clip(abs(value), 0.0, self._max_effort))

    # Protocol

    def _on_open(self, _ws: Any) -> None:
        if _ws is self._ws:
            self._connected.set()

    def _on_close(self, _ws: Any, code: Any, reason: Any) -> None:
        if _ws is not self._ws:
            return
        self._connected.clear()
        self._control_mode.disconnected()
        self._stand_kneel.disconnected()
        if not self._stop.is_set():
            print(f"[Tron2Driver] Action WebSocket disconnected: {code} {reason}")

    def _on_message(self, _ws: Any, message: str) -> None:
        if _ws is not self._ws:
            return
        try:
            root = json.loads(message)
        except (ValueError, TypeError):
            return
        if not isinstance(root, dict):
            return
        if self._accid is None and root.get("accid"):
            self._accid = root["accid"]
        title = root.get("title")
        data = root.get("data") or {}
        if title == self._control_mode.response_title:
            self._control_mode.reply(title, root.get("guid"), data)
        elif title == self._stand_kneel.response_title:
            self._stand_kneel.reply(title, root.get("guid"), data)
        elif title == "response_get_yg_arm_pose":
            if self._frames is not None:
                self._feedback.on_pose(data, self._frames)
                if self._running and not self._read_only and self._feedback.error is not None:
                    print(f"[Tron2Driver] Stopping arm stream: {self._feedback.error}")
                    self._stop.set()
        elif title == "response_get_yg_arm_state":
            self._feedback.on_joints(data)
        elif title == "response_yg_servoj" and data.get("result") == "fail_invalid_cmd":
            if not self._joint_rejected.is_set():
                print("[Tron2Driver] Joint command rejected: fail_invalid_cmd")
            self._joint_rejected.set()
        elif title == "notify_invalid_request":
            self._control_mode.reply(title, root.get("guid"), data)
            self._stand_kneel.reply(title, root.get("guid"), data)
            print(f"[Tron2Driver] Request rejected: {data}")
        elif title == "response_adjust_head_pitch":
            self._pitch_result = str(data.get("result", "no result"))
            self._pitch_evt.set()
        elif title == self._claw_state_response:
            pos = data.get("position")
            if data.get("result") == "success" and isinstance(pos, (int, float)):
                self._claw_position = float(pos)
            else:
                print(f"[Tron2Driver] {title} failed: {data.get('result')}")
            self._claw_evt.set()
        elif title and title.startswith("response_") \
                and str(data.get("result", "")).startswith("fail"):
            print(f"[Tron2Driver] {title} failed: {data.get('result')}")

    def _send(self, title: str, data: Optional[dict] = None, *, guid: str | None = None) -> None:
        self._ws.send(json.dumps({
            "accid": self._accid,
            "title": title,
            "timestamp": int(time.time() * 1000),
            "guid": guid or str(uuid.uuid4()),
            "data": data or {},
        }))

    def _wait_accid(self, timeout: float = 5.0) -> None:
        deadline = time.monotonic() + timeout
        while self._accid is None and time.monotonic() < deadline:
            time.sleep(0.05)
        if self._accid is None:
            print("[Tron2Driver] No notify_robot_info yet; sending with accid=None")

    # Loops

    def _feedback_loop(self) -> None:
        while not self._stop.is_set():
            try:
                self._feedback.request()
            except Exception as exc:
                print(f"[Tron2Driver] Feedback request failed: {exc}")
                return
            self._stop.wait(self._feedback_dt)

    def _stream_loop(self) -> None:
        while not self._stop.is_set():
            with self._lock:
                if self._servo_goal is not None and self._target is not None \
                        and not self._target_is_joint:
                    self._target = self._slew_toward_goal(self._target)
                is_joint = self._target_is_joint
                target = None if self._target is None else self._target.copy()
            if target is not None:
                try:
                    if is_joint:
                        self._send("request_yg_servoj",
                                   {"q": [float(v) for v in target]})
                    else:
                        if self._frames is None or self._feedback.using_fk:
                            raise RuntimeError("ServoP needs a confirmed controller TCP frame")
                        self._send("request_yg_servop", {"pos": self._frames.to_servop(self._clamp_lead(target))})
                except Exception as exc:
                    print(f"[Tron2Driver] Arm stream failed: {exc}")
                    self._connected.clear()
                    return
            self._stop.wait(self._stream_dt)

    # Target handling

    def _slew_toward_goal(self, target: np.ndarray) -> np.ndarray:
        """Advance the streamed target one stream tick toward the servo goal."""
        goal = self._servo_goal
        max_v, max_w = self._servo_speed
        p, q = target[:3], target[3:]
        dp = goal[:3] - p
        n = float(np.linalg.norm(dp))
        step = max_v * self._stream_dt
        p = goal[:3].copy() if n <= step else p + dp * (step / n)
        ang = kin.quat_angle(q, goal[3:])
        rot_step = max_w * self._stream_dt
        q = goal[3:].copy() if ang <= rot_step else kin.slerp(q, goal[3:], rot_step / ang)
        return np.concatenate([p, q])

    def _set_target(self, p: np.ndarray, q: np.ndarray) -> None:
        with self._lock:
            self._servo_goal = None
            self._target_is_joint = False
            self._target = np.concatenate([p, q / (np.linalg.norm(q) + 1e-12)])

    def _set_joint_target(self, q: np.ndarray) -> None:
        with self._lock:
            self._servo_goal = None
            self._target_is_joint = True
            self._target = np.asarray(q, float).copy()

    def _latch_hold(self) -> None:
        # Stop the stream so the controller latches a rigid hold on the measured
        # joints (its documented behaviour after command_timeout). Feeding a soft
        # servo a static setpoint forever makes it hunt and visibly shake; the
        # reference pregrasp_pose.py likewise stops ServoJ once settled.
        with self._lock:
            self._servo_goal = None
            self._target = None

    def _clamp_lead(self, target: np.ndarray) -> np.ndarray:
        """Bound the streamed target to a small lead over the measured pose."""
        measured = self._feedback.pose
        if measured is None:
            raise RuntimeError("ServoP cannot run without TCP feedback")
        p_m, q_m = measured
        p_d, q_d = target[:3], target[3:]
        dp = p_d - p_m
        n = float(np.linalg.norm(dp))
        if n > _MAX_LEAD_POS_M:
            p_d = p_m + dp * (_MAX_LEAD_POS_M / n)
        ang = kin.quat_angle(q_m, q_d)
        if ang > _MAX_LEAD_ROT_RAD:
            q_d = kin.slerp(q_m, q_d, _MAX_LEAD_ROT_RAD / ang)
        return np.concatenate([p_d, q_d])

    def _wait_joint_arrival(self, q_goal: np.ndarray, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        prev: Optional[np.ndarray] = None
        settled = 0
        err = float("nan")
        last_q: Optional[np.ndarray] = None
        while time.monotonic() < deadline and not self._stop.is_set():
            q = self._feedback.wait_joints()
            if q is not None:
                last_q = q
                err = float(np.max(np.abs(q - q_goal)))
                if err <= kin.JOINT_TOL_RAD:
                    return True
                if prev is not None and float(np.max(np.abs(q - prev))) < kin.JOINT_SETTLE_RAD:
                    settled += 1
                else:
                    settled = 0
                prev = q
                if settled >= _SETTLE_SAMPLES:
                    print(f"[Tron2Driver] Joint target unreachable: "
                          f"{math.degrees(err):.0f}deg away{kin.joint_gap_text(last_q, q_goal)}")
                    return False
            time.sleep(self._feedback_dt)
        print(f"[Tron2Driver] Joint motion timed out {math.degrees(err):.0f}deg away"
              f"{kin.joint_gap_text(last_q, q_goal)}")
        return False

    def _wait_arrival(self, goal_p: np.ndarray, goal_q: np.ndarray, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        prev: Optional[tuple[np.ndarray, np.ndarray]] = None
        settled = 0
        ep = er = float("nan")
        while time.monotonic() < deadline and not self._stop.is_set():
            pose = self._feedback.wait_pose()
            if pose is not None:
                p, q = pose
                ep = float(np.linalg.norm(goal_p - p))
                er = kin.quat_angle(q, goal_q)
                if ep <= _POS_TOL_M and er <= _ROT_TOL_RAD:
                    return True
                if prev is not None \
                        and float(np.linalg.norm(p - prev[0])) < _SETTLE_POS_M \
                        and kin.quat_angle(q, prev[1]) < _SETTLE_ROT_RAD:
                    settled += 1
                else:
                    settled = 0
                prev = (p, q)
                # An unreachable target is never rejected: the arm stalls against
                # a joint limit while the controller still reports success.
                if settled >= _SETTLE_SAMPLES:
                    print(f"[Tron2Driver] Target unreachable: settled "
                          f"{ep * 1000:.0f}mm / {math.degrees(er):.0f}deg away")
                    return False
            time.sleep(self._feedback_dt)
        print(f"[Tron2Driver] Motion timed out {ep * 1000:.0f}mm / "
              f"{math.degrees(er):.0f}deg away")
        return False
