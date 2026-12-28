"""Pair the arm-ready and crouch sequence with its mandatory recovery."""

from __future__ import annotations

import math
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass
from typing import Any, Callable, Iterator

from drivers.camera import CameraDriver
from drivers.robot import RobotDriver
from web.common import Console
from .preview import preview_pump


@dataclass(frozen=True)
class _KneelTiming:
    kneel_dwell_s: float = 6.0
    pitch_reset_dwell_s: float = 1.0
    body_pitch_rad: float = 0.49
    pitch_dwell_s: float = 3.0
    stand_dwell_s: float = 2.0

    def __post_init__(self) -> None:
        for name, value in vars(self).items():
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f"mission.posture.wf.{name} must be non-negative and finite")
        if self.body_pitch_rad > 0.5:
            raise ValueError("mission.posture.wf.body_pitch_rad must be in [0, 0.5]")


def _kneel(robot: RobotDriver, timing: _KneelTiming, ready_cfg: dict[str, Any],
           should_abort: Callable[[], bool]) -> bool:
    # Acceptance is not completion. Finish each dwell even if a stop was requested.
    print("[Posture] Kneel")
    robot.kneel()
    time.sleep(timing.kneel_dwell_s)
    if should_abort():
        return False
    # Standing levels a WF chassis but leaves the previous relative pitch setpoint.
    robot.reset_body_pitch()
    time.sleep(timing.pitch_reset_dwell_s)
    if should_abort():
        return False
    robot.set_body_pitch(timing.body_pitch_rad)
    time.sleep(timing.pitch_dwell_s)
    if should_abort():
        return False
    if not robot.move_ready(ready_cfg):
        raise RuntimeError("Unable to reach the observe pose")
    return not should_abort()


def _park_before_standing(robot: RobotDriver) -> None:
    if not robot.move_park():
        raise RuntimeError("Arm not parked; cannot start standing or the next cycle")


def _start_ready_move(robot: RobotDriver, ready_cfg: dict[str, Any]) -> Callable[[], bool]:
    """Move the arm to the observe (pre-grasp) pose in the background while the body squats.

    The returned call waits for the move and reports whether it arrived.
    """
    result: list[bool] = []

    def run() -> None:
        try:
            result.append(bool(robot.move_ready(ready_cfg)))
        except Exception as exc:
            print(f"[Posture] Observe pose move failed: {exc}")

    thread = threading.Thread(target=run, name="arm-ready", daemon=True)
    thread.start()

    def wait() -> bool:
        thread.join()
        return result == [True]

    return wait


def _undo_height_steps(
    robot: RobotDriver,
    completed_steps: int,
    pitch_changed: bool,
    stand_dwell_s: float,
    pitch_reset_dwell_s: float,
) -> None:
    """Restore exactly the SF steps taken, including an interrupted descent."""
    _park_before_standing(robot)
    if pitch_changed and not completed_steps:
        print("[Posture] Restore body pitch")
        robot.reset_body_pitch()
        time.sleep(pitch_reset_dwell_s)
    for step in range(completed_steps):
        print(f"[Posture] Stand {step + 1}/{completed_steps}")
        robot.adjust_base_height(1)
        time.sleep(stand_dwell_s)


@contextmanager
def crouched(
    robot: RobotDriver | None,
    posture: dict[str, Any],
    ready_cfg: dict[str, Any],
    *,
    should_abort: Callable[[], bool],
    camera: CameraDriver | None = None,
    web: Console | None = None,
) -> Iterator[bool]:
    """Yield whether pickup can start; retain the selected posture through recovery."""
    if should_abort():
        yield False
        return
    if robot is None:
        yield True
        return

    if robot.uses_kneel_posture:
        timing = _KneelTiming(**(posture.get("wf") or {}))
        try:
            with preview_pump(camera, web, "watch"):
                ready = _kneel(robot, timing, ready_cfg, should_abort)
            yield ready and not should_abort()
        finally:
            # A missing acknowledgement does not mean the robot stayed upright.
            _park_before_standing(robot)
            print("[Posture] Stand")
            robot.stand()
            time.sleep(timing.stand_dwell_s)
        return

    steps = int(posture.get("squat_steps", 6))
    squat_dwell = float(posture.get("squat_dwell_s", 0.45))
    pitch = float(posture.get("body_pitch_rad", 0.5))
    pitch_delay = float(posture.get("pitch_delay_s", 0.0))
    pitch_dwell = float(posture.get("pitch_dwell_s", 0.0))
    stand_dwell = float(posture.get("stand_dwell_s", 0.45))
    reset_dwell = float(posture.get("pitch_reset_dwell_s", posture.get("pitch_dwell_s", 2.0)))
    completed = 0
    pitched = False
    wait_ready = None
    try:
        with preview_pump(camera, web, "watch"):
            wait_ready = _start_ready_move(robot, ready_cfg)
            try:
                for step in range(steps):
                    if should_abort():
                        break
                    print(f"[Posture] Squat {step + 1}/{steps}")
                    robot.adjust_base_height(-1)
                    completed += 1
                    time.sleep(squat_dwell)
                else:
                    if pitch_delay:
                        time.sleep(pitch_delay)
                    if not should_abort():
                        print(f"[Posture] Body pitch {pitch:.2f} rad after {pitch_delay:.2f} s")
                        robot.set_body_pitch(pitch)
                        pitched = True
                        if pitch_dwell:
                            time.sleep(pitch_dwell)
            finally:
                arm_ready = wait_ready()
            if not arm_ready:
                raise RuntimeError("Unable to reach the observe pose")
        yield pitched and not should_abort()
    finally:
        if wait_ready is not None:
            _undo_height_steps(robot, completed, pitched, stand_dwell, reset_dwell)
