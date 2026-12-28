"""Visual-servo control used to drive the base up to a target before grasping."""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Any, Optional

import numpy as np

from utils.targets import Target


@dataclass(frozen=True)
class ApproachControlConfig:
    target_distance_m: float = 0.45
    distance_tolerance_m: float = 0.06
    center_tolerance: float = 0.10
    center_offset: float = 0.0
    forward_gain: float = 0.4
    yaw_gain: float = 0.9
    min_forward_mps: float = 0.2
    max_forward_mps: float = 0.8
    max_yaw_rps: float = 0.3
    creep_forward_mps: float = 0.12
    search_yaw_rps: float = 0.0
    arrive_frames: int = 5
    commit_distance_m: float = 0.9
    lost_frames: int = 5
    stop_bottom_ratio: Optional[float] = None
    strict_arrival: bool = False
    bottom_tolerance_ratio: float = 0.03
    max_reverse_mps: float = 0.18
    edge_margin_px: int = 12
    # Commands below this do not move the base at all, so a correction is either
    # lifted clear of it or dropped to zero; anything in between is a lie.
    deadzone_mps: float = 0.0
    yaw_deadzone_rps: float = 0.0
    min_yaw_rps: float = 0.0
    forward_alignment_tolerance: float = 0.0
    brake_lookahead_s: float = 0.0
    settle_s: float = 0.0
    bottom_far_tolerance_ratio: Optional[float] = None
    bottom_near_tolerance_ratio: Optional[float] = None
    stop_line_restart_frames: int = 1
    forward_slowdown_enabled: bool = True
    # 2D ramp width measured from the arrival band edge; None ramps over the whole frame.
    slow_zone_ratio: Optional[float] = None
    # 2D forward PD on the bbox-bottom error to the arrival band edge (image-height
    # ratio); None keeps the ramp above. Output is floored at min_forward_mps outside
    # the band and capped by max_forward_mps / max_reverse_mps.
    forward_kp: Optional[float] = None
    forward_kd: float = 0.0
    # Low-pass time constant for the measured error rate fed to forward_kd.
    forward_kd_filter_s: float = 0.15
    # Legged gaits need ~1-1.5 s to get moving, so short on/off pulses only make the
    # legs step in place (bag analysis 2026-11-25). These keep each command running.
    yaw_start_tolerance: float = 0.0
    coast_frames: int = 0
    max_accel_mps2: float = 0.0
    max_yaw_accel_rps2: float = 0.0
    # Abort free-target approach after continuous target/frame loss; 0 disables early abort.
    lost_timeout_s: float = 0.0

    @property
    def bottom_far_tolerance(self) -> float:
        return (self.bottom_tolerance_ratio if self.bottom_far_tolerance_ratio is None
                else self.bottom_far_tolerance_ratio)

    @property
    def bottom_near_tolerance(self) -> float:
        return (self.bottom_tolerance_ratio if self.bottom_near_tolerance_ratio is None
                else self.bottom_near_tolerance_ratio)

    @classmethod
    def from_dict(cls, values: dict[str, Any]) -> "ApproachControlConfig":
        defaults = cls()
        kwargs: dict[str, Any] = {}
        for name, default in vars(defaults).items():
            if name not in values:
                continue
            value = values[name]
            if name == "forward_slowdown_enabled" and not isinstance(value, bool):
                raise ValueError("forward_slowdown_enabled must be true or false")
            if name in ("stop_bottom_ratio", "bottom_far_tolerance_ratio", "bottom_near_tolerance_ratio",
                        "slow_zone_ratio", "forward_kp"):
                kwargs[name] = None if value is None else float(value)
            elif name == "stop_line_restart_frames":
                kwargs[name] = value
            else:
                kwargs[name] = type(default)(value)
        config = cls(**kwargs)
        config.validate()
        return config

    def validate(self) -> None:
        if self.target_distance_m <= 0.0:
            raise ValueError("target_distance_m must be positive")
        if self.distance_tolerance_m <= 0.0:
            raise ValueError("distance_tolerance_m must be positive")
        if not 0.0 < self.center_tolerance <= 1.0:
            raise ValueError("center_tolerance must be in (0, 1]")
        if not -1.0 < self.center_offset < 1.0:
            raise ValueError("center_offset must be in (-1, 1)")
        if not 0.0 <= self.min_forward_mps <= self.max_forward_mps:
            raise ValueError("min_forward_mps must be between zero and max_forward_mps")
        if self.max_yaw_rps < 0.0:
            raise ValueError("max_yaw_rps cannot be negative")
        if self.yaw_deadzone_rps > self.max_yaw_rps:
            raise ValueError("yaw_deadzone_rps cannot exceed max_yaw_rps")
        if not np.isfinite(self.min_yaw_rps) or not 0.0 <= self.min_yaw_rps <= self.max_yaw_rps:
            raise ValueError("min_yaw_rps must be finite and between zero and max_yaw_rps")
        if not (
            self.forward_alignment_tolerance == 0.0
            or self.center_tolerance <= self.forward_alignment_tolerance <= 1.0
        ):
            raise ValueError("forward_alignment_tolerance must be zero or in [center_tolerance, 1]")
        if not np.isfinite(self.yaw_start_tolerance) or not 0.0 <= self.yaw_start_tolerance <= 1.0:
            raise ValueError("yaw_start_tolerance must be in [0, 1]")
        if self.coast_frames < 0:
            raise ValueError("coast_frames cannot be negative")
        if self.forward_kp is not None and (not np.isfinite(self.forward_kp) or self.forward_kp <= 0.0):
            raise ValueError("forward_kp must be positive and finite or null")
        for name in ("brake_lookahead_s", "settle_s", "max_accel_mps2", "max_yaw_accel_rps2", "lost_timeout_s",
                     "forward_kd", "forward_kd_filter_s"):
            value = getattr(self, name)
            if not np.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be nonnegative and finite")
        if self.arrive_frames < 1 or self.lost_frames < 1:
            raise ValueError("arrive_frames and lost_frames must be positive")
        if type(self.stop_line_restart_frames) is not int or self.stop_line_restart_frames < 1:
            raise ValueError("stop_line_restart_frames must be a positive integer")
        if self.stop_bottom_ratio is not None and not 0.0 < self.stop_bottom_ratio <= 1.0:
            raise ValueError("stop_bottom_ratio must be in (0, 1]")
        if not 0.0 < self.bottom_tolerance_ratio <= 1.0:
            raise ValueError("bottom_tolerance_ratio must be in (0, 1]")
        for name in ("bottom_far_tolerance_ratio", "bottom_near_tolerance_ratio"):
            value = getattr(self, name)
            if value is not None and not 0.0 <= value <= 1.0:
                raise ValueError(f"{name} must be in [0, 1] or null")
        if self.slow_zone_ratio is not None and not 0.0 < self.slow_zone_ratio <= 1.0:
            raise ValueError("slow_zone_ratio must be in (0, 1] or null")
        if not np.isfinite(self.max_reverse_mps) or self.max_reverse_mps <= 0.0:
            raise ValueError("max_reverse_mps must be positive and finite")
        if self.strict_arrival and self.deadzone_mps > min(self.max_reverse_mps, self.max_forward_mps):
            raise ValueError("strict arrival speed limits must not be below deadzone_mps")
        if self.edge_margin_px < 0:
            raise ValueError("edge_margin_px cannot be negative")


def clear_deadzone(value: float, deadzone: float) -> float:
    """Lift a non-zero command past the dead zone, leaving zero alone."""
    if value == 0.0 or deadzone <= 0.0:
        return value
    return float(np.copysign(max(abs(value), deadzone), value))


def aim_column_px(frame_width: int, config: ApproachControlConfig) -> float:
    """Image column the robot steers onto; center_offset cancels camera mounting bias."""
    return (frame_width / 2.0) * (1.0 + config.center_offset)


def horizontal_error(target: Target, frame_width: int, config: ApproachControlConfig) -> float:
    """Normalised offset of the target from the aim column; positive means right."""
    return (target.center_px[0] - aim_column_px(frame_width, config)) / (frame_width / 2.0)


def stop_line_ratio(frame_height: int, config: ApproachControlConfig) -> float:
    """Use the same edge-clamped stop line for control and display."""
    if frame_height <= config.edge_margin_px:
        raise ValueError("frame_height must exceed edge_margin_px in 2D approach mode")
    if config.stop_bottom_ratio is None:
        raise ValueError("stop_bottom_ratio is required in 2D approach mode")
    return min(
        config.stop_bottom_ratio,
        (frame_height - config.edge_margin_px) / float(frame_height),
    )


def _stop_band_side(bottom: float, line: float, config: ApproachControlConfig) -> int:
    """Forward (+1), in the inclusive band (0), or reverse (-1)."""
    if line - config.bottom_far_tolerance <= bottom <= line + config.bottom_near_tolerance:
        return 0
    return 1 if bottom < line else -1


def compute_approach_twist(
    target: Optional[Target],
    frame_width: int,
    config: ApproachControlConfig,
    frame_height: Optional[int] = None,
    gap_rate: float = 0.0,
) -> tuple[tuple[float, float, float], bool]:
    """Return ((forward, lateral, yaw), arrived) for one camera frame.

    gap_rate is d(stop line ratio - bbox bottom ratio)/dt, used only by forward_kd.
    """
    if target is None:
        yaw = float(np.clip(config.search_yaw_rps, -config.max_yaw_rps, config.max_yaw_rps))
        return (0.0, 0.0, clear_deadzone(yaw, config.yaw_deadzone_rps)), False
    if frame_width <= 0:
        raise ValueError("frame_width must be positive")

    h_error = horizontal_error(target, frame_width, config)
    # Inside the tolerance the aim is good enough; outside it the gain alone can
    # ask for a turn slower than the base will make, so it is lifted clear.
    if abs(h_error) <= config.center_tolerance:
        yaw = 0.0
    else:
        yaw = float(np.clip(-config.yaw_gain * h_error, -config.max_yaw_rps, config.max_yaw_rps))
        yaw = clear_deadzone(yaw, max(config.yaw_deadzone_rps, config.min_yaw_rps))
    if config.stop_bottom_ratio is not None:
        if frame_height is None or frame_height <= 0:
            raise ValueError("frame_height must be positive in 2D approach mode")
        effective_ratio = stop_line_ratio(frame_height, config)
        bottom_ratio = target.detection.bbox_xyxy[3] / float(frame_height)
        gap = effective_ratio - bottom_ratio
        if config.strict_arrival:
            at_stop = _stop_band_side(bottom_ratio, effective_ratio, config) == 0
        else:
            at_stop = bottom_ratio >= effective_ratio
        if at_stop or config.creep_forward_mps == 0.0:
            forward = 0.0
        elif gap > 0.0 and not config.forward_slowdown_enabled:
            forward = config.max_forward_mps
        else:
            edge = config.bottom_far_tolerance if gap > 0.0 else config.bottom_near_tolerance
            if not config.strict_arrival:
                edge = 0.0
            if config.forward_kp is not None:
                error = gap - float(np.copysign(edge, gap))
                pd = config.forward_kp * error + config.forward_kd * gap_rate
                # D may brake down to the floor but never reverses away from the band.
                speed = max(float(np.copysign(1.0, gap)) * pd, config.min_forward_mps)
            elif config.slow_zone_ratio is None:
                remaining = abs(gap) / effective_ratio
                speed = config.min_forward_mps + remaining * (
                    config.max_forward_mps - config.min_forward_mps
                )
            else:
                remaining = min(max(abs(gap) - edge, 0.0) / config.slow_zone_ratio, 1.0)
                speed = config.min_forward_mps + remaining * (
                    config.max_forward_mps - config.min_forward_mps
                )
            forward = float(np.copysign(speed, gap))
        centered = (
            abs(h_error) <= config.center_tolerance if config.strict_arrival
            else abs(h_error) < config.center_tolerance
        )
        arrived = centered and at_stop
    elif target.depth_m is None:
        forward = config.creep_forward_mps
        arrived = False
    else:
        distance_error = target.depth_m - config.target_distance_m
        if abs(distance_error) <= config.distance_tolerance_m:
            forward = 0.0
        else:
            proportional = config.forward_gain * distance_error
            forward = float(np.copysign(max(abs(proportional), config.min_forward_mps), proportional))
        if config.strict_arrival:
            arrived = (
                abs(h_error) <= config.center_tolerance
                and abs(distance_error) <= config.distance_tolerance_m
            )
        else:
            arrived = (
                abs(h_error) < config.center_tolerance
                and abs(distance_error) < config.distance_tolerance_m
            )

    forward = float(np.clip(forward, -config.max_forward_mps, config.max_forward_mps))
    forward = clear_deadzone(forward, config.deadzone_mps)
    if config.strict_arrival:
        forward = float(np.clip(
            forward, -min(config.max_reverse_mps, config.max_forward_mps), config.max_forward_mps,
        ))
    return (forward, 0.0, yaw), arrived


class ApproachController:
    """Strict-mode alignment and braking using observed image/depth motion."""

    def __init__(self, config: ApproachControlConfig) -> None:
        self._config = config
        self._settle_until = 0.0
        self._coast_command = (0.0, 0.0, 0.0)
        self._missing = 0
        self._turning = False
        self._drive_side: Optional[int] = None  # None before first sighting; 0 while stopped at the band.
        self.reset()

    def reset(self) -> None:
        """Discard motion evidence on loss without releasing a stop-line hold."""
        self._last_sample: Optional[tuple[float, float]] = None
        self._last_command = (0.0, 0.0, 0.0)
        self._aligning = False
        self._rate_sample: Optional[tuple[float, float]] = None
        self.gap_rate = 0.0
        self._restart_streak = 0

    def _allow_stop_line_motion(self, side: int) -> bool:
        if side != 0 and self._drive_side not in (None, side):
            self._drive_side = 0
            if self._restart_streak * side < 0:
                self._restart_streak = 0
            self._restart_streak += side
            if abs(self._restart_streak) < self._config.stop_line_restart_frames:
                return False
        self._drive_side = side
        self._restart_streak = 0
        return side != 0

    def _update_gap_rate(self, target: Optional[Target], frame_height: int, now: float) -> float:
        """Low-pass d(gap)/dt of the 2D bbox-bottom gap for the forward D term."""
        cfg = self._config
        if target is None or cfg.stop_bottom_ratio is None or cfg.forward_kp is None:
            return 0.0
        gap = stop_line_ratio(frame_height, cfg) - target.detection.bbox_xyxy[3] / frame_height
        if self._rate_sample is not None:
            dt = now - self._rate_sample[0]
            if dt > 0.0:
                raw = (gap - self._rate_sample[1]) / dt
                alpha = dt / (cfg.forward_kd_filter_s + dt)
                self.gap_rate += alpha * (raw - self.gap_rate)
        self._rate_sample = (now, gap)
        return self.gap_rate

    def lost(self) -> tuple[float, float, float]:
        """Command for a frame without a target: keep the last one for coast_frames, then stop."""
        coast = self._config.strict_arrival and self._missing < self._config.coast_frames
        self._missing += 1
        self.reset()
        if not coast:
            self._coast_command = (0.0, 0.0, 0.0)
            self._turning = False
        return self._coast_command

    def update(
        self,
        target: Optional[Target],
        frame_width: int,
        frame_height: int,
        *,
        now: float,
    ) -> tuple[tuple[float, float, float], bool]:
        cfg = self._config
        gap_rate = self._update_gap_rate(target, frame_height, now)
        command, arrived = compute_approach_twist(target, frame_width, cfg, frame_height, gap_rate)
        if target is None:
            coast = self.lost()
            return (coast if coast != (0.0, 0.0, 0.0) else command), False
        self._missing = 0
        if not cfg.strict_arrival:
            return command, arrived

        forward, lateral, yaw = command
        h_error = abs(horizontal_error(target, frame_width, cfg))
        if cfg.yaw_start_tolerance > 0.0:
            # Hysteresis: start turning only on a clear error, then finish the turn.
            # At the stop line any error outside center_tolerance must still be fixed.
            if (h_error > max(cfg.yaw_start_tolerance, cfg.center_tolerance)
                    or (forward == 0.0 and h_error > cfg.center_tolerance)):
                self._turning = True
            elif h_error <= cfg.center_tolerance:
                self._turning = False
            if not self._turning:
                yaw = 0.0
        if cfg.forward_alignment_tolerance > 0.0:
            if h_error > cfg.forward_alignment_tolerance:
                self._aligning = True
            elif h_error <= cfg.center_tolerance:
                self._aligning = False
            if self._aligning:
                forward = 0.0

        gap: Optional[float] = None
        tolerance = cfg.distance_tolerance_m
        if cfg.stop_bottom_ratio is not None:
            line = stop_line_ratio(frame_height, cfg)
            bottom = target.detection.bbox_xyxy[3] / frame_height
            gap = line - bottom
            tolerance = cfg.bottom_far_tolerance if gap >= 0.0 else cfg.bottom_near_tolerance
            if cfg.stop_line_restart_frames > 1 and not self._allow_stop_line_motion(
                _stop_band_side(bottom, line, cfg)
            ):
                forward = 0.0
        elif target.depth_m is not None:
            gap = target.depth_m - cfg.target_distance_m

        previous_forward = self._last_command[0]
        brake = False
        if (
            cfg.brake_lookahead_s > 0.0
            and gap is not None
            and self._last_sample is not None
            and forward * previous_forward > 0.0
            and yaw == self._last_command[2] == 0.0
        ):
            previous_time, previous_gap = self._last_sample
            dt = now - previous_time
            if dt > 0.0:
                rate = (gap - previous_gap) / dt
                # Stop before reaching the near edge of the arrival band, not
                # after crossing its centre. Prediction never counts as arrival.
                direction = float(np.sign(forward))
                brake = (
                    direction * rate < 0.0
                    and direction * (gap + rate * cfg.brake_lookahead_s) <= tolerance
                )

        if now < self._settle_until:
            forward = 0.0
        elif brake or (cfg.settle_s > 0.0 and previous_forward != 0.0
                       and forward * previous_forward <= 0.0):
            forward = 0.0
            self._settle_until = now + cfg.settle_s

        self._last_sample = None if gap is None else (now, gap)
        self._last_command = (forward, lateral, yaw)
        self._coast_command = self._last_command
        return self._last_command, arrived and now >= self._settle_until


class ArrivalTracker:
    """Confirm arrival; strict mode requires consecutive visible, aligned frames."""

    def __init__(self, config: ApproachControlConfig) -> None:
        self._config = config
        self.stable_frames = 0
        self.lost_frames = 0
        self.last_depth_m: Optional[float] = None
        self._arrival_latched = False

    def update(self, target: Optional[Target], arrived: bool) -> tuple[bool, str]:
        if target is None:
            self.lost_frames += 1
        else:
            self.lost_frames = 0
            if target.depth_m is not None:
                self.last_depth_m = target.depth_m

        if self._config.strict_arrival:
            evidence = target is not None and arrived
        elif self._config.stop_bottom_ratio is not None:
            if arrived:
                self._arrival_latched = True
            elif target is not None:
                self._arrival_latched = False
            evidence = arrived or (target is None and self._arrival_latched)
        else:
            evidence = arrived
        self.stable_frames = self.stable_frames + 1 if evidence else 0
        if self.stable_frames >= self._config.arrive_frames:
            return True, "stable"
        if (
            not self._config.strict_arrival
            and self._config.stop_bottom_ratio is None
            and target is None
            and self.last_depth_m is not None
            and self.last_depth_m <= self._config.commit_distance_m
            and self.lost_frames >= self._config.lost_frames
        ):
            return True, "near-field target loss"
        return False, ""


class BaseTwistStreamer:
    """Keep resending the latest base command faster than the controller timeout."""

    def __init__(
        self,
        robot: Any,
        frequency_hz: float,
        enabled: bool,
        max_accel_mps2: float = 0.0,
        max_yaw_accel_rps2: float = 0.0,
    ) -> None:
        self._robot = robot
        self._period = 1.0 / max(float(frequency_hz), 10.0)
        self._enabled = enabled
        self._accel = (float(max_accel_mps2), float(max_accel_mps2), float(max_yaw_accel_rps2))
        self._sent = (0.0, 0.0, 0.0)
        self._command = (0.0, 0.0, 0.0)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._error: Optional[Exception] = None
        self._thread = threading.Thread(target=self._run, name="base-twist", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def set(self, command: tuple[float, float, float]) -> None:
        with self._lock:
            self._command = tuple(float(value) for value in command)

    def raise_if_failed(self) -> None:
        if self._error is not None:
            raise RuntimeError(f"Base twist streaming failed: {self._error}") from self._error

    def close(self) -> None:
        self.set((0.0, 0.0, 0.0))
        self._stop.set()
        self._thread.join(timeout=1.0)
        stalled = self._thread.is_alive()
        if self._enabled:
            for _ in range(3):
                self._robot.set_base_twist(0.0, 0.0, 0.0)
                time.sleep(self._period)
        if stalled:
            raise RuntimeError("Base twist streamer did not stop in time")
        self.raise_if_failed()

    def shape(self, command: tuple[float, float, float]) -> tuple[float, float, float]:
        """Ramp speed-ups at the accel limits; slowing down, stopping and reversing to zero are immediate."""
        shaped = []
        for target, previous, accel in zip(command, self._sent, self._accel):
            if target * previous < 0.0:
                previous = 0.0
            if accel > 0.0 and abs(target) > abs(previous):
                step = accel * self._period
                target = float(np.copysign(min(abs(target), abs(previous) + step), target))
            shaped.append(float(target))
        self._sent = tuple(shaped)
        return self._sent

    def _run(self) -> None:
        while not self._stop.is_set():
            if self._enabled:
                with self._lock:
                    command = self.shape(self._command)
                try:
                    self._robot.set_base_twist(*command)
                except Exception as exc:
                    self._error = exc
                    self._stop.set()
                    return
            self._stop.wait(self._period)
