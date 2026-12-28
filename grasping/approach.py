"""Watch for a stable target and visually servo the base to its stop line."""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import Callable, Optional, Sequence

import cv2
import numpy as np

from drivers.camera import CameraDriver
from drivers.robot import RobotDriver
from utils.targets import ImageTargetLock, Target
from utils.yolo_utils import Detector, YoloDetection
from web.common import Console
from .preview import stop_requested
from .servo import (
    ApproachControlConfig,
    ApproachController,
    ArrivalTracker,
    BaseTwistStreamer,
    aim_column_px,
    horizontal_error,
    stop_line_ratio,
)


def _target_text(target: Optional[Target]) -> str:
    if target is None:
        return "--"
    depth = "--" if target.depth_m is None else f"{target.depth_m:.2f}m"
    return (
        f"{target.detection.class_name} conf={target.detection.conf:.2f} "
        f"depth={depth} x={target.center_px[0]}"
    )


def _draw_detections(
    image: np.ndarray,
    detections: list[YoloDetection],
    target: Optional[Target],
    hits: int,
) -> np.ndarray:
    display = image.copy()
    selected = target.detection if target is not None else None
    for detection in detections:
        color = (0, 255, 0) if detection is selected else (0, 185, 255)
        thickness = 3 if detection is selected else 2
        x1, y1, x2, y2 = detection.bbox_xyxy
        cv2.rectangle(display, (x1, y1), (x2, y2), color, thickness)
        cv2.putText(
            display,
            f"{detection.class_name} {detection.conf:.2f}",
            (x1, max(20, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            color,
            2,
        )
    depth_text = "--" if target is None or target.depth_m is None else f"{target.depth_m:.2f}m"
    cv2.putText(
        display,
        f"depth={depth_text} hits={hits}",
        (10, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (255, 255, 255),
        2,
    )
    return display


def wait_for_target(
    camera: CameraDriver,
    detect: Detector,
    target_classes: Sequence[str],
    priority: str,
    on_frames: int,
    window_frames: int,
    show_window: bool,
    web: Optional[Console],
    stop: threading.Event,
    *,
    image_lock: Optional[ImageTargetLock] = None,
) -> bool:
    """Hold still until a target is seen in `on_frames` of the last `window_frames` frames."""
    target_class = ", ".join(target_classes)
    on_frames = max(1, int(on_frames))
    recent: deque[bool] = deque(maxlen=max(on_frames, int(window_frames)))
    image_lock = image_lock or ImageTargetLock()
    print(f"[Watch] Watching for {target_class!r}")
    if web is not None:
        web.add_event(f"Watching for {target_class!r}")
    while not stop.is_set():
        color_bgr, depth_mm = camera.get_frame()
        if stop_requested(stop, web):
            return False
        if color_bgr is None:
            continue
        _, detections = detect(color_bgr)
        target = image_lock.select(
            detections, depth_mm, target_classes, priority=priority,
            frame_width=color_bgr.shape[1],
        )
        recent.append(target is not None)
        hits = sum(recent)
        if not hits:
            image_lock.reset()

        if show_window or web is not None:
            display = _draw_detections(color_bgr, detections, target, hits)
            if web is not None:
                web.record_frame(color_bgr, "raw")
                web.set_frame(display, "watch")
                web.set_status({
                    "stage": "watching",
                    "targets": target_class,
                    "selected": _target_text(target),
                    "detections": len(detections),
                    "hits": f"{hits}/{on_frames}",
                })
            if show_window:
                cv2.imshow("Watch", display)
                if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q"), 27):
                    stop.set()
                    return False

        if target is not None and hits >= on_frames:
            print(f"[Watch] Target in view: {_target_text(target)}")
            if web is not None:
                web.add_event(f"Target in view: {_target_text(target)}", "ok")
            if show_window:
                cv2.destroyWindow("Watch")
            return True
    return False


def run_approach(
    camera: CameraDriver,
    detect: Detector,
    robot: Optional[RobotDriver],
    target_classes: Sequence[str],
    priority: str,
    control: ApproachControlConfig,
    timeout_s: float,
    twist_hz: float,
    show_window: bool,
    web: Optional[Console],
    stop: threading.Event,
    *,
    target_selector: Optional[Callable[..., Optional[Target]]] = None,
    image_lock: Optional[ImageTargetLock] = None,
) -> bool:
    """Servo the base onto the target until it sits at the stop line; robot=None is dry-run."""
    target_class = ", ".join(target_classes)
    tracker = ArrivalTracker(control)
    image_lock = image_lock or ImageTargetLock()
    controller = ApproachController(control)
    streamer = BaseTwistStreamer(
        robot, twist_hz, enabled=robot is not None,
        max_accel_mps2=control.max_accel_mps2, max_yaw_accel_rps2=control.max_yaw_accel_rps2,
    )
    deadline = time.monotonic() + timeout_s
    last_report = 0.0
    missing_locked_frames = 0
    lost_since: Optional[float] = None
    print(f"[Approach] Driving to {target_class!r}")
    if web is not None:
        web.add_event(f"Approaching {target_class!r}")
    streamer.start()
    try:
        while not stop.is_set():
            loop_t = time.monotonic()
            if loop_t >= deadline:
                break
            streamer.raise_if_failed()
            color_bgr, depth_mm = camera.get_frame()
            if stop_requested(stop, web):
                return False
            if color_bgr is None:
                # A locked route target must stop at once; a free target may coast briefly.
                if target_selector is None:
                    streamer.set(controller.lost())
                else:
                    streamer.set((0.0, 0.0, 0.0))
                    controller.reset()
                if control.strict_arrival:
                    tracker.update(None, False)
                if control.lost_timeout_s > 0.0:
                    if lost_since is None:
                        lost_since = loop_t
                    elif loop_t - lost_since >= control.lost_timeout_s:
                        elapsed = loop_t - lost_since
                        print(f"[Approach] Target lost for {elapsed:.1f}s (no frames); aborting")
                        if web is not None:
                            web.add_event(f"Approach aborted: no target for {elapsed:.1f}s", "warn")
                        return False
                continue
            _, detections = detect(color_bgr)
            target = (target_selector(detections, depth_mm) if target_selector is not None else
                      image_lock.select(detections, depth_mm, target_classes, priority=priority,
                                    frame_width=color_bgr.shape[1]))
            if target_selector is not None and target is None:
                streamer.set((0.0, 0.0, 0.0))
                controller.reset()
                tracker = ArrivalTracker(control)
                missing_locked_frames += 1
                if missing_locked_frames >= control.lost_frames:
                    if web is not None:
                        web.add_event("Locked ball lost/ambiguous/outside pickup boundary; approach stopped", "warn")
                    return False
                continue
            missing_locked_frames = 0
            if target is None and detections and image_lock.last is not None:
                # Other objects in view are not evidence of arrival or safe coasting.
                controller.reset()
                tracker = ArrivalTracker(control)
                command, frame_arrived = (0.0, 0.0, 0.0), False
            else:
                command, frame_arrived = controller.update(
                    target, color_bgr.shape[1], color_bgr.shape[0], now=time.monotonic(),
                )
            streamer.set(command)
            arrived, reason = tracker.update(target, frame_arrived)
            h_err = (
                "--" if target is None
                else f"{horizontal_error(target, color_bgr.shape[1], control):+.3f}"
            )
            twist = f"vx={command[0]:+.2f} yaw={command[2]:+.2f}"
            if control.forward_kp is not None and control.stop_bottom_ratio is not None:
                twist += f" gap_rate={controller.gap_rate:+.3f}"

            now = time.monotonic()
            if now - last_report >= 0.5:
                print(
                    f"[Approach] {_target_text(target)} h_err={h_err} {twist} "
                    f"stable={tracker.stable_frames} lost={tracker.lost_frames}"
                )
                last_report = now

            if show_window or web is not None:
                display = _draw_detections(color_bgr, detections, target, tracker.stable_frames)
                aim_x = int(round(aim_column_px(color_bgr.shape[1], control)))
                cv2.line(display, (aim_x, 0), (aim_x, display.shape[0]), (255, 120, 0), 1)
                if control.stop_bottom_ratio is not None:
                    stop_ratio = stop_line_ratio(display.shape[0], control)
                    stop_y = int(display.shape[0] * stop_ratio)
                    cv2.line(display, (0, stop_y), (display.shape[1], stop_y), (255, 120, 0), 1)
                    if control.strict_arrival:
                        for ratio in (
                            stop_ratio - control.bottom_far_tolerance,
                            stop_ratio + control.bottom_near_tolerance,
                        ):
                            bound_y = int(np.clip(display.shape[0] * ratio, 0, display.shape[0] - 1))
                            cv2.line(display, (0, bound_y), (display.shape[1], bound_y), (0, 200, 200), 1)
                if web is not None:
                    web.record_frame(color_bgr, "raw")
                    web.set_frame(display, "watch")
                    web.set_status({
                        "stage": "approaching",
                        "mode": "dry-run" if robot is None else "execute",
                        "targets": target_class,
                        "selected": _target_text(target),
                        "twist": twist,
                        "h_err": h_err,
                        "stable_frames": tracker.stable_frames,
                        "lost_frames": tracker.lost_frames,
                    })
                if show_window:
                    cv2.imshow("Approach", display)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q"), 27):
                        stop.set()
                        return False

            if arrived:
                print(f"[Approach] Arrived ({reason})")
                if web is not None:
                    web.add_event(f"Approach arrived: {reason}", "ok")
                return True
            if target is not None:
                lost_since = None
            elif control.lost_timeout_s > 0.0:
                if lost_since is None:
                    lost_since = now
                elif now - lost_since >= control.lost_timeout_s:
                    elapsed = now - lost_since
                    print(f"[Approach] Target lost for {elapsed:.1f}s; aborting")
                    if web is not None:
                        web.add_event(f"Approach aborted: target lost for {elapsed:.1f}s", "warn")
                    return False
        if not stop.is_set():
            print(f"[Approach] Timed out after {timeout_s:.1f}s")
            if web is not None:
                web.add_event(f"Approach timed out after {timeout_s:.1f}s", "warn")
        return False
    finally:
        streamer.close()
        if show_window:
            cv2.destroyWindow("Approach")
