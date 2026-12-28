"""Select a grasp in the wrist camera, optionally tracking a moving target."""

from __future__ import annotations

import threading
import time
from pathlib import Path
from typing import Any, Callable, Optional, Sequence

import cv2
import numpy as np

from drivers.camera import CameraDriver
from drivers.robot import RobotDriver
from utils.camera_utils import compose_cam_to_base_transform, load_hand_eye
from utils.ordinary_grasp import (
    draw_grasp_roi,
    estimate_grasps,
    grasp_roi_px,
    parse_grasp_roi,
    reject_outside_roi,
    reject_unsafe_grasps,
    select_best_grasp,
)
from utils.targets import match_target_class
from utils.transforms import grasp_clearance_reason, mat4_to_pose6d, pose6d_to_mat4
from utils.yolo_utils import Detector
from web.common import Console
from .execution import execute_grasp, solve_grasp_pose
from .preview import preview_pump, print_best_grasp, render_display, stop_requested

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def _describe_grasp_failure(
    grasps: list[Any],
    matching: list[Any],
    target_class: str,
) -> str:
    """Say which of the three failure modes stopped the grasp, for the timeout log."""
    if not grasps:
        return "the wrist camera detected nothing"
    if not matching:
        seen = sorted({grasp.class_name for grasp in grasps})
        return f"detected {seen} but nothing matched {target_class!r}"
    reasons = ", ".join(
        f"{grasp.class_name}({grasp.rejected_reason or 'invalid'}, "
        f"{grasp.valid_depth_pixels}px depth)"
        for grasp in matching
    )
    return f"matched {len(matching)} but all were rejected: {reasons}"


def _find_best_grasp(
    results: Any,
    depth_mm: np.ndarray,
    camera_matrix: np.ndarray,
    grasp_cfg: dict[str, Any],
    cam_to_base: Optional[np.ndarray],
    target_classes: Sequence[str],
    roi_px: Optional[tuple[int, int, int, int]] = None,
) -> tuple[list[Any], list[Any], Any]:
    grasps = estimate_grasps(
        results,
        depth_mm,
        camera_matrix,
        depth_quantile=float(grasp_cfg.get("depth_quantile", 0.75)),
        grasp_point_table=grasp_cfg.get("class_grasp_point"),
        cam_to_base=cam_to_base,
    )
    matching = [
        grasp for grasp in grasps
        if match_target_class(grasp.class_name, target_classes) is not None
    ]
    reject_outside_roi(matching, roi_px)
    return grasps, matching, select_best_grasp(matching)


def _supports_servo(robot: RobotDriver) -> bool:
    # Resolve through instance delegation (e.g. GatedRobot), keeping the base
    # NotImplemented stub distinguishable from a real driver implementation.
    servo = robot.servo_pose
    return getattr(servo, "__func__", servo) is not RobotDriver.servo_pose


def _report_clearance_rejection(reason: str, web: Optional[Console]) -> None:
    print(f"[Grasp] Skip: {reason}")
    if web is not None:
        web.set_status({"why_not": reason})
        web.add_event(f"Grasp skipped: {reason}", "warn")


def _track_and_grasp(
    cfg: dict[str, Any],
    camera: CameraDriver,
    detect: Detector,
    robot: RobotDriver,
    hand_eye: np.ndarray,
    target_classes: Sequence[str],
    first_grasp6d: tuple[float, ...],
    grasp_cfg: dict[str, Any],
    show_window: bool,
    web: Optional[Console],
    stop: threading.Event,
    *,
    grasp_selector: Optional[Callable[..., Any]] = None,
) -> bool:
    """Servo the TCP onto the target while re-detecting it every frame, so a
    rolling object is followed instead of grasped at its first-seen position.

    The orientation is locked to the first solve: in align mode the approach is
    the camera axis, so re-solving it while the camera moves would feed back.
    Once within commit distance (or the wrist camera loses the object up close)
    the last goal is finished with a short blocking move and the jaws close.
    """
    track_cfg = grasp_cfg.get("tracking") or {}
    max_speed = float(track_cfg.get("max_speed_m_s", 0.12))
    max_rot_speed = float(track_cfg.get("max_rot_speed_rad_s", 0.8))
    smoothing = float(np.clip(float(track_cfg.get("smoothing", 0.5)), 0.0, 0.95))
    deadband = float(track_cfg.get("goal_deadband_m", 0.008))
    commit_dist = float(track_cfg.get("commit_dist_m", 0.05))
    blind_commit_dist = float(track_cfg.get("blind_commit_dist_m", 0.12))
    lost_timeout = float(track_cfg.get("lost_timeout_s", 1.0))
    timeout = float(track_cfg.get("timeout_s", 10.0))
    final_duration = float(track_cfg.get("final_duration_s", 0.5))
    camera_matrix = camera.K.astype(np.float32)
    target_class = ", ".join(target_classes)
    min_base_x_m = grasp_cfg.get("min_base_x_m")
    clearance_failure = grasp_clearance_reason(first_grasp6d[:3], min_base_x_m)
    if clearance_failure is not None:
        _report_clearance_rejection(clearance_failure, web)
        return False

    T_goal = pose6d_to_mat4(*first_grasp6d)
    R_goal = T_goal[:3, :3].copy()
    goal_p = T_goal[:3, 3].copy()
    sent_p: Optional[np.ndarray] = None

    if stop_requested(stop, web):
        return False
    print("[Track] Open gripper")
    robot.open_gripper()
    print(f"[Track] Following {target_class!r}")
    if web is not None:
        web.add_event(f"Tracking {target_class!r} during approach")

    deadline = time.monotonic() + timeout
    last_seen = time.monotonic()
    last_report = 0.0
    commit_reason = ""
    try:
        while not stop_requested(stop, web):
            now = time.monotonic()
            if now > deadline:
                print(f"[Track] Timed out after {timeout:.1f}s")
                if web is not None:
                    web.add_event(f"Tracking timed out after {timeout:.1f}s", "err")
                return False

            color_bgr, depth_mm = camera.get_frame()
            if stop_requested(stop, web):
                return False
            # Read the pose right after the frame so the solve matches the image.
            tcp_to_base = robot.get_tcp_pose()
            best = None
            clearance_failure = None
            grasps: list[Any] = []
            if color_bgr is not None and depth_mm is not None:
                results, _ = detect(color_bgr)
                cam_to_base = compose_cam_to_base_transform(tcp_to_base, hand_eye, cfg)
                grasps, matching, best = _find_best_grasp(
                    results, depth_mm, camera_matrix, grasp_cfg, cam_to_base, target_classes)
                clearance_failure = reject_unsafe_grasps(matching, cam_to_base, min_base_x_m)
                if clearance_failure is not None:
                    best = select_best_grasp(matching)
                if grasp_selector is not None:
                    best = grasp_selector(matching, cam_to_base)
            # A rejected near-body target is not a lost detection: never blind-commit to it.
            if best is None and clearance_failure is not None:
                _report_clearance_rejection(clearance_failure, web)
                return False
            if best is not None:
                grasp6d, _ = solve_grasp_pose(
                    best, tcp_to_base, hand_eye, cfg, grasp_cfg, quiet=True)
                clearance_failure = grasp_clearance_reason(grasp6d[:3], min_base_x_m)
                if clearance_failure is not None:
                    _report_clearance_rejection(clearance_failure, web)
                    return False
                goal_p = smoothing * goal_p + (1.0 - smoothing) * np.asarray(grasp6d[:3])
                last_seen = now

            clearance_failure = grasp_clearance_reason(goal_p, min_base_x_m)
            if clearance_failure is not None:
                _report_clearance_rejection(clearance_failure, web)
                return False
            dist = float(np.linalg.norm(goal_p - tcp_to_base[:3, 3]))
            lost_s = now - last_seen
            if best is not None and dist <= commit_dist:
                commit_reason = f"within {dist * 1000:.0f}mm"
            elif best is None and dist <= blind_commit_dist and grasp_selector is None:
                commit_reason = f"object out of view at {dist * 1000:.0f}mm"
            elif lost_s > lost_timeout:
                print(f"[Track] Lost {target_class!r} for {lost_s:.1f}s at "
                      f"{dist * 1000:.0f}mm; abort")
                if web is not None:
                    web.add_event(f"Tracking lost {target_class!r}", "err")
                return False
            if commit_reason:
                break

            # Re-send only on a real move: detection noise retargeting every frame shakes the arm.
            if sent_p is None or float(np.linalg.norm(goal_p - sent_p)) > deadband:
                T_goal[:3, :3] = R_goal
                T_goal[:3, 3] = goal_p
                robot.servo_pose(*mat4_to_pose6d(T_goal), max_speed_m_s=max_speed,
                                 max_rot_speed_rad_s=max_rot_speed)
                sent_p = goal_p.copy()

            if now - last_report >= 0.5:
                print(f"[Track] goal=({goal_p[0]:+.3f},{goal_p[1]:+.3f},{goal_p[2]:+.3f}) "
                      f"dist={dist * 1000:.0f}mm {'seen' if best is not None else f'lost {lost_s:.1f}s'}")
                last_report = now
            if color_bgr is not None and (show_window or web is not None):
                display = render_display(
                    color_bgr, grasps, best, f"TRACK dist={dist * 1000:.0f}mm")
                if web is not None:
                    web.set_frame(display, "wrist")
                    web.set_status({
                        "stage": "tracking approach",
                        "target": target_class,
                        "dist_mm": f"{dist * 1000:.0f}",
                        "seen": best is not None,
                    })
                if show_window:
                    cv2.imshow("Grasp - wrist", display)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q"), 27):
                        stop.set()
                        return False
    finally:
        robot.stop_servo()

    if stop_requested(stop, web):
        return False
    print(f"[Track] Commit: {commit_reason}")
    T_goal[:3, :3] = R_goal
    T_goal[:3, 3] = goal_p
    final6d = mat4_to_pose6d(T_goal)
    with preview_pump(camera, web, "wrist"):
        outcome: dict[str, Any] = {}
        executed = execute_grasp(
            robot, final6d, final6d, dry_run=False, outcome=outcome,
            move_duration_s=final_duration, open_first=False, min_base_x_m=min_base_x_m,
        )
    reason = outcome.get("reason", "unknown")
    if web is not None:
        web.add_event(
            f"Grasp {'succeeded' if executed else 'failed'}: {reason}",
            "ok" if executed else "err",
        )
    return executed


def run_single_grasp(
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
    grasp_selector: Optional[Callable[..., Any]] = None,
    config_provider: Optional[Callable[[], dict[str, Any]]] = None,
) -> bool:
    if config_provider is not None:
        cfg = config_provider()
    target_class = ", ".join(target_classes)
    cam_type = str((cfg.get("camera") or {}).get("type", "")).lower()
    hand_eye = None
    if robot is not None:
        hand_eye, hand_eye_mode = load_hand_eye(PROJECT_ROOT, cam_type, cfg)
        if hand_eye is None or hand_eye_mode != "eye_in_hand":
            raise RuntimeError(f"Eye-in-hand calibration is unavailable for {cam_type}")

    camera_matrix = camera.K.astype(np.float32)
    grasp_cfg = (cfg.get("grasp_pipeline") or {}).get("grasp") or {}
    min_base_x_m = grasp_cfg.get("min_base_x_m")
    roi_margins = parse_grasp_roi(grasp_cfg.get("roi"))
    deadline = time.monotonic() + timeout_s
    last_failure = ""
    last_report = 0.0

    # The arm holds the observe pose for the whole loop, so one read is enough.
    # This is what tells the grasp point which short edge faces the robot; the
    # depth image cannot, since looking straight down puts both ends at the
    # same range and the comparison decays into sensor noise.
    grasp_cam_to_base = None
    if robot is not None and hand_eye is not None:
        try:
            grasp_cam_to_base = compose_cam_to_base_transform(
                robot.get_tcp_pose(), hand_eye, cfg)
        except Exception as exc:
            print("[Grasp] Base transform unavailable; near-edge choice falls "
                  f"back to camera depth: {exc}")

    try:
        while time.monotonic() < deadline:
            if stop_requested(stop, web):
                return False
            color_bgr, depth_mm = camera.get_frame()
            if stop_requested(stop, web):
                return False
            if color_bgr is None or depth_mm is None:
                continue
            results, _ = detect(color_bgr)
            roi_px = grasp_roi_px(roi_margins, color_bgr.shape[1], color_bgr.shape[0])
            grasps, matching, best = _find_best_grasp(
                results, depth_mm, camera_matrix, grasp_cfg, grasp_cam_to_base, target_classes,
                roi_px)
            clearance_failure = reject_unsafe_grasps(
                matching, grasp_cam_to_base, min_base_x_m if robot is not None else None)
            if clearance_failure is not None:
                best = select_best_grasp(matching)
            if grasp_selector is not None:
                best = grasp_selector(matching, grasp_cam_to_base)
            failure = (
                "" if best is not None
                else _describe_grasp_failure(grasps, matching, target_class)
            )
            if failure:
                last_failure = failure

            display = None
            if show_window or web is not None:
                display = render_display(
                    color_bgr, grasps, best, f"AUTO target={target_class}"
                )
                draw_grasp_roi(display, roi_px)
            if web is not None:
                web.record_frame(color_bgr, "raw_wrist")
                web.set_frame(display, "wrist")
                web.set_status({
                    "stage": "wrist grasp detection",
                    "mode": "dry-run" if dry_run else "execute",
                    "target": target_class,
                    "grasp_candidates": len(grasps),
                    "best": best.class_name if best is not None else "--",
                    "why_not": failure or "--",
                })
            if show_window:
                cv2.imshow("Grasp - wrist", display)
                if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q"), 27):
                    stop.set()
                    return False
            if best is None:
                if clearance_failure is not None:
                    _report_clearance_rejection(clearance_failure, web)
                    return False
                now = time.monotonic()
                if now - last_report >= 0.5:
                    print(f"[Grasp] {failure}")
                    last_report = now
                continue

            if stop_requested(stop, web):
                return False
            print_best_grasp(best)
            if web is not None:
                # Frozen copy of the frame the grasp was computed from; the live
                # wrist view keeps moving once the arm starts.
                web.set_frame(display, "grasp_shot")
                web.add_event(
                    f"Wrist camera selected {best.class_name} at "
                    f"({best.position[0]:+.3f}, {best.position[1]:+.3f}, "
                    f"{best.position[2]:+.3f})m",
                    "ok",
                )
            if robot is None:
                print("[Grasp] Dry-run perception OK; base-frame transform and clearance check skipped")
                return True
            tcp_to_base = robot.get_tcp_pose()
            grasp6d, pregrasp6d = solve_grasp_pose(best, tcp_to_base, hand_eye, cfg, grasp_cfg)
            clearance_failure = grasp_clearance_reason(grasp6d[:3], min_base_x_m)
            if clearance_failure is not None:
                _report_clearance_rejection(clearance_failure, web)
                return False
            tracking = bool((grasp_cfg.get("tracking") or {}).get("enabled", False))
            if tracking and not dry_run and _supports_servo(robot):
                return _track_and_grasp(
                    cfg, camera, detect, robot, hand_eye, target_classes, grasp6d,
                    grasp_cfg, show_window, web, stop,
                    grasp_selector=grasp_selector,
                )
            with preview_pump(camera, web, "wrist"):
                outcome: dict[str, Any] = {}
                executed = execute_grasp(
                    robot, grasp6d, pregrasp6d, dry_run=dry_run, outcome=outcome,
                    move_duration_s=float(grasp_cfg.get("move_duration_s", 1.5)),
                    min_base_x_m=min_base_x_m,
                )
            reason = outcome.get("reason", "unknown")
            if web is not None:
                web.add_event(
                    f"Grasp {'succeeded' if executed else 'failed'}: {reason}",
                    "ok" if executed else "err",
                )
            return executed
        print(f"[Grasp] No valid {target_class!r} grasp found within {timeout_s:.1f}s")
        if last_failure:
            print(f"[Grasp] Last frame: {last_failure}")
        if web is not None:
            web.add_event(
                f"No valid {target_class!r} grasp before timeout"
                f"{f'; {last_failure}' if last_failure else ''}",
                "warn",
            )
        return False
    finally:
        if show_window:
            cv2.destroyWindow("Grasp - wrist")
