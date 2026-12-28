"""Live camera views, operator stop requests and grasp overlays."""

from __future__ import annotations

import contextlib
import threading
from typing import Iterator, Optional

import cv2
import numpy as np

from drivers.camera import CameraDriver
from utils.ordinary_grasp import GraspPose, draw_grasp
from utils.transforms import canonicalize_parallel_gripper_tcp_rotation, rotation_matrix_to_euler_zyx
from web.common import Console


@contextlib.contextmanager
def preview_pump(
    camera: Optional[CameraDriver],
    web: Optional[Console],
    view: str,
) -> Iterator[None]:
    """Keep the web preview updating while the caller blocks on robot motion."""
    if camera is None or web is None:
        yield
        return

    stop = threading.Event()

    def run() -> None:
        while not stop.is_set():
            try:
                color_bgr, _ = camera.get_frame()
            except Exception:
                return
            if color_bgr is not None:
                web.set_frame(color_bgr, view)

    thread = threading.Thread(target=run, name="preview-pump", daemon=True)
    thread.start()
    try:
        yield
    finally:
        stop.set()
        thread.join(timeout=2.0)


def stop_requested(stop: threading.Event, web: Optional[Console]) -> bool:
    if stop.is_set():
        return True
    if web is not None and web.pop_command() in ("stop", "q"):
        web.add_event("Mission stopped from web console", "warn")
        stop.set()
    return stop.is_set()


def render_display(
    image: np.ndarray,
    grasps: list[GraspPose],
    best: Optional[GraspPose],
    status_text: str,
) -> np.ndarray:
    display = image.copy()
    for grasp in grasps:
        draw_grasp(display, grasp)

    cv2.putText(display, status_text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (255, 255, 255), 2)
    if best is not None:
        x_m, y_m, z_m = best.position.tolist()
        best_text = (
            f"best={best.class_name} conf={best.conf:.2f} "
            f"xyz=({x_m:+.3f},{y_m:+.3f},{z_m:+.3f}) jaw={best.jaw_width_m * 100:.1f}cm"
        )
        cv2.putText(
            display,
            best_text,
            (10, display.shape[0] - 12),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (120, 255, 140),
            2,
        )
    return display


def print_best_grasp(grasp: GraspPose) -> None:
    tcp_rotation = canonicalize_parallel_gripper_tcp_rotation(grasp.tcp_rotation)
    print("\n[Grasp] Best grasp:")
    print(f"  class={grasp.class_name} conf={grasp.conf:.3f}")
    print(f"  center_px={grasp.center_px} angle_deg={grasp.angle_deg:.2f}")
    print(f"  jaw_width_m={grasp.jaw_width_m:.4f} object_length_m={grasp.object_length_m:.4f}")
    print(f"  position_xyz={grasp.position.tolist()}")
    print(f"  grasp_rpy={rotation_matrix_to_euler_zyx(grasp.rotation).tolist()}")
    print(f"  tcp_rpy={rotation_matrix_to_euler_zyx(tcp_rotation).tolist()}")
