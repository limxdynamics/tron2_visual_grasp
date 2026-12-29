"""Collect eye-in-hand samples with a fixed ArUco marker: ./run.sh calib."""

from __future__ import annotations

import argparse
import os
import select
import sys
import time
from contextlib import redirect_stdout
from pathlib import Path

import cv2
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
os.environ.setdefault("QT_QPA_FONTDIR", "/usr/share/fonts/truetype")

from calibration.aruco_pose import MarkerPose
from calibration.hand_eye import HandEyeCalibrator
from calibration.sampling import (
    DEFAULT_PIVOT_M,
    MIN_CALIB_SAMPLES,
    AutoSampler,
    build_calib_poses,
    compute_and_save,
    depth_at_marker,
    wait_for_marker,
)
from drivers.camera import CameraDriver, make_camera
from drivers.robot import RobotDriver, make_robot
from utils.camera_utils import load_config
from utils.termination import install_sigterm_cleanup
from utils.transforms import rotation_matrix_to_euler_zyx
from web.bind import LOOPBACK_HOST, WEB_HOSTS
from web.debug import WebDebug

WINDOW = "Eye-in-Hand Calibration  (operate in terminal)"


class _Tee:
    """Mirror the calibration log to the browser on headless deployments."""

    def __init__(self, stream, web: WebDebug):
        self._stream, self._web = stream, web

    def write(self, text: str) -> int:
        written = self._stream.write(text)
        line = text.strip()
        if line:
            low = line.lower()
            level = "err" if "[error]" in low or "failed" in low else \
                    "warn" if "[warning]" in low or "unreachable" in low else \
                    "ok" if "[ok]" in low else "info"
            self._web.add_event(line, level)
        return written

    def flush(self) -> None:
        self._stream.flush()


def _draw_status(image: np.ndarray, marker: MarkerPose | None, depth: np.ndarray | None,
                 count: int, status: str) -> None:
    def osd(text, y, color):
        cv2.putText(image, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)

    if marker is None:
        osd(f"No marker  samples:{count}", 28, (80, 80, 220))
    else:
        z_pnp = float(marker.T_marker2cam[2, 3])
        osd(f"[ID={marker.id}] z={z_pnp:.3f}m  samples:{count}", 28, (80, 220, 80))
        z_depth = depth_at_marker(depth, marker)
        if z_depth is not None:
            off = z_pnp > 1e-3 and abs(z_depth / z_pnp - 1.0) > 0.08
            osd(f"depth z={z_depth:.3f}m  pnp z={z_pnp:.3f}m" + ("  <- scale mismatch!" if off else ""),
                110, (60, 60, 220) if off else (200, 200, 200))
    osd(f"AUTO: {status}", 50, (180, 180, 60))
    filled = min(count, 15) * (400 // 15)
    cv2.rectangle(image, (10, 70), (10 + filled, 82), (0, 200, 100), -1)
    cv2.rectangle(image, (10, 70), (410, 82), (160, 160, 160), 1)
    cv2.putText(image, f"{count}/15", (10, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
    cv2.putText(image, "AUTO", (image.shape[1] - 200, image.shape[0] - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180, 180, 60), 1)


def _command(web: WebDebug | None) -> str | None:
    if web is not None:
        command = web.pop_command()
        if command is not None:
            return command
    if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
        line = sys.stdin.readline()
        return line.strip().lower() if line else "finish"
    return None


def _collect(cam: CameraDriver, robot: RobotDriver, sampler: AutoSampler, web: WebDebug | None) -> str:
    show_window = bool(os.environ.get("DISPLAY"))
    if show_window:
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    print("[Controls] Auto traversal and capture  c/q=stop and solve  pos=print current TCP pose")
    while True:
        bgr, depth = cam.get_frame()
        if bgr is not None:
            marker = cam.detect_aruco(bgr)
            finished = sampler.tick(marker, depth)
            count = sampler.calibrator.n_samples
            if show_window or web is not None:
                image = cam.draw_aruco(bgr)
                _draw_status(image, marker, depth, count, sampler.status)
                if show_window:
                    cv2.imshow(WINDOW, image)
                if web is not None:
                    web.set_frame(image)
                    try:
                        x, y, z = robot.get_tcp_pose()[:3, 3]
                        tcp = f"{x:+.3f} {y:+.3f} {z:+.3f} m"
                    except RuntimeError as exc:
                        tcp = f"unavailable: {exc}"
                    web.set_status({
                        "mode": "AUTO",
                        "samples": f"{count} / 15 recommended (min {MIN_CALIB_SAMPLES})",
                        "progress": sampler.status,
                        "marker": (f"id={marker.id} z={marker.T_marker2cam[2,3]:.3f} m"
                                   if marker else "not visible"),
                        "tcp": tcp,
                    })
            if finished:
                return "auto traversal completed"
        if show_window:
            if cv2.waitKey(30) & 0xFF in (ord("q"), ord("Q"), 27):
                return "window exit"
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                return "window closed"
        else:
            time.sleep(0.03)
        command = _command(web)
        if command in ("q", "c", "finish"):
            return "stopped by operator"
        if command == "pos":
            try:
                tcp = robot.get_tcp_pose()
                x, y, z = tcp[:3, 3]
                roll, pitch, yaw = rotation_matrix_to_euler_zyx(tcp[:3, :3])
                print(f"  FK: x={x:+.3f} y={y:+.3f} z={z:+.3f} m"
                      f"  rpy=[{roll:+.2f} {pitch:+.2f} {yaw:+.2f}] rad")
            except RuntimeError as exc:
                print(f"[Error] {exc}")
        elif command:
            print("  Auto commands: c/q=finish and solve  pos=print current TCP pose")


def _run(web: WebDebug | None, config_path: Path) -> None:
    cfg = load_config(config_path)
    cam_type = cfg["camera"]["type"]
    aruco = cfg["calibration"]["aruco"]
    method = cfg["calibration"].get("hand_eye_method", "TSAI")
    save_path = PROJECT_ROOT / "config" / "calibration" / cam_type / "hand_eye.npz"
    cam = make_camera(cfg)
    cam.setup_aruco(marker_length_m=aruco["marker_length_m"], dict_id=aruco.get("dict_id", 0),
                    target_marker_id=aruco.get("target_marker_id"))
    calibrator = HandEyeCalibrator(method=method)
    robot = make_robot(cfg)
    print(f"Camera: {cam_type}  |  Mode: auto  |  Solver: {method}")
    print(f"ArUco size: {aruco['marker_length_m']*100:.1f}cm  |  Output: {save_path}")
    try:
        # Do not enable the arm until the camera is ready.
        cam.open()
        cam.warm_up(20)
        robot.start()
        marker = wait_for_marker(cam)
        anchor = robot.get_tcp_pose()
        if marker is None:
            pivot_m = DEFAULT_PIVOT_M
            print("[Robot] [Warning] Marker still not visible; poses may time out. "
                  "Reposition the marker and restart.")
        else:
            pivot_m = float(marker.T_marker2cam[2, 3])
        poses = build_calib_poses(anchor, pivot_m)
        x, y, z = anchor[:3, 3]
        print(f"[Robot] Anchor x={x:.3f} y={y:.3f} z={z:.3f} m, pivot {pivot_m:.2f} m; {len(poses)} poses.")
        sampler = AutoSampler(robot, calibrator, poses, pivot_m, aruco["marker_length_m"])
        try:
            reason = _collect(cam, robot, sampler, web)
        except KeyboardInterrupt:
            reason = "interrupt (Ctrl+C or SIGTERM)"
    finally:
        try:
            robot.end()
        finally:
            cam.close()
            if os.environ.get("DISPLAY"):
                cv2.destroyAllWindows()
    saved = compute_and_save(calibrator, save_path, reason)
    print(f"\nDone, total samples: {calibrator.n_samples}.")
    if calibrator.n_samples and not saved:
        print("Tip: hand_eye.npz was not generated; collect more samples and try again.")


def main() -> None:
    parser = argparse.ArgumentParser(description="Automatic eye-in-hand calibration")
    parser.add_argument("--config", type=Path, default=Path("config/default.yaml"))
    parser.add_argument("--web-port", type=int, default=8888, help="web console port; 0 disables it")
    parser.add_argument("--web-host", choices=WEB_HOSTS, default=LOOPBACK_HOST,
                        help="web bind address; default 127.0.0.1. "
                             "0.0.0.0 exposes the unauthenticated page to the LAN")
    args = parser.parse_args()
    if not args.web_port:
        _run(None, PROJECT_ROOT / args.config)
        return
    web = WebDebug(args.web_port, "Eye-in-Hand Calibration", buttons=[
        ("pos", "Print TCP pose"), ("finish", "Finish and solve"),
    ], host=args.web_host)
    web_url = web.start()
    try:
        with redirect_stdout(_Tee(sys.stdout, web)):
            print(f"[Web] Console on {web_url}")
            _run(web, PROJECT_ROOT / args.config)
            print("[Web] Console closing in 10s...")
            time.sleep(10.0)
    finally:
        web.stop()


if __name__ == "__main__":
    install_sigterm_cleanup()
    main()
