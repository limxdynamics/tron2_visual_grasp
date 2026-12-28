"""Eye-in-hand calibration sampling around a measured anchor pose."""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from drivers.robot import RobotDriver
from utils.transforms import pose6d_to_mat4, rotation_matrix_to_euler_zyx
from .aruco_pose import MarkerPose
from .hand_eye import HandEyeCalibrator


# Calibration poses are built at runtime as offsets from the pose measured at
# startup, because the controller exposes no offline IK and its absolute frame
# depends on the deployment. Each entry is applied in the gripper frame as
# (roll, pitch, yaw) about a pivot on the view axis, plus a base-frame shift:
#   (drx, dry, drz, dx, dy, dz)  radians and meters
# ==========================================
# The wrist orbits the marker (radius = marker distance) so the marker stays
# centred; that lets tilts reach ~0.22 rad for the rotation spread TSAI needs
# without losing the marker. pitch is kept >= -0.10 and yaw <= 0 because the
# TRON2 workspace rejects large -pitch / +yaw (seen as unreachable poses). Each
# pose also carries a base shift (dx,dy,dz ~ 0.08-0.12 m); that shift, not a
# short radius, is what moves the marker in the camera (t_B != 0) so the hand-eye
# translation is observable instead of collapsing to |t| ~= marker distance.
CALIB_MOVES = [
    ( 0.00,  0.00,  0.00,   0.00,  0.00,  0.00),   # anchor
    ( 0.20,  0.00, -0.10,   0.00,  0.10,  0.00),
    (-0.20,  0.00, -0.10,   0.00, -0.10,  0.00),
    ( 0.00,  0.20, -0.10,   0.10,  0.00,  0.00),
    ( 0.00,  0.15, -0.20,  -0.10,  0.00,  0.00),
    ( 0.20,  0.15,  0.00,   0.09,  0.07,  0.00),
    (-0.20,  0.15,  0.00,  -0.09,  0.07,  0.00),
    ( 0.20,  0.00, -0.20,   0.10,  0.00,  0.05),
    (-0.20,  0.00, -0.20,  -0.10,  0.00, -0.05),
    ( 0.15,  0.20, -0.10,   0.08,  0.08,  0.00),
    (-0.15,  0.20, -0.10,  -0.08,  0.08,  0.00),
    ( 0.00,  0.20, -0.20,   0.00,  0.10,  0.05),
    ( 0.10, -0.10,  0.00,   0.08, -0.08,  0.00),
    ( 0.15,  0.15, -0.20,   0.08,  0.07, -0.05),
    (-0.15,  0.15, -0.15,  -0.08,  0.07,  0.05),
    ( 0.00,  0.00,  0.00,   0.12,  0.00,  0.00),
    ( 0.00,  0.00,  0.00,  -0.12,  0.00,  0.00),
    ( 0.00,  0.00,  0.00,   0.00,  0.12,  0.00),
    ( 0.00,  0.00,  0.00,   0.00, -0.12,  0.00),
    ( 0.22,  0.10, -0.10,   0.08,  0.06,  0.00),
    (-0.22,  0.10, -0.10,  -0.08,  0.06,  0.00),
    ( 0.15,  0.20, -0.20,   0.07,  0.08,  0.00),
    (-0.15,  0.18, -0.15,  -0.07,  0.07,  0.05),
    ( 0.20,  0.15, -0.15,   0.08,  0.06, -0.05),
    ( 0.10,  0.10, -0.10,   0.09,  0.06,  0.00),
    ( 0.00,  0.00,  0.00,   0.00,  0.00,  0.00),   # anchor
]

# Fallback pivot distance when ArUco is not visible at the anchor pose.
DEFAULT_PIVOT_M = 0.30

# Upper cap on the wrist orbit radius. Normally the radius equals the marker
# distance, so the wrist orbits the marker and it stays centred while large tilts
# still fit in view. Translation observability (t_B) comes from the per-pose base
# shifts, not from a short radius. This cap only bounds wrist travel when the
# marker is far; keep the marker within ~0.5 m for best results.
ROT_RADIUS_CAP_M = 0.60

AUTO_MOVE_DURATION_S = 3.0
AUTO_SETTLE_EXTRA_S = 0.6
AUTO_MARKER_TIMEOUT_S = 4.0
AUTO_MARKER_STABLE_FRAMES = 4
MIN_CALIB_SAMPLES = 5


def build_calib_poses(T_anchor, pivot_m: float):
    """Turn CALIB_MOVES into absolute poses around the measured anchor.

    The camera mounting is unknown, so the tool axis pointing most downward at
    the anchor is used as the view-axis proxy. The wrist orbits a point on that
    axis at min(pivot_m, ROT_RADIUS_CAP_M) -- normally the marker distance, so
    the marker stays centred and large tilts stay in view. Translation is made
    observable by the per-pose base shifts (dx,dy,dz) that move the marker in the
    camera (t_B != 0); the radius only bounds wrist travel for a far marker.
    """
    R0, p0 = T_anchor[:3, :3], T_anchor[:3, 3]
    candidates = np.hstack([R0, -R0])
    view_world = candidates[:, int(np.argmin(candidates[2, :]))]
    view_tool = R0.T @ view_world
    radius = min(float(pivot_m), ROT_RADIUS_CAP_M)
    pivot = p0 + view_world * radius

    poses = []
    for drx, dry, drz, dx, dy, dz in CALIB_MOVES:
        R = R0 @ pose6d_to_mat4(0, 0, 0, drx, dry, drz)[:3, :3]
        p = pivot - R @ view_tool * radius + np.array([dx, dy, dz])
        roll, pitch, yaw = rotation_matrix_to_euler_zyx(R)
        poses.append((p[0], p[1], p[2], roll, pitch, yaw))
    return poses


def depth_at_marker(depth_mm, pose, radius: int = 3):
    """Median depth (m) in a small patch at the marker centre.

    Independent of marker_length, so it cross-checks the solvePnP distance and
    exposes a wrong ArUco marker size, the usual cause of a bad marker pose.
    Returns None when depth or the marker centre is unavailable.
    """
    if depth_mm is None or pose is None or getattr(pose, "corners", None) is None:
        return None
    center = pose.center_px
    if center is None:
        return None
    h, w = depth_mm.shape[:2]
    cu, cv = int(round(center[0])), int(round(center[1]))
    if not (0 <= cu < w and 0 <= cv < h):
        return None
    x0, x1 = max(0, cu - radius), min(w, cu + radius + 1)
    y0, y1 = max(0, cv - radius), min(h, cv + radius + 1)
    patch = depth_mm[y0:y1, x0:x1].astype(np.float64)
    valid = patch[patch > 0.0]
    if valid.size == 0:
        return None
    return float(np.median(valid)) / 1000.0


def wait_for_marker(cam, timeout_s: float = 60.0):
    """Block until the marker is visible, so the anchor pose actually sees it."""
    deadline = time.monotonic() + timeout_s
    asked = False
    while time.monotonic() < deadline:
        bgr, _ = cam.get_frame()
        if bgr is not None:
            found = cam.detect_aruco(bgr)
            if found:
                return found
        if not asked:
            print(f"[Robot] Marker not in view. Slide the ArUco marker under the "
                  f"camera; waiting up to {timeout_s:.0f}s...")
            asked = True
        time.sleep(0.1)
    return None


def compute_and_save(calibrator: HandEyeCalibrator, save_path: Path, reason: str) -> bool:
    print(f"\n[Finish] {reason}")
    if calibrator.n_samples < MIN_CALIB_SAMPLES:
        print(f"[Result] Not enough samples ({calibrator.n_samples} < {MIN_CALIB_SAMPLES}); calibration was not solved")
        if save_path.exists():
            print("[Result] Existing hand_eye.npz was not updated")
        return False

    print(f"[Result] Solving with {calibrator.n_samples} samples...")
    try:
        result = calibrator.calibrate(min_samples=MIN_CALIB_SAMPLES)
        t = result.T_result[:3, 3]
        R = result.T_result[:3, :3]
        print(f"[Result] T_cam2gripper translation: x={t[0]:.4f} y={t[1]:.4f} z={t[2]:.4f} m (|t|={np.linalg.norm(t):.3f} m)")
        print(f"[Result] Rotation matrix:\n{R}")
        print(f"[Result] Residuals: rot RMS={result.rot_rms_deg:.2f} deg  "
              f"trans RMS={result.trans_rms_m*1000:.1f} mm  "
              f"rotation spread={result.rot_spread_deg:.0f} deg")
        if result.suspect:
            print("[Result] [WARNING] Result looks WRONG and was NOT saved. Likely causes:")
            if np.linalg.norm(t) > 0.30:
                print("  - |translation| > 30cm: physically impossible for a wrist camera (degenerate solve)")
            if result.rot_spread_deg < 25.0:
                print("  - rotation spread < 25 deg: poses too similar; tilt the wrist more between samples")
            if result.rot_rms_deg > 3.0 or result.trans_rms_m > 0.02:
                print("  - large AX=XB residual: bad FK/ArUco samples or too few good poses")
            print("  Reposition the marker so every pose sees it, keep poses reachable, "
                  "collect >=15 varied samples, then re-run.")
            if save_path.exists():
                print("[Result] Existing hand_eye.npz was kept unchanged")
            return False
        HandEyeCalibrator.save(result, save_path)
        print(f"[Result] [OK] Saved to {save_path}")
        if calibrator.n_samples < 15:
            print("[Result] Tip: fewer than 15 samples; collect more samples for better accuracy")
        return True
    except Exception as e:
        print(f"[Result] [Error] Solve failed: {e}")
        return False


def _record_sample(calibrator: HandEyeCalibrator, robot: RobotDriver, cur: MarkerPose,
                   depth_mm: np.ndarray | None, pivot_m: float, marker_length_m: float,
                   source: str) -> bool:
    print(f"\n[Sample {calibrator.n_samples + 1}] {source}")
    print(f"  ArUco: x={cur.T_marker2cam[0,3]:.3f} "
          f"y={cur.T_marker2cam[1,3]:.3f} "
          f"z={cur.T_marker2cam[2,3]:.3f} m")
    z_pnp = float(cur.T_marker2cam[2, 3])
    # Reject gross mis-detections (a wrong/reflected marker far outside the working
    # distance) so they cannot corrupt the solve; pivot_m is the anchor distance.
    z_hi = max(1.8 * pivot_m, 0.80)
    if not (0.4 * pivot_m <= z_pnp <= z_hi):
        print(f"  [Reject] Marker z={z_pnp:.3f} m is implausible vs the ~{pivot_m:.2f} m "
              f"working distance (likely a mis-detection); not recorded.")
        return False
    z_depth = depth_at_marker(depth_mm, cur)
    if z_depth is not None and z_pnp > 1e-3:
        ratio = z_depth / z_pnp
        print(f"  Depth cross-check: RGB-D z={z_depth:.3f} m  vs  PnP z={z_pnp:.3f} m  (ratio {ratio:.2f})")
        if abs(ratio - 1.0) > 0.08:
            suggested = marker_length_m * ratio
            print(f"  [Scale] PnP distance is off by {ratio:.2f}x -> marker_length_m likely "
                  f"mismatches the print; set calibration.aruco.marker_length_m "
                  f"~= {suggested:.3f} m (now {marker_length_m:.3f} m)")
    try:
        T_g2b = robot.get_tcp_pose()
        t = T_g2b[:3, 3]
        print(f"  End effector (FK): x={t[0]:.4f} y={t[1]:.4f} z={t[2]:.4f} m")
        calibrator.add_sample(T_g2b, cur.T_marker2cam)
        print(f"  [OK] Recorded, total samples: {calibrator.n_samples}"
              + ("  will solve automatically on finish" if calibrator.n_samples >= 15 else ""))
        return True
    except Exception as e:
        print(f"  [Error] Failed to read TCP pose: {e}")
        return False


class AutoSampler:
    """Move to each pose, let the arm settle and capture one stable observation."""

    def __init__(self, robot: RobotDriver, calibrator: HandEyeCalibrator,
                 poses: list[tuple[float, ...]], pivot_m: float, marker_length_m: float) -> None:
        self.robot = robot
        self.calibrator = calibrator
        self.poses = poses
        self.pivot_m = pivot_m
        self.marker_length_m = marker_length_m
        self.status = "waiting to start"
        self._index = -1
        self._settle_until = 0.0
        self._stable_frames = 0

    def _move_next(self) -> bool:
        self._index += 1
        self._stable_frames = 0
        while self._index < len(self.poses):
            pose = self.poses[self._index]
            label = f"pose {self._index + 1}/{len(self.poses)}"
            print(f"\n[Auto] {label}: pos={np.round(pose[:3], 2)} rpy={np.round(pose[3:], 2)}")
            if self.robot.move_to_pose(*pose, duration=AUTO_MOVE_DURATION_S):
                self._settle_until = time.monotonic() + AUTO_SETTLE_EXTRA_S
                self.status = f"{label} moving"
                return False
            print(f"[Auto] {label} is not reachable, skipping")
            self._index += 1
        self.status = "all poses completed"
        print("[Auto] All preset poses completed")
        return True

    def tick(self, marker: MarkerPose | None, depth_mm: np.ndarray | None) -> bool:
        """Consume one frame. Return True when there are no more poses."""
        if self._index < 0:
            return self._move_next()
        if self._index >= len(self.poses):
            return True
        label = f"pose {self._index + 1}/{len(self.poses)}"
        now = time.monotonic()
        if now < self._settle_until:
            self.status = f"{label} moving/settling {self._settle_until - now:.1f}s"
            return False

        remaining = max(0.0, self._settle_until + AUTO_MARKER_TIMEOUT_S - now)
        if marker is None:
            self._stable_frames = 0
            self.status = f"{label} waiting for ArUco {remaining:.1f}s"
        else:
            self._stable_frames += 1
            self.status = (f"{label} marker stable {self._stable_frames}/{AUTO_MARKER_STABLE_FRAMES}"
                           f"  remaining {remaining:.1f}s")
            if self._stable_frames >= AUTO_MARKER_STABLE_FRAMES:
                _record_sample(self.calibrator, self.robot, marker, depth_mm, self.pivot_m,
                               self.marker_length_m, f"auto {label}")
                return self._move_next()
        if remaining <= 0:
            print(f"[Auto] {label} timed out without ArUco, skipping")
            return self._move_next()
        return False
