"""Offline checks for hand-eye calibration arithmetic and sample validation."""

from __future__ import annotations

import unittest
from unittest.mock import patch

import numpy as np

from calibration.hand_eye import HandEyeCalibrator


def _rot_x(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _rot_y(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rot_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _transform(rotation, translation):
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


class HandEyeCalibrationTest(unittest.TestCase):
    def _synthetic_samples(self):
        hand_eye = _transform(
            _rot_z(np.radians(90.0)) @ _rot_x(np.radians(-65.0)),
            (0.02, -0.015, 0.08),
        )
        marker_to_base = _transform(np.eye(3), (0.55, 0.20, 0.02))
        poses = (
            (0.00, 0.00, 0.00, 0.30, 0.05, 0.25),
            (0.25, 0.00, 0.35, 0.33, 0.05, 0.28),
            (-0.20, 0.15, 0.75, 0.28, 0.10, 0.22),
            (0.15, -0.25, 1.05, 0.35, -0.05, 0.30),
            (-0.10, 0.20, -0.45, 0.25, 0.00, 0.24),
            (0.20, 0.10, 1.40, 0.31, 0.06, 0.27),
            (-0.15, -0.10, 0.20, 0.29, -0.04, 0.32),
        )
        samples = []
        for rx, ry, rz, tx, ty, tz in poses:
            gripper_to_base = _transform(
                _rot_z(rz) @ _rot_y(ry) @ _rot_x(rx),
                (tx, ty, tz),
            )
            marker_to_camera = (
                np.linalg.inv(hand_eye)
                @ np.linalg.inv(gripper_to_base)
                @ marker_to_base
            )
            samples.append((gripper_to_base, marker_to_camera))
        return hand_eye, samples

    def test_calibrate_recovers_consistent_transform_and_translation(self):
        expected, samples = self._synthetic_samples()
        calibrator = HandEyeCalibrator()
        for gripper_to_base, marker_to_camera in samples:
            calibrator.add_sample(gripper_to_base, marker_to_camera)

        # Isolate the project's absolute-position translation solve from OpenCV's
        # rotation result and deliberately return a bad raw translation.
        raw_translation = np.array([9.0, -9.0, 9.0], dtype=np.float64)
        with patch(
            "calibration.hand_eye.cv2.calibrateHandEye",
            return_value=(expected[:3, :3].copy(), raw_translation),
        ) as calibrate_hand_eye:
            result = calibrator.calibrate()

        calibrate_hand_eye.assert_called_once()
        np.testing.assert_allclose(result.T_result, expected, atol=1e-8)
        self.assertEqual(result.n_samples, len(samples))
        self.assertLess(result.trans_rms_m, 1e-9)
        self.assertLess(result.rot_rms_deg, 1e-4)
        self.assertGreater(result.rot_spread_deg, 25.0)
        self.assertFalse(result.suspect)

    def test_insufficient_samples_are_rejected(self):
        calibrator = HandEyeCalibrator()
        for _ in range(4):
            calibrator.add_sample(np.eye(4), np.eye(4))

        with self.assertRaises(ValueError):
            calibrator.calibrate()

        self.assertEqual(calibrator.n_samples, 4)


if __name__ == "__main__":
    unittest.main()
