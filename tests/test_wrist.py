"""Offline safety regressions for wrist-camera grasp and tracking."""

from __future__ import annotations

import threading
import unittest
from unittest.mock import patch

import numpy as np

from grasping.wrist import _track_and_grasp, run_single_grasp


class _Camera:
    K = np.eye(3, dtype=np.float64)

    def __init__(self):
        self.frames = 0

    def get_frame(self):
        self.frames += 1
        return np.zeros((8, 8, 3), np.uint8), np.zeros((8, 8), np.uint16)


class _Robot:
    def __init__(self):
        self.calls = []
        self.tcp = np.eye(4, dtype=np.float64)

    def get_tcp_pose(self):
        self.calls.append("get_tcp_pose")
        return self.tcp.copy()

    def open_gripper(self):
        self.calls.append("open_gripper")

    def servo_pose(self, *_args, **_kwargs):
        self.calls.append("servo_pose")

    def stop_servo(self):
        self.calls.append("stop_servo")

    def move_to_pose(self, *_args, **_kwargs):
        self.calls.append("move_to_pose")
        return True

    def grasp(self, *_args, **_kwargs):
        self.calls.append("grasp")
        return True

    def move_park(self, *_args, **_kwargs):
        self.calls.append("move_park")
        return True

    def release_gripper(self, *_args, **_kwargs):
        self.calls.append("release_gripper")


class WristSafetyTest(unittest.TestCase):
    def test_near_body_rejection_skips_servo_and_grasp_then_stops_servo(self):
        robot = _Robot()
        camera = _Camera()
        stop = threading.Event()
        grasp_cfg = {"min_base_x_m": 0.20}

        with patch("grasping.wrist.time.monotonic", return_value=0.0), \
                patch("grasping.wrist._find_best_grasp", return_value=([], [], None)), \
                patch("grasping.wrist.reject_unsafe_grasps", return_value="near body"), \
                patch("grasping.wrist.execute_grasp") as execute:
            result = _track_and_grasp(
                {},
                camera,
                lambda _image: (None, []),
                robot,
                np.eye(4),
                ("ball",),
                (0.50, 0.0, 0.20, 0.0, 0.0, 0.0),
                grasp_cfg,
                False,
                None,
                stop,
            )

        self.assertFalse(result)
        execute.assert_not_called()
        self.assertNotIn("servo_pose", robot.calls)
        self.assertNotIn("move_to_pose", robot.calls)
        self.assertNotIn("grasp", robot.calls)
        self.assertEqual(robot.calls[-1], "stop_servo")
        self.assertEqual(robot.calls.count("stop_servo"), 1)

    def test_missing_or_wrong_mode_hand_eye_fails_before_reading_a_frame(self):
        cfg = {"camera": {"type": "sim_d405"}, "grasp_pipeline": {"grasp": {}}}
        for calibration in ((None, None), (np.eye(4), "eye_to_hand")):
            with self.subTest(mode=calibration[1]):
                robot = _Robot()
                camera = _Camera()
                with patch("grasping.wrist.load_hand_eye", return_value=calibration):
                    with self.assertRaises(RuntimeError):
                        run_single_grasp(
                            cfg,
                            camera,
                            lambda _image: (None, []),
                            robot,
                            ("ball",),
                            1.0,
                            False,
                            False,
                            None,
                            threading.Event(),
                        )

                self.assertEqual(camera.frames, 0)
                self.assertEqual(robot.calls, [])

    def test_dry_run_without_robot_accepts_detection_without_actuation(self):
        camera = _Camera()
        best = object()
        cfg = {"camera": {"type": "sim_d405"}, "grasp_pipeline": {"grasp": {}}}

        with patch("grasping.wrist._find_best_grasp", return_value=([], [best], best)), \
                patch("grasping.wrist.print_best_grasp") as print_best:
            result = run_single_grasp(
                cfg,
                camera,
                lambda _image: (None, []),
                None,
                ("ball",),
                1.0,
                True,
                False,
                None,
                threading.Event(),
            )

        self.assertTrue(result)
        self.assertEqual(camera.frames, 1)
        print_best.assert_called_once_with(best)

    def test_dry_run_with_robot_never_commands_motion(self):
        robot = _Robot()
        camera = _Camera()
        cfg = {
            "camera": {"type": "sim_d405"},
            "grasp_pipeline": {"grasp": {"min_base_x_m": 0.45}},
        }
        pose = (0.60, 0.0, 0.30, 0.0, 0.0, 0.0)

        with patch(
            "grasping.wrist.load_hand_eye", return_value=(np.eye(4), "eye_in_hand")
        ), patch(
            "grasping.wrist._find_best_grasp", return_value=([], [], object())
        ), patch(
            "grasping.wrist.solve_grasp_pose", return_value=(pose, pose)
        ), patch("grasping.wrist.print_best_grasp"):
            result = run_single_grasp(
                cfg,
                camera,
                lambda _image: (None, []),
                robot,
                ("ball",),
                1.0,
                True,
                False,
                None,
                threading.Event(),
            )

        self.assertFalse(result)
        self.assertTrue(robot.calls)
        self.assertEqual(set(robot.calls), {"get_tcp_pose"})


if __name__ == "__main__":
    unittest.main()
