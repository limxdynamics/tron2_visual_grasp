"""Offline safety regressions for single-grasp execution."""

from __future__ import annotations

import unittest

from grasping.execution import execute_grasp


class _Robot:
    def __init__(self, *, park_result=True):
        self.calls = []
        self.park_result = park_result

    def open_gripper(self):
        self.calls.append("open_gripper")

    def move_to_pose(self, *_args, **_kwargs):
        self.calls.append("move_to_pose")
        return True

    def grasp(self):
        self.calls.append("grasp")
        return True

    def move_park(self):
        self.calls.append("move_park")
        return self.park_result


class ExecuteGraspSafetyTest(unittest.TestCase):
    GRASP = (0.50, 0.0, 0.20, 0.0, 0.0, 0.0)
    PREGRASP = (0.50, 0.0, 0.28, 0.0, 0.0, 0.0)

    def test_clearance_rejection_performs_no_motion_and_records_reason(self):
        robot = _Robot()
        outcome = {}

        result = execute_grasp(
            robot,
            (0.10, 0.0, 0.20, 0.0, 0.0, 0.0),
            self.PREGRASP,
            dry_run=False,
            outcome=outcome,
            min_base_x_m=0.45,
        )

        self.assertFalse(result)
        self.assertEqual(robot.calls, [])
        self.assertTrue(outcome.get("reason"))

    def test_dry_run_performs_no_motion_and_records_reason(self):
        robot = _Robot()
        outcome = {}

        result = execute_grasp(
            robot,
            self.GRASP,
            self.PREGRASP,
            dry_run=True,
            outcome=outcome,
            min_base_x_m=0.45,
        )

        self.assertFalse(result)
        self.assertEqual(robot.calls, [])
        self.assertTrue(outcome.get("reason"))

    def test_failed_park_after_grasp_raises(self):
        robot = _Robot(park_result=False)
        outcome = {}

        with self.assertRaises(RuntimeError):
            execute_grasp(
                robot,
                self.GRASP,
                self.PREGRASP,
                dry_run=False,
                outcome=outcome,
                min_base_x_m=0.45,
            )

        self.assertEqual(
            robot.calls,
            ["open_gripper", "move_to_pose", "grasp", "move_park"],
        )


if __name__ == "__main__":
    unittest.main()
