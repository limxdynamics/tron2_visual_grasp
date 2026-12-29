"""Offline checks for the camera-only dry-run entry point."""

from __future__ import annotations

import contextlib
import unittest
from argparse import Namespace
from unittest.mock import patch

from scripts import squat_grasp


class _FakeCamera:
    def open(self):
        return None

    def warm_up(self, _frames):
        return None

    def close(self):
        return None


@contextlib.contextmanager
def _not_crouched(*_args, **_kwargs):
    yield True


class DryRunTest(unittest.TestCase):
    def test_dry_run_skips_approach_and_collects_one_camera_pass(self):
        cfg = {
            "camera": {"type": "fake", "fps": 30},
            "mission": {
                "watch_camera": {"type": "fake", "fps": 30},
                "target_class": "ball",
                "approach": {"enabled": True, "timeout_s": 120.0},
                "posture": {},
                "detect_on_frames": 1,
                "detect_window_frames": 0,
                "web_port": 0,
                "grasp_timeout_s": 1.5,
            },
            "robot": {"ready_pose": {}},
            "grasp_pipeline": {"grasp": {}},
        }
        args = Namespace(
            config="config/default.yaml", target_class=None, dry_run=True,
            display=False, web_port=0, web_host=None, grasp_timeout=None,
            sim=False, cycles=None,
        )

        def must_not_approach(*_args, **_kwargs):
            raise AssertionError("dry-run entered the actuator approach path")

        with (
            patch.object(squat_grasp, "parse_args", return_value=args),
            patch.object(squat_grasp, "load_config", return_value=cfg),
            patch.object(squat_grasp, "normalize_target_classes", return_value=["ball"]),
            patch.object(squat_grasp, "make_camera", return_value=_FakeCamera()),
            patch.object(squat_grasp, "wait_for_target", return_value=True),
            patch.object(squat_grasp, "run_approach", side_effect=must_not_approach),
            patch.object(squat_grasp, "crouched", _not_crouched),
            patch.object(squat_grasp, "run_crouched_grasps", return_value=1) as collect,
            patch.object(squat_grasp, "load_yolo", return_value=(object(), {})),
            patch.object(squat_grasp, "release_model"),
            patch.object(squat_grasp, "make_robot", side_effect=AssertionError("robot connected")),
            patch.object(squat_grasp.cv2, "destroyAllWindows"),
        ):
            exit_code = squat_grasp.main()

        self.assertEqual(exit_code, 0)
        collect.assert_called_once()
        self.assertTrue(collect.call_args.args[6])


if __name__ == "__main__":
    unittest.main()
