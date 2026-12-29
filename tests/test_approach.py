"""Offline safety regressions for commands issued during base approach."""

from __future__ import annotations

import threading
import unittest
from unittest.mock import patch

import numpy as np

from grasping.approach import run_approach
from grasping.servo import ApproachControlConfig


class _Camera:
    def __init__(self, frames):
        self.frames = iter(frames)
        self.calls = 0

    def get_frame(self):
        self.calls += 1
        return next(self.frames)


class _RecordingStreamer:
    def __init__(self):
        self.events = []
        self.commands = []

    def start(self):
        self.events.append("start")

    def set(self, command):
        self.commands.append(tuple(command))
        self.events.append(("set", tuple(command)))

    def raise_if_failed(self):
        return None

    def close(self):
        self.events.append("close")


class ApproachSafetyTest(unittest.TestCase):
    def _run(self, camera, control, *, timeout_s=1.0, target_selector=None, monotonic=None):
        streamer = _RecordingStreamer()
        clock = monotonic or (lambda: 0.0)
        with patch("grasping.approach.BaseTwistStreamer", return_value=streamer), \
                patch("grasping.approach.time.monotonic", new=clock):
            result = run_approach(
                camera,
                lambda _image: (None, []),
                object(),
                ("ball",),
                "nearest",
                control,
                timeout_s,
                30.0,
                False,
                None,
                threading.Event(),
                target_selector=target_selector,
            )
        return result, streamer

    def test_lost_locked_target_commands_only_zero_and_closes_stream(self):
        frame = (np.zeros((8, 8, 3), np.uint8), np.zeros((8, 8), np.uint16))
        camera = _Camera([frame, frame])
        control = ApproachControlConfig(lost_frames=2, lost_timeout_s=0.0)

        result, streamer = self._run(
            camera,
            control,
            target_selector=lambda _detections, _depth: None,
            monotonic=lambda: 0.0,
        )

        self.assertFalse(result)
        self.assertEqual(camera.calls, 2)
        self.assertEqual(streamer.commands, [(0.0, 0.0, 0.0)] * 2)
        self.assertEqual(streamer.events[0], "start")
        self.assertEqual(streamer.events[-1], "close")

    def test_timeout_without_frames_keeps_zero_commands_and_closes_stream(self):
        camera = _Camera([(None, None)])
        ticks = iter((0.0, 0.0, 1.0))
        control = ApproachControlConfig(lost_timeout_s=0.0)

        result, streamer = self._run(
            camera,
            control,
            timeout_s=0.5,
            monotonic=lambda: next(ticks, 1.0),
        )

        self.assertFalse(result)
        self.assertEqual(camera.calls, 1)
        self.assertTrue(streamer.commands)
        self.assertTrue(all(command == (0.0, 0.0, 0.0) for command in streamer.commands))
        self.assertEqual(streamer.events[-1], "close")


if __name__ == "__main__":
    unittest.main()
