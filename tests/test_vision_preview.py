"""Offline checks for the camera-only vision preview pump."""

from __future__ import annotations

import unittest
from argparse import Namespace
from unittest.mock import patch

import numpy as np

from scripts import vision_preview


class _Camera:
    def __init__(self):
        self.frames = [(np.zeros((2, 2, 3), np.uint8), None), (None, None)]

    def get_frame(self):
        return self.frames.pop(0)


class _Web:
    def __init__(self):
        self.views = []

    def set_frame(self, _bgr, view):
        self.views.append(view)


class _FakeCamera:
    def __init__(self):
        self.opened = False
        self.closed = False
        self.warmed = 0

    def open(self):
        self.opened = True

    def warm_up(self, frames):
        self.warmed = frames

    def close(self):
        self.closed = True


class _FakeVision:
    def __init__(self):
        self.bound = None

    def bind(self, model, cameras):
        self.bound = (model, cameras)


class _FakeWebDebug:
    def __init__(self, port, title, **kwargs):
        self.port, self.title, self.kwargs = port, title, kwargs
        self.vision = _FakeVision()
        self.started = False
        self.stopped = False

    def start(self):
        self.started = True
        return "http://127.0.0.1:8888/"

    def stop(self):
        self.stopped = True


class VisionPreviewTest(unittest.TestCase):
    def test_preview_ignores_missing_frames_and_stops(self):
        web = _Web()
        remaining = iter((False, False, True))
        vision_preview.pump_preview(_Camera(), web, lambda: next(remaining))
        self.assertEqual(web.views, ["camera"])

    def test_main_opens_camera_and_web_without_robot(self):
        camera = _FakeCamera()
        created = []

        def make_web(*args, **kwargs):
            web = _FakeWebDebug(*args, **kwargs)
            created.append(web)
            return web

        with (
            patch.object(vision_preview, "parse_args",
                         return_value=Namespace(config="config/default.yaml", web_port=8888,
                                                web_host=None)),
            patch.object(vision_preview, "load_config",
                         return_value={"camera": {"type": "fake"},
                                       "mission": {"web_port": 8888, "web_host": "127.0.0.1"}}),
            patch.object(vision_preview, "make_camera", return_value=camera),
            patch.object(vision_preview, "WebDebug", side_effect=make_web),
            patch.object(vision_preview, "pump_preview"),
        ):
            self.assertEqual(vision_preview.main(), 0)

        web = created[0]
        self.assertTrue(camera.opened)
        self.assertEqual(camera.warmed, 20)
        self.assertTrue(camera.closed)
        self.assertEqual(web.port, 8888)
        self.assertEqual(web.kwargs["host"], "127.0.0.1")
        self.assertEqual(web.vision.bound, (None, {"camera": camera}))
        self.assertTrue(web.started)
        self.assertTrue(web.stopped)


if __name__ == "__main__":
    unittest.main()
