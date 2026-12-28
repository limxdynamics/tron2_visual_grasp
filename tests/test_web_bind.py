"""Offline checks for web listen addresses: ./run.sh shell tests/test_web_bind.py."""

from __future__ import annotations

import contextlib
import io
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np

from utils.camera_utils import load_config
from web.bind import LAN_HOST, LOOPBACK_HOST, validate_web_host
from web.common import Console


class _Console(Console):
    def __init__(self, host: str | None = None) -> None:
        super().__init__(8888, "test", 64, 50, default_view="main", event_limit=10, host=host)

    def _on_frame_locked(self, view: str, jpeg: bytes) -> None:
        return None

    def _waiting_image(self, view: str) -> np.ndarray:
        return np.zeros((2, 2, 3), np.uint8)


class WebBindTest(unittest.TestCase):
    def test_config_defaults_are_loopback(self) -> None:
        cfg = load_config(Path(__file__).resolve().parents[1] / "config/default.yaml")
        self.assertEqual(cfg["mission"]["web_host"], LOOPBACK_HOST)
        self.assertEqual(cfg["navigation"]["web_host"], LOOPBACK_HOST)
        self.assertEqual(_Console().host, LOOPBACK_HOST)

    def test_only_loopback_and_explicit_lan_are_accepted(self) -> None:
        self.assertEqual(validate_web_host(None), LOOPBACK_HOST)
        self.assertEqual(validate_web_host(LAN_HOST), LAN_HOST)
        self.assertEqual(_Console(host=LAN_HOST).host, LAN_HOST)
        for host in ("192.168.1.20", "localhost", ""):
            with self.subTest(host=host):
                with self.assertRaises(ValueError):
                    validate_web_host(host)

    def test_start_binds_loopback_and_returns_reachable_url(self) -> None:
        server = MagicMock()
        with patch("werkzeug.serving.make_server", return_value=server) as make_server, \
                patch("threading.Thread"):
            console = _Console()
            url = console.start()
            make_server.assert_called_once_with(LOOPBACK_HOST, 8888, console._app, threaded=True)
            self.assertEqual(url, "http://127.0.0.1:8888/")
            console.stop()

    def test_lan_opt_in_warns_and_still_returns_loopback_url(self) -> None:
        server = MagicMock()
        output = io.StringIO()
        with patch("werkzeug.serving.make_server", return_value=server) as make_server, \
                patch("threading.Thread"), contextlib.redirect_stdout(output):
            console = _Console(host=LAN_HOST)
            url = console.start()
            make_server.assert_called_once_with(LAN_HOST, 8888, console._app, threaded=True)
            self.assertEqual(url, "http://127.0.0.1:8888/")
            console.stop()
        self.assertIn("WARNING", output.getvalue())
        self.assertIn("trusted", output.getvalue())


if __name__ == "__main__":
    unittest.main()
