"""Offline CSRF/same-origin checks for the console HTTP apps."""

from __future__ import annotations

import unittest

import numpy as np

from web.common import Console
from web.console import MissionConsole
from web.debug import WebDebug


BASE_URL = "http://127.0.0.1:8888"
SAME_ORIGIN = BASE_URL
FOREIGN_ORIGIN = "http://evil.example"


class _Console(Console):
    def __init__(self) -> None:
        super().__init__(0, "test", 64, 50, default_view="main", event_limit=10)

    def _on_frame_locked(self, view: str, jpeg: bytes) -> None:
        return None

    def _waiting_image(self, view: str) -> np.ndarray:
        return np.zeros((2, 2, 3), np.uint8)

    def create_app(self):
        app = super().create_app()

        @app.post("/control")
        def control():
            return "", 204

        return app


class _FakeRouteMission:
    def __init__(self) -> None:
        self.claims = 0

    def claim(self) -> str:
        self.claims += 1
        return "route-token"


class WebOriginTest(unittest.TestCase):
    def setUp(self) -> None:
        self.console = WebDebug(port=0, title="test")
        self.client = self.console.create_app().test_client()

    def assertRejected(self, response) -> None:
        self.assertEqual(response.status_code, 403)
        self.assertIsInstance(response.get_json(), dict)
        self.assertIn("error", response.get_json())

    def test_cross_site_command_provenance_is_rejected(self) -> None:
        cases = {
            "foreign origin": {"Origin": FOREIGN_ORIGIN},
            "null origin": {"Origin": "null"},
            "cross-site fetch": {"Sec-Fetch-Site": "cross-site"},
            "same-origin header with cross-site fetch": {
                "Origin": SAME_ORIGIN,
                "Sec-Fetch-Site": "cross-site",
            },
            "foreign referer without origin": {"Referer": f"{FOREIGN_ORIGIN}/page"},
        }
        for label, headers in cases.items():
            with self.subTest(label):
                response = self.client.post(
                    "/cmd/stop", base_url=BASE_URL, headers=headers)
                self.assertRejected(response)
                self.assertIsNone(self.console.pop_command())

    def test_cross_site_vision_settings_are_rejected(self) -> None:
        payload = {"kind": "auto", "camera": "main", "value": True}
        cases = {
            "foreign origin": {"Origin": FOREIGN_ORIGIN},
            "null origin": {"Origin": "null"},
            "cross-site fetch": {"Sec-Fetch-Site": "cross-site"},
            "foreign referer without origin": {"Referer": f"{FOREIGN_ORIGIN}/page"},
        }
        for label, headers in cases.items():
            with self.subTest(label):
                response = self.client.post(
                    "/vision/settings", base_url=BASE_URL, json=payload, headers=headers)
                self.assertRejected(response)

    def test_same_origin_and_headerless_requests_reach_endpoints(self) -> None:
        accepted = {
            "same origin": {"Origin": SAME_ORIGIN},
            "same-origin referer": {"Referer": f"{SAME_ORIGIN}/"},
            "same-origin fetch": {"Sec-Fetch-Site": "same-origin"},
            "no provenance": {},
        }
        for label, headers in accepted.items():
            with self.subTest(label):
                command = self.client.post(
                    "/cmd/stop", base_url=BASE_URL, headers=headers)
                self.assertEqual(command.status_code, 204)
                self.assertEqual(self.console.pop_command(), "stop")

                payload = {"kind": "auto", "camera": "main", "value": True}
                settings = self.client.post(
                    "/vision/settings", base_url=BASE_URL, json=payload, headers=headers)
                # No camera is bound, so the endpoint rejects the payload itself.
                self.assertEqual(settings.status_code, 400)

    def test_loopback_console_rejects_a_rebound_hostname(self) -> None:
        rebound = "http://evil.example:8888"
        response = self.client.post(
            "/cmd/stop",
            base_url=rebound,
            headers={"Origin": rebound, "Sec-Fetch-Site": "same-origin"},
        )
        self.assertRejected(response)
        self.assertIsNone(self.console.pop_command())

        # Read-only responses must also not become readable through DNS rebinding.
        response = self.client.get("/status", base_url=rebound)
        self.assertRejected(response)

    def test_loopback_allows_localhost_and_literal_loopback_hosts(self) -> None:
        for base_url in ("http://localhost:8888", "http://127.0.0.1:8888"):
            with self.subTest(base_url):
                response = self.client.post(
                    "/cmd/stop", base_url=base_url, headers={"Origin": base_url})
                self.assertEqual(response.status_code, 204)
                self.assertEqual(self.console.pop_command(), "stop")

    def test_legacy_set_and_click_endpoints_are_guarded(self) -> None:
        for path in ("/set/exposure/100", "/click/main/10/20"):
            with self.subTest(path):
                response = self.client.post(
                    path, base_url=BASE_URL, headers={"Origin": FOREIGN_ORIGIN})
                self.assertRejected(response)
        self.assertIsNone(self.console.pop_setting())
        self.assertIsNone(self.console.pop_click())

        response = self.client.post(
            "/set/exposure/100", base_url=BASE_URL, headers={"Origin": SAME_ORIGIN})
        self.assertEqual(response.status_code, 204)
        self.assertEqual(self.console.pop_setting(), ("exposure", 100.0))

        response = self.client.post(
            "/click/main/10/20", base_url=BASE_URL, headers={"Origin": SAME_ORIGIN})
        self.assertEqual(response.status_code, 204)
        self.assertEqual(self.console.pop_click(), (10, 20))

    def test_all_state_changing_methods_are_guarded(self) -> None:
        for method in ("POST", "PUT", "PATCH", "DELETE"):
            with self.subTest(method):
                response = self.client.open(
                    "/cmd/stop",
                    method=method,
                    base_url=BASE_URL,
                    headers={"Origin": FOREIGN_ORIGIN},
                )
                self.assertRejected(response)

    def test_shared_guard_protects_other_console_apps(self) -> None:
        console = _Console()
        client = console.create_app().test_client()
        response = client.post(
            "/control", base_url=BASE_URL, headers={"Origin": FOREIGN_ORIGIN})
        self.assertRejected(response)
        response = client.post(
            "/control", base_url=BASE_URL, headers={"Origin": SAME_ORIGIN})
        self.assertEqual(response.status_code, 204)

    def test_route_console_keeps_path_restriction_and_native_guard(self) -> None:
        console = MissionConsole(port=0, title="test")
        mission = _FakeRouteMission()
        console.native_route = mission
        client = console.create_app().test_client()

        response = client.post("/cmd/stop", base_url=BASE_URL)
        self.assertEqual(response.status_code, 409)
        self.assertIsNone(console.pop_command())

        response = client.post(
            "/native/claim", base_url=BASE_URL, headers={"Origin": FOREIGN_ORIGIN})
        self.assertRejected(response)
        response = client.post(
            "/native/claim", base_url=BASE_URL, headers={"Origin": "null"})
        self.assertRejected(response)
        self.assertEqual(mission.claims, 0)

        response = client.post("/native/claim", base_url=BASE_URL)
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.get_json(), {"token": "route-token"})
        response = client.post(
            "/native/claim", base_url=BASE_URL, headers={"Origin": SAME_ORIGIN})
        self.assertEqual(response.status_code, 200)
        self.assertEqual(mission.claims, 2)

    def test_lan_opt_in_accepts_a_lan_host(self) -> None:
        lan = WebDebug(port=0, title="test", host="0.0.0.0")
        client = lan.create_app().test_client()
        base_url = "http://192.168.1.5:8888"
        response = client.post(
            "/cmd/stop", base_url=base_url, headers={"Origin": base_url})
        self.assertEqual(response.status_code, 204)
        self.assertEqual(lan.pop_command(), "stop")


if __name__ == "__main__":
    unittest.main()
