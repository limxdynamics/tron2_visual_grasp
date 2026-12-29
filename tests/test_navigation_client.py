"""Offline checks for route admission gates in the navigation client."""

from __future__ import annotations

import unittest

from navigation.client import NavRouteClient
from navigation.protocol import RouteError


class _Clock:
    def __init__(self, now=10.0):
        self.now = now

    def __call__(self):
        return self.now


class _Transport:
    def __init__(self):
        self.sent = []

    def alive(self):
        return True

    def send(self, command):
        self.sent.append(command)

    def close(self):
        return None


class _Stack:
    def alive(self):
        return True


class NavRouteAdmissionTest(unittest.TestCase):
    def _client(self, *, allow_motion=False):
        clock = _Clock()
        transport = _Transport()
        cfg = {
            "navigation": {
                "ros2": {
                    "obstacle_avoidance": True,
                    "pose_timeout_s": 0.2,
                }
            }
        }
        client = NavRouteClient(
            cfg,
            None,
            allow_motion=allow_motion,
            transport_factory=lambda _on_message, _read_only: transport,
            stack=_Stack(),
            profile={
                "type": "WF",
                "max_linear_mps": 0.5,
                "max_angular_rps": 0.4,
            },
            clock=clock,
        )
        client._open = True
        client._read_only = False
        client._transport = transport
        client._context = {
            "state": "localized",
            "mode": "localization_only",
            "map": "court",
            "session": "session-1",
            "waiting_for": "none",
        }
        client._on_message(
            {
                "t": "pose",
                "frame": "map",
                "age": 0.0,
                "x": 0.0,
                "y": 0.0,
                "z": 0.0,
                "q": [0.0, 0.0, 0.0, 1.0],
            }
        )
        return client, clock, transport

    def _load(self, client, speed=0.4):
        return client.load_route(
            [[0.0, 0.0], [1.0, 0.0]],
            speed=speed,
            return_to_start=False,
            round_trips=1,
            endpoint_dwell=0.0,
        )

    def test_load_route_rejects_speed_above_profile_limit_without_sending(self):
        client, _clock, transport = self._client()

        with self.assertRaises(RouteError):
            self._load(client, speed=0.6)

        self.assertEqual(transport.sent, [])
        self.assertEqual(client.command_log, [])

    def test_start_route_requires_explicit_motion_authorization(self):
        client, _clock, transport = self._client(allow_motion=False)
        self._load(client)

        with self.assertRaises(RouteError):
            client.start_route(execute_motion=True)

        status = client.snapshot()["status"]
        self.assertEqual(status["state"], "ready")
        self.assertFalse(status["execute_motion"])
        self.assertEqual(transport.sent, [])

    def test_load_route_rejects_expired_pose_without_sending(self):
        client, clock, transport = self._client()
        clock.now += 0.5

        with self.assertRaises(RouteError):
            self._load(client)

        self.assertEqual(transport.sent, [])
        self.assertEqual(client.command_log, [])


if __name__ == "__main__":
    unittest.main()
