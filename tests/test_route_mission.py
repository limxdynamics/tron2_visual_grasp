"""Offline checks for chassis handoff and cleanup in the native route task."""

from __future__ import annotations

import unittest

from route.mission import NativeRouteMission


class _Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        self.now += 0.01
        return self.now


class _Console:
    def __init__(self):
        self.events = []

    def add_event(self, message, level="info", **_kwargs):
        self.events.append((message, level))


class _Client:
    def __init__(self, events, *, complete):
        self.events = events
        self.complete = complete
        self.started = False
        self.owned_route = "route-1"
        self.motion_requests = []

    def renew_task_lease(self):
        self.events.append("client.renew_lease")
        return None

    def start_route(self, *, execute_motion=False):
        self.events.append("client.start_route")
        self.motion_requests.append(execute_motion)
        self.started = True
        return {"state": "tracking"}

    def stop_route(self):
        self.events.append("client.stop_route")
        self.owned_route = None
        return {"state": "empty"}

    def snapshot(self):
        state = ("completed" if self.complete else "tracking") if self.started else "ready"
        identity = {
            "map": "court",
            "session": "session-1",
            "route_id": "route-1",
            "activation": 1,
        }
        status = {
            **identity,
            "state": state,
            "leg": "outbound",
            "rejoining_line": False,
        }
        guard = {
            **identity,
            "bridge_enabled": True,
            "owned": False,
        }
        return {
            "fault": "",
            "context_ready": True,
            "status_fresh": True,
            "guard_fresh": True,
            "guard": guard,
            "status": status,
            "owned_route": self.owned_route,
        }


class _Gate:
    def __init__(self, events):
        self.events = events
        self.fault = ""

    def select(self, owner):
        self.events.append(f"gate.select:{owner}")

    def interrupt(self, **_kwargs):
        self.events.append("gate.interrupt")

    def close(self):
        self.events.append("gate.close")


class _Backend:
    def __init__(self, events, *, fail_scan):
        self.events = events
        self.fail_scan = fail_scan

    def scan_frame(self):
        self.events.append("backend.scan_frame")
        if self.fail_scan:
            raise RuntimeError("injected frame failure")
        return None

    def close(self):
        self.events.append("backend.close")


class NativeRouteMissionLifecycleTest(unittest.TestCase):
    def _mission(self, *, complete, fail_scan=False):
        events = []
        client = _Client(events, complete=complete)
        gate = _Gate(events)
        backend = _Backend(events, fail_scan=fail_scan)

        def factory(_wrapper, _abort):
            events.append("backend.create")
            mission._gate = gate
            return backend

        cfg = {
            "navigation": {
                "ros2": {
                    "handoff_timeout_s": 1,
                    "pickup_timeout_s": 10,
                    "browser_heartbeat_required": False,
                },
                "route_pickup": {"enabled": False},
            }
        }
        mission = NativeRouteMission(
            client,
            None,
            factory,
            _Console(),
            cfg,
            clock=_Clock(),
        )
        self.addCleanup(mission.close)
        mission._motion = True
        return mission, client, events

    def test_run_holds_gate_before_route_and_releases_after_completion(self):
        mission, client, events = self._mission(complete=True)

        mission._run()

        self.assertEqual(client.motion_requests, [True])
        self.assertLess(events.index("backend.create"), events.index("gate.select:hold"))
        self.assertLess(events.index("gate.select:hold"), events.index("client.renew_lease"))
        self.assertLess(events.index("client.renew_lease"), events.index("client.start_route"))
        self.assertLess(events.index("client.start_route"), events.index("gate.select:route"))
        self.assertEqual(events[-3:], ["gate.close", "client.stop_route", "backend.close"])
        self.assertEqual(mission.snapshot()["state"], "COMPLETED")

    def test_run_interrupts_gate_and_releases_resources_after_exception(self):
        mission, client, events = self._mission(complete=False, fail_scan=True)

        mission._run()

        self.assertEqual(client.motion_requests, [True])
        self.assertLess(events.index("gate.select:route"), events.index("backend.scan_frame"))
        self.assertLess(events.index("backend.scan_frame"), events.index("gate.interrupt"))
        self.assertLess(events.index("gate.interrupt"), events.index("gate.close"))
        self.assertLess(events.index("gate.close"), events.index("client.stop_route"))
        self.assertLess(events.index("client.stop_route"), events.index("backend.close"))
        snapshot = mission.snapshot()
        self.assertEqual(snapshot["state"], "FAULT")
        self.assertTrue(snapshot["fault"])


if __name__ == "__main__":
    unittest.main()
