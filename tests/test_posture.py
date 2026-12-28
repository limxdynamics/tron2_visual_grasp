"""Offline checks for both pickup modes: ./run.sh shell tests/test_posture.py"""

from __future__ import annotations

import json
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from drivers.robot import make_robot
from grasping.posture import crouched
from navigation.robot_profile import resolve_profile
from route.motion import GatedRobot, RouteMotionGate
from utils.camera_utils import load_config


class PostureTest(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(Path(__file__).resolve().parents[1] / "config/default.yaml")
        self.cfg["robot"]["tron2"]["posture_timeout_s"] = 0.02
        self.posture = self.cfg["mission"]["posture"]
        self.events = []
        self.reply = "success"
        self.parked = True
        self.sleep = patch("grasping.posture.time.sleep", side_effect=self.events.append)
        self.sleep.start()
        self.addCleanup(self.sleep.stop)

    def driver(self, accid):
        robot = make_robot(self.cfg)
        socket = SimpleNamespace(send=self.send)
        self.robot = robot
        robot._ws = socket
        robot._running = True
        robot._connected.set()
        robot._on_message(socket, json.dumps({"title": "notify_robot_info", "accid": accid}))
        robot.move_ready = lambda cfg: self.events.append("ready") or True
        robot.move_park = lambda: self.events.append("park") or self.parked
        return robot

    def send(self, message):
        req = json.loads(message)
        title, data = req["title"], req["data"]
        if title == "request_base_height":
            self.events.append(("step", data["direction"]))
            return
        if title == "request_adjust_head_pitch":
            self.events.append("reset" if data.get("reset") else ("pitch", data["pitch"]))
        elif title == "request_wf_stand_kneel":
            self.events.append(data["action"])
        else:
            self.fail(f"Unexpected request: {title}")
        response = {"title": title.replace("request_", "response_"), "guid": req["guid"],
                    "data": {"result": "success"}}
        if data.get("action") == "kneel":
            if self.reply == "stale":
                response["guid"] = "unrelated"
            elif self.reply == "invalid":
                response["title"] = "notify_invalid_request"
            else:
                response["data"]["result"] = self.reply
        self.robot._on_message(self.robot._ws, json.dumps(response))

    def cycle(self, robot, abort=lambda: False):
        with crouched(robot, self.posture, {}, should_abort=abort) as ready:
            if ready:
                self.events.append("pick")

    def test_wf_resets_pitch_on_every_cycle_and_waits_before_moving_arm(self):
        robot = self.driver("WF_TRON2A_001")
        self.cycle(robot)
        self.cycle(robot)
        self.assertEqual(self.events, [
            "kneel", 6.0, "reset", 1.0, ("pitch", 0.49), 3.0, "ready",
            "pick", "park", "stand", 2.0,
        ] * 2)

    def test_sf_keeps_existing_steps_and_pitch(self):
        self.cycle(self.driver("SF_TRON2A_001"))
        self.assertLess(self.events.index("ready"), self.events.index("pick"))
        self.events.remove("ready")
        self.assertEqual(self.events, [("step", -1), 0.1] * 20 +
                         [("pitch", 0.5), "pick", "park"] + [("step", 1), 0.1] * 20)

    def test_sf_interrupt_undoes_only_completed_steps(self):
        self.cycle(self.driver("SF_TRON2A_001"), lambda: self.events.count(("step", -1)) == 2)
        self.assertEqual(self.events.count(("step", 1)), 2)
        self.assertNotIn("pick", self.events)
        self.assertNotIn(("pitch", 0.5), self.events)

    def test_wf_rejection_invalid_or_stale_reply_never_starts_pickup(self):
        for reply in ("fail_busy", "invalid", "stale"):
            with self.subTest(reply=reply):
                self.reply = reply
                self.events.clear()
                with self.assertRaisesRegex(RuntimeError, "kneel"):
                    self.cycle(self.driver("WF_TRON2A_001"))
                self.assertEqual(self.events, ["kneel", "park", "stand", 2.0])

    def test_wf_cancel_after_kneel_finishes_dwell_then_recovers(self):
        self.cycle(self.driver("WF_TRON2A_001"), lambda: "kneel" in self.events)
        self.assertEqual(self.events, ["kneel", 6.0, "park", "stand", 2.0])

    def test_wf_failed_park_prevents_stand(self):
        self.parked = False
        with self.assertRaisesRegex(RuntimeError, "not parked"):
            self.cycle(self.driver("WF_TRON2A_001"))
        self.assertNotIn("stand", self.events)

    def test_wf_invalid_timing_never_moves(self):
        self.posture["wf"]["stand_dwell_s"] = -1
        with self.assertRaisesRegex(ValueError, "stand_dwell_s"):
            self.cycle(self.driver("WF_TRON2A_001"))
        self.assertEqual(self.events, [])

    def test_config_cannot_override_a_conflicting_known_identity(self):
        self.cfg["navigation"]["ros2"]["robot_type"] = "SF"
        with self.assertRaisesRegex(RuntimeError, "robot_type"):
            self.cycle(self.driver("WF_TRON2A_001"))
        self.assertEqual(self.events, [])

    def test_unknown_identity_fails_before_actions_but_explicit_type_works(self):
        with self.assertRaisesRegex((ValueError, RuntimeError), "robot_type"):
            self.cycle(self.driver("unknown"))
        self.assertEqual(self.events, [])
        self.cfg["navigation"]["ros2"]["robot_type"] = "WF"
        self.assertEqual(resolve_profile(self.cfg)["type"], "WF")
        self.cycle(self.driver(None))
        self.assertEqual(self.events[0], "kneel")

    def test_dry_run_and_pre_cancel_never_command_posture(self):
        self.cycle(None)
        self.cycle(self.driver("WF_TRON2A_001"), lambda: True)
        self.assertEqual(self.events, ["pick"])

    def test_wf_route_releases_gate_before_kneeling(self):
        robot = self.driver("WF_TRON2A_001")
        gate = SimpleNamespace(select=lambda owner: self.events.append(("gate", owner)))
        self.cycle(GatedRobot(robot, gate))
        self.assertEqual(self.events[:2], [("gate", "none"), "kneel"])

    def test_route_pause_does_not_restart_twist_while_kneeling(self):
        send = Mock()
        gate = RouteMotionGate(None, send, lambda: True)
        gate.select("hold")
        robot = GatedRobot(self.driver("WF_TRON2A_001"), gate)
        with crouched(robot, self.posture, {}, should_abort=lambda: False):
            send.reset_mock()
            gate.interrupt(pause=True)
            gate.tick()
            gate.interrupt(pause=False)
            send.assert_not_called()
        self.assertEqual(gate.snapshot()["owner"], "none")

    def test_failed_gate_release_still_retries_zero_on_shutdown(self):
        send = Mock(side_effect=[None, ConnectionError("failed to stop"), None])
        gate = RouteMotionGate(None, send, lambda: True)
        gate.select("hold")
        with self.assertRaises(ConnectionError):
            gate.select("none")
        gate.close()
        self.assertEqual(send.call_count, 3)
        send.assert_called_with(0.0, 0.0, 0.0)

    def test_link_loss_after_wf_stand_reacquires_arm_for_next_joint_move_only(self):
        robot = self.driver("WF_TRON2A_001")
        robot.stand()
        robot._on_close(robot._ws, 1000, "standing")
        robot._ws.close = Mock()
        robot._feedback.wait_joints = Mock(return_value=None)
        robot._move_joints_once = Mock(return_value=True)

        def reopen(**kwargs):
            robot._running = True
            robot._stop.clear()
            robot._connected.set()

        with patch.object(robot, "start", side_effect=reopen) as start:
            self.assertTrue(robot.move_joints([0.0] * 6))
            start.assert_called_once()
            robot._connected.clear()
            robot._move_joints_once = Mock(side_effect=RuntimeError("disconnected"))
            with self.assertRaisesRegex(RuntimeError, "disconnected"):
                robot.move_joints([0.0] * 6)
            start.assert_called_once()

    def test_failed_identification_closes_socket_before_arm_stream_starts(self):
        robot = make_robot(self.cfg)
        ws = Mock()
        ws.run_forever.side_effect = lambda: robot._on_open(ws)
        with patch("websocket.WebSocketApp", return_value=ws), patch.object(robot, "_wait_accid"):
            with self.assertRaisesRegex(RuntimeError, "robot_type"):
                robot.start(require_posture=True)
        ws.close.assert_called_once()
        ws.send.assert_not_called()
        self.assertFalse(robot.is_running)


if __name__ == "__main__":
    unittest.main()
