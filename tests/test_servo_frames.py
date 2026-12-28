"""In-memory signaling peer for ./run.sh shell tests/test_servo_frames.py."""

from __future__ import annotations

import json
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from drivers.robot import kinematics as kin, make_robot
from route.pickup import camera_to_map
from utils.camera_utils import compose_cam_to_base_transform, load_config
from utils.transforms import grasp_clearance_reason, rotation_matrix_to_euler_zyx


PREPARE = np.array([0.238598, 0.0, 0.229199])
ROTATION = np.array([0.521292, 0.521292, 0.47776, -0.47776])
ROTATION /= np.linalg.norm(ROTATION)
ARM_MOUNT = {"WF": np.array([0.010, 0.0, 0.26915]), "SF": np.array([0.016, 0.0, 0.26915])}
ZERO = np.array([0., 0., 0., 1., 0., 0., 0.])


class Controller:
    def __init__(self, protocol="base_link", chassis="WF"):
        self.protocol = protocol
        self.chassis = chassis
        self.mode = "separate"
        self.pose = ZERO if protocol == "prepare" else np.r_[PREPARE + ARM_MOUNT[chassis], ROTATION]
        self.sent = []
        self.first = threading.Event()
        self.commands = []
        self.goal = None
        self.arrived = threading.Event()
        self.pose_result = "success"
        self.empty_frames = 0
        self.follow = True

    def socket(self, url, on_open, on_message, on_close):
        def opened():
            on_open(ws)
            on_message(ws, json.dumps({"title": "notify_robot_info", "accid": f"{self.chassis}_TRON2A_001"}))

        def send(message):
            request = json.loads(message)
            title = request["title"]
            self.sent.append(title)
            reply = {"result": "success"}
            if title == "request_yg_get_control_mode":
                if self.mode is None:
                    return
                reply["mode"] = self.mode
            elif title == "request_get_yg_arm_pose":
                sample = self.pose
                reply.update(result=self.pose_result, position=sample[:3].tolist(), quat=sample[3:].tolist())
                if self.empty_frames:
                    self.empty_frames -= 1
                    reply["result"] = "fail_no_data"
            elif title == "request_yg_servop":
                cmd = np.array(request["data"]["pos"])
                self.commands.append(cmd)
                if self.protocol == "mixed":
                    self.pose = np.r_[PREPARE + cmd[:3] + ARM_MOUNT[self.chassis],
                                      kin.quat_mul(ROTATION, cmd[3:])]
                elif self.follow:
                    self.pose = cmd
                self.first.set()
                # q and -q represent the same rotation.
                if (self.goal is not None and np.allclose(cmd[:3], self.goal[:3], atol=1e-6)
                        and abs(np.dot(cmd[3:], self.goal[3:])) > 1 - 1e-8):
                    self.arrived.set()
            elif title == "request_get_yg_arm_state":
                reply["q"] = [0.0] * 6
            else:
                raise AssertionError(title)
            on_message(ws, json.dumps({"title": title.replace("request_", "response_"),
                                       "guid": request["guid"], "data": reply}))

        ws = SimpleNamespace(run_forever=opened, send=send, close=lambda: on_close(ws, 1000, "done"))
        return ws


class ServoFrameTest(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(Path(__file__).resolve().parents[1] / "config/default.yaml")
        self.arm = self.cfg["robot"]["tron2"]
        self.arm.update(feedback_timeout_s=0.15, connect_timeout_s=0.5, motion_timeout_extra_s=0.5)

    def connect(self, peer, *, read_only=False):
        robot = make_robot(self.cfg)
        self.addCleanup(robot.end, park=False)
        with patch("websocket.WebSocketApp", side_effect=peer.socket):
            robot.start(read_only=read_only)
        return robot

    def test_latest_prepare_sample_converts_mount_once_for_each_chassis(self):
        for chassis, expected in (("WF", 0.248598), ("SF", 0.254598)):
            with self.subTest(chassis=chassis):
                peer = Controller(chassis=chassis)
                self.arm["prepare_ee_pose"] = None  # Not used on the new protocol.
                robot = self.connect(peer)
                self.assertTrue(peer.first.wait(1))
                np.testing.assert_allclose(peer.commands[0], np.r_[expected, 0., 0.498349, ROTATION], atol=1e-6)
                pose = robot.get_tcp_pose()
                np.testing.assert_allclose(pose[:3, 3], PREPARE, atol=1e-6)
                np.testing.assert_allclose(pose[:3, :3], kin.quat_to_mat3(ROTATION), atol=1e-6)
                robot.end(park=False)

    def test_three_wire_contracts_share_one_arm_pose_and_servo_path(self):
        for protocol in ("prepare", "mixed", "base_link"):
            with self.subTest(protocol=protocol):
                self.arm["servo_pose_protocol"] = protocol
                peer = Controller(protocol)
                robot = self.connect(peer)
                self.assertTrue(peer.first.wait(1))
                initial = np.r_[PREPARE + ARM_MOUNT["WF"], ROTATION] if protocol == "base_link" else ZERO
                np.testing.assert_allclose(peer.commands[0], initial, atol=1e-6)
                delta = np.array([0.03, 0.01, -0.01])
                relative = kin.rpy_to_quat(0.08, 0.04, -0.10)
                absolute = kin.quat_mul(ROTATION, relative)
                angles = rotation_matrix_to_euler_zyx(kin.quat_to_mat3(absolute))
                peer.goal = (np.r_[PREPARE + ARM_MOUNT["WF"] + delta, absolute]
                             if protocol == "base_link" else np.r_[delta, relative])
                robot.servo_pose(*(PREPARE + delta), *angles)
                self.assertTrue(peer.arrived.wait(1), peer.commands[-1])
                robot.stop_servo()
                np.testing.assert_allclose(robot.get_tcp_pose()[:3, 3], PREPARE + delta, atol=1e-6)
                peer.arrived.clear()
                peer.goal = initial
                self.assertTrue(robot.move_to_pose(*PREPARE, *rotation_matrix_to_euler_zyx(
                    kin.quat_to_mat3(ROTATION)), duration=0.08))
                self.assertTrue(peer.arrived.wait(0.3), peer.commands[-1])
                robot.end(park=False)

    def test_old_yaml_without_selector_keeps_prepare_relative_mapping(self):
        self.arm.pop("servo_pose_protocol", None)
        self.arm["apply_prepare_offset"] = True
        peer = Controller("prepare")
        robot = self.connect(peer, read_only=True)
        np.testing.assert_allclose(robot.get_tcp_pose()[:3, 3], PREPARE, atol=1e-6)
        self.assertNotIn("request_yg_servop", peer.sent)

    def test_wbt_or_unconfirmed_mode_does_not_enable_arm(self):
        for mode in ("wbt", None, "unknown"):
            with self.subTest(mode=mode):
                peer = Controller()
                peer.mode = mode
                with self.assertRaisesRegex(RuntimeError, "separate"):
                    self.connect(peer)
                self.assertEqual(peer.sent, ["request_yg_get_control_mode"])

    def test_invalid_pose_and_flange_fallback_never_seed_servop(self):
        for case in ("nan", "zero_quaternion", "missing"):
            with self.subTest(case=case):
                peer = Controller()
                if case == "nan":
                    peer.pose[0] = np.nan
                elif case == "zero_quaternion":
                    peer.pose[3:] = 0.
                else:
                    peer.pose_result = "fail_no_data"
                with patch("drivers.robot.feedback.ArmFeedback.forward_kinematics",
                           return_value=(PREPARE, ROTATION)), self.assertRaises(RuntimeError):
                    self.connect(peer)
                self.assertFalse(peer.commands)

    def test_unknown_protocol_rejected_without_a_connection(self):
        self.arm["servo_pose_protocol"] = "guess"
        with self.assertRaisesRegex(ValueError, "servo_pose_protocol"):
            make_robot(self.cfg)

    def test_mixed_requires_an_exact_prepare_pose(self):
        peer = Controller("mixed")
        self.arm.update(servo_pose_protocol="mixed", prepare_ee_pose=None)
        with self.assertRaisesRegex(ValueError, "prepare_ee_pose"):
            self.connect(peer)
        self.assertFalse(peer.commands)

    def test_reconnect_rechecks_mode_and_does_not_replay_a_target(self):
        first = Controller()
        robot = self.connect(first)
        self.assertTrue(first.first.wait(1))
        robot.end(park=False)
        second = Controller()
        second.mode = "wbt"
        with patch("websocket.WebSocketApp", side_effect=second.socket), self.assertRaisesRegex(RuntimeError, "wbt"):
            robot.start()
        self.assertEqual(second.sent, ["request_yg_get_control_mode"])
        self.assertFalse(robot.is_running)

    def test_legacy_raw_flag_is_not_combined_with_a_new_protocol(self):
        self.arm["apply_prepare_offset"] = False
        with self.assertRaisesRegex(ValueError, "apply_prepare_offset"):
            make_robot(self.cfg)
        del self.arm["servo_pose_protocol"]
        peer = Controller("prepare")
        robot = self.connect(peer, read_only=True)
        np.testing.assert_allclose(robot.get_tcp_pose(), np.eye(4))

    def test_mount_must_be_valid_before_streaming(self):
        peer = Controller()
        self.arm["arm_mount_xyz"]["WF"] = [0., 0., float("nan")]
        with self.assertRaisesRegex(ValueError, "arm_mount_xyz"):
            self.connect(peer)
        self.assertFalse(peer.commands)

    def test_map_projection_and_clearance_keep_the_arm_origin(self):
        peer = Controller()
        peer.pose[:3] = [.455, 0., .26915]
        driver = self.connect(peer, read_only=True)
        tcp = driver.get_tcp_pose()
        self.assertIsNotNone(grasp_clearance_reason(tcp[:3, 3], .45))
        camera = compose_cam_to_base_transform(tcp, np.eye(4), {})
        local = {"x": 1., "y": 0., "z": 0., "orientation_xyzw": [0., 0., 0., 1.]}
        projected = camera_to_map(local, camera, [*ARM_MOUNT["WF"], 0., 0., 0.])
        np.testing.assert_allclose(projected[:3, 3], [1.455, 0., .26915], atol=1e-6)

    def test_initial_empty_buffer_waits_for_a_real_tcp(self):
        peer = Controller()
        peer.empty_frames = 2
        self.connect(peer)
        self.assertTrue(peer.first.wait(1))
        self.assertNotIn("request_get_yg_arm_state", peer.sent)
        self.assertEqual(peer.empty_frames, 0)

    def test_read_only_fk_is_not_a_wire_pose(self):
        peer = Controller()
        peer.pose_result = "fail_no_data"
        with patch("drivers.robot.feedback.ArmFeedback.forward_kinematics", return_value=(PREPARE, ROTATION)):
            driver = self.connect(peer, read_only=True)
            self.assertFalse(driver.tcp_pose_api_available)
            np.testing.assert_allclose(driver.get_tcp_pose()[:3, 3], PREPARE)
        self.assertFalse(peer.commands)

    def test_velocity_limit_applies_to_interpolation_and_tracking(self):
        self.arm["max_cartesian_velocity"] = .4
        peer = Controller()
        driver = self.connect(peer)
        goal = PREPARE + [.05, 0., 0.]
        angles = rotation_matrix_to_euler_zyx(kin.quat_to_mat3(ROTATION))
        with patch.object(driver, "_set_target", wraps=driver._set_target) as points:
            self.assertTrue(driver.move_to_pose(*goal, *angles, duration=.01))
        interpolated = np.array([PREPARE] + [call.args[0] for call in points.call_args_list])
        steps = np.linalg.norm(np.diff(interpolated, axis=0), axis=1)
        self.assertLessEqual(steps.max(), .4 / self.arm["stream_hz"] + 1e-9)
        driver.servo_pose(*PREPARE, *angles, max_speed_m_s=2.)
        self.assertEqual(driver._servo_speed[0], .4)

    def test_accepted_packet_does_not_mean_arrived(self):
        peer = Controller()
        peer.follow = False
        driver = self.connect(peer)
        self.assertFalse(driver.move_to_pose(*(PREPARE + [.08, 0., 0.]),
                                             *rotation_matrix_to_euler_zyx(kin.quat_to_mat3(ROTATION)),
                                             duration=.05))


if __name__ == "__main__":
    unittest.main()
