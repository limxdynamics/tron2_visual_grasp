"""Print the TRON2 arm state without commanding any motion.

Usage:
    ./run.sh pose
    ./run.sh pose --watch
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from drivers.robot import RobotDriver, make_robot  # noqa: E402
from utils.camera_utils import load_config  # noqa: E402
from utils.termination import install_sigterm_cleanup  # noqa: E402
from utils.transforms import rotation_matrix_to_euler_zyx  # noqa: E402


def _print_state(robot: RobotDriver) -> None:
    joints = robot.get_joint_positions()
    pose = robot.get_tcp_pose()
    position = pose[:3, 3]
    rpy = rotation_matrix_to_euler_zyx(pose[:3, :3])

    if joints is not None:
        print("joints rad: [" + ", ".join(f"{v:+.4f}" for v in joints) + "]")
        print("joints deg: [" + ", ".join(f"{np.degrees(v):+7.2f}" for v in joints) + "]")
    link = "TCP" if robot.tcp_pose_api_available else "FK flange (not TCP)"
    print(f"{link} / arm base xyz m: [{position[0]:+.6f}, {position[1]:+.6f}, {position[2]:+.6f}]")
    print(f"{link} / arm base rpy rad: [{rpy[0]:+.4f}, {rpy[1]:+.4f}, {rpy[2]:+.4f}]")


def main() -> int:
    parser = argparse.ArgumentParser(description="Read the TRON2 arm state, read-only")
    parser.add_argument("--config", default="config/default.yaml")
    parser.add_argument("--watch", action="store_true", help="keep printing until Ctrl+C")
    parser.add_argument("--interval", type=float, default=0.5, metavar="SECONDS")
    args = parser.parse_args()

    root = Path(__file__).resolve().parent.parent
    cfg = load_config(root / args.config)
    robot = make_robot(cfg)
    try:
        robot.start(read_only=True)
        if not args.watch:
            _print_state(robot)
            return 0
        while True:
            _print_state(robot)
            print("-" * 46)
            time.sleep(max(0.05, args.interval))
    finally:
        robot.end(park=False)
    return 0


if __name__ == "__main__":
    install_sigterm_cleanup()
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nInterrupted.")
        raise SystemExit(130)
