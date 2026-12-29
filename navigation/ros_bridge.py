"""ROS 2 side of the navigation bridge; run with the system Humble Python only.

Speaks newline-delimited JSON: commands on stdin, observations on stdout. It never
publishes a velocity; chassis output stays with the project's single motion gate.
"""

from __future__ import annotations

import json
import math
import sys
import threading
import traceback


def main() -> int:
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import Path
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, Empty

    options = json.loads(sys.argv[1])
    topics = options["topics"]
    read_only = bool(options.get("read_only", True))
    out_lock = threading.Lock()

    def emit(data: dict) -> None:
        with out_lock:
            sys.stdout.write(json.dumps(data, separators=(",", ":"), allow_nan=False) + "\n")
            sys.stdout.flush()

    rclpy.init(args=None)
    node = rclpy.create_node(options.get("node_name", "tennis_route_bridge"))
    frame = options.get("frame_id", "map")

    def seconds(stamp) -> float:
        return stamp.sec + stamp.nanosec / 1e9

    def on_pose(msg) -> None:
        p, q = msg.pose.position, msg.pose.orientation
        now = node.get_clock().now().nanoseconds / 1e9
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if not all(math.isfinite(v) for v in values):
            return
        emit({"t": "pose", "frame": msg.header.frame_id, "x": p.x, "y": p.y, "z": p.z,
              "q": [q.x, q.y, q.z, q.w], "age": now - seconds(msg.header.stamp)})

    def on_cmd(msg) -> None:
        values = [msg.linear.x, msg.linear.y, msg.angular.z]
        if all(math.isfinite(v) for v in values):
            emit({"t": "cmd", "x": values[0], "y": values[1], "yaw": values[2]})

    node.create_subscription(PoseStamped, topics["pose"], on_pose, 10)
    node.create_subscription(Twist, topics["cmd_vel"], on_cmd, 10)

    path_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publishers = {}
    if not read_only:
        publishers = {
            "path": node.create_publisher(Path, topics["reference_path"], path_qos),
            "pause": node.create_publisher(Bool, topics["pause"], 10),
            "cancel": node.create_publisher(Empty, topics["cancel"], 10),
            "initial_pose": node.create_publisher(PoseWithCovarianceStamped, topics["initial_pose"], 10),
        }
    state = {"pause": None}

    def publish_pause() -> None:
        if state["pause"] is not None:
            publishers["pause"].publish(Bool(data=state["pause"]))

    def report_graph() -> None:
        emit({"t": "graph",
              "pose_publishers": node.count_publishers(topics["pose"]),
              "cmd_publishers": node.count_publishers(topics["cmd_vel"]),
              "cmd_subscribers": node.count_subscribers(topics["cmd_vel"]),
              "pause_subscribers": node.count_subscribers(topics["pause"]),
              "path_subscribers": node.count_subscribers(topics["reference_path"]),
              "initial_pose_subscribers": node.count_subscribers(topics["initial_pose"])})

    # Pause is level-triggered: keep restating it so a late-joining planner never misses it.
    if not read_only:
        node.create_timer(0.2, publish_pause)
    node.create_timer(0.5, report_graph)

    def quaternion(yaw: float):
        return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)

    def handle(command: dict) -> None:
        op = command.get("op")
        if op == "pause":
            state["pause"] = bool(command["value"])
            publish_pause()
        elif op == "path":
            msg = Path()
            msg.header.frame_id = frame
            msg.header.stamp = node.get_clock().now().to_msg()
            points = command["points"]
            for index, (x, y, z) in enumerate(points):
                pose = PoseStamped()
                pose.header = msg.header
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = float(x), float(y), float(z)
                a, b = (points[index], points[index + 1]) if index + 1 < len(points) else (points[index - 1], points[index])
                yaw = math.atan2(b[1] - a[1], b[0] - a[0])
                (pose.pose.orientation.x, pose.pose.orientation.y,
                 pose.pose.orientation.z, pose.pose.orientation.w) = quaternion(yaw)
                msg.poses.append(pose)
            publishers["path"].publish(msg)
        elif op == "cancel":
            publishers["cancel"].publish(Empty())
        elif op == "initial_pose":
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = frame
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.pose.position.x = float(command["x"])
            msg.pose.pose.position.y = float(command["y"])
            msg.pose.pose.position.z = float(command.get("z", 0.0))
            (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
             msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = quaternion(float(command["yaw"]))
            publishers["initial_pose"].publish(msg)
        else:
            raise ValueError(f"unknown op {op!r}")
        emit({"t": "ack", "op": op, "id": command.get("id")})

    def read_commands() -> None:
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            command = None
            try:
                command = json.loads(line)
                if command.get("op") == "quit":
                    break
                if read_only:
                    raise ValueError("bridge is read-only")
                handle(command)
            except Exception as exc:
                emit({"t": "error", "message": str(exc), "id": command.get("id") if isinstance(command, dict) else None})
        rclpy.try_shutdown()

    threading.Thread(target=read_commands, name="bridge-stdin", daemon=True).start()
    emit({"t": "ready"})
    try:
        rclpy.spin(node)
    except Exception:
        traceback.print_exc()
    finally:
        if publishers and state["pause"] is not None:
            try:
                publishers["pause"].publish(Bool(data=True))
            except Exception:
                pass
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
