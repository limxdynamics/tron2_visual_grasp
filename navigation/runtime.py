"""Processes behind ROS 2 navigation: the Humble bridge and the LimX navigation stack."""

from __future__ import annotations

import json
import logging
import os
import signal
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable

from .protocol import RouteError, integer, number, require, text

LOG = logging.getLogger(__name__)
BRIDGE_SCRIPT = Path(__file__).with_name("ros_bridge.py")
TOPICS = {"pose": "/pose_stamped", "cmd_vel": "/sdk_cmd_vel", "reference_path": "/pct_path",
          "pause": "/scan_planner/pause", "cancel": "/navigation/cancel", "initial_pose": "/initialpose"}
# Processes the LimX stack owns; any survivor means another navigation/LiDAR stack is live.
STACK_PATTERNS = ("[r]slidar_sdk_node", "[f]ast_lio", "[s]can_planner", "[p]ct_planner",
                  "[c]losed_loop_controller", "[l]imx_websocket_cmd_bridge", "/opt/limx/install/bin/[n]avigation_node")
SOURCE_AND_EXEC = 'set +u; source "$0" || exit 97; exec "$@"'


def settings(cfg: dict[str, Any]) -> dict[str, Any]:
    return dict((cfg.get("navigation") or {}).get("ros2") or {})


def clean_env(domain_id: int, extra: dict[str, str] | None = None) -> dict[str, str]:
    """Do not leak the project conda env (PYTHONPATH, LD_LIBRARY_PATH) into ROS processes."""
    env = {key: os.environ[key] for key in ("HOME", "USER", "LOGNAME", "LANG", "LC_ALL", "TERM")
           if key in os.environ}
    env.update(PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin",
               ROS_DOMAIN_ID=str(domain_id), ROS_LOCALHOST_ONLY="0",
               RMW_IMPLEMENTATION="rmw_fastrtps_cpp", PYTHONUNBUFFERED="1")
    env.update(extra or {})
    return env


def stack_processes() -> list[str]:
    found = set()
    for pattern in STACK_PATTERNS:
        result = subprocess.run(["pgrep", "-af", pattern], capture_output=True, text=True, check=False, timeout=10)
        # pgrep -f matches full argv; our bridge's JSON argv names /scan_planner/pause.
        found.update(line for line in result.stdout.splitlines() if str(BRIDGE_SCRIPT) not in line)
    return sorted(found)


class Workspace:
    """Validated paths and options of the external tron2-navigation-ros2 checkout."""

    def __init__(self, cfg: dict[str, Any]) -> None:
        s = settings(cfg)
        self.root = Path(text(s.get("navigation_root", ""), "navigation_root")).expanduser()
        self.ros_setup = Path(s.get("ros_setup", "/opt/ros/humble/setup.bash"))
        self.system_python = Path(s.get("system_python", "/usr/bin/python3"))
        self.domain_id = integer(s.get("domain_id", 26), "domain_id", 0, 232)
        self.startup_timeout = number(s.get("stack_startup_timeout_s", 60), "stack_startup_timeout_s", 5, 300)
        self.stop_timeout = number(s.get("stack_stop_timeout_s", 30), "stack_stop_timeout_s", 5, 120)

    @property
    def launcher(self) -> Path:
        return self.root / "run_fast_lio_navigation_humble.sh"

    def problems(self) -> list[str]:
        required = (self.ros_setup, self.system_python, self.launcher,
                    self.root / "build/native_fast_lio/install/setup.bash")
        problems = [f"Missing file: {path}" for path in required if not path.exists()]
        if not any((self.root / sub / "install/setup.bash").is_file()
                   for sub in ("build/permissive_scan", "SCAN-Planner-ros2-community")):
            problems.append(f"SCAN-Planner is not built: {self.root}/build/permissive_scan")
        return problems

    def require_ready(self) -> None:
        problems = self.problems()
        require(not problems, "Navigation workspace is incomplete (first build it with install.sh full-nx "
                "in tron2-navigation-ros2): " + "; ".join(problems))


class BridgeProcess:
    """Humble-side helper process; one JSON object per line in each direction."""

    def __init__(self, workspace: Workspace, on_message: Callable[[dict[str, Any]], None], *,
                 read_only: bool, node_name: str = "tennis_route_bridge") -> None:
        self._workspace, self._on_message = workspace, on_message
        self._options = {"topics": TOPICS, "read_only": read_only, "node_name": node_name, "frame_id": "map"}
        self._process: subprocess.Popen | None = None
        self._write_lock = threading.Lock()
        self._reader: threading.Thread | None = None
        self.ready = threading.Event()
        self.stderr_tail: list[str] = []

    def start(self, timeout: float = 15.0) -> None:
        require(self._process is None, "bridge already started")
        for path in (self._workspace.ros_setup, self._workspace.system_python):
            require(path.exists(), f"Missing ROS 2 runtime: {path}")
        self._process = subprocess.Popen(
            ["bash", "--noprofile", "--norc", "-c", SOURCE_AND_EXEC, str(self._workspace.ros_setup),
             str(self._workspace.system_python), str(BRIDGE_SCRIPT), json.dumps(self._options)],
            env=clean_env(self._workspace.domain_id), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, text=True, bufsize=1, start_new_session=True)
        self._reader = threading.Thread(target=self._read, name="nav-bridge-reader", daemon=True)
        self._reader.start()
        threading.Thread(target=self._read_stderr, name="nav-bridge-stderr", daemon=True).start()
        if not self.ready.wait(timeout):
            self.close()
            raise RouteError("ROS 2 bridge process is not ready: " + " | ".join(self.stderr_tail[-5:]))

    def _read(self) -> None:
        assert self._process is not None and self._process.stdout is not None
        for line in self._process.stdout:
            try:
                data = json.loads(line)
            except ValueError:
                continue
            if data.get("t") == "ready":
                self.ready.set()
            try:
                self._on_message(data)
            except Exception:
                LOG.exception("Navigation bridge message handling failed")

    def _read_stderr(self) -> None:
        assert self._process is not None and self._process.stderr is not None
        for line in self._process.stderr:
            self.stderr_tail = (self.stderr_tail + [line.rstrip()])[-20:]

    def alive(self) -> bool:
        return self._process is not None and self._process.poll() is None and self.ready.is_set()

    def send(self, command: dict[str, Any]) -> None:
        require(self.alive(), "ROS 2 bridge process exited")
        assert self._process is not None and self._process.stdin is not None
        with self._write_lock:
            self._process.stdin.write(json.dumps(command, allow_nan=False) + "\n")
            self._process.stdin.flush()

    def close(self) -> None:
        process, self._process = self._process, None
        if process is None:
            return
        try:
            if process.poll() is None and process.stdin is not None:
                with self._write_lock:
                    process.stdin.write('{"op":"quit"}\n')
                    process.stdin.flush()
            process.wait(timeout=3)
        except (OSError, subprocess.TimeoutExpired, ValueError):
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)


class NavStack:
    """Owns one run_fast_lio_navigation_humble.sh process group for one localization session."""

    def __init__(self, workspace: Workspace, log_dir: Path) -> None:
        self._workspace, self._log_dir = workspace, log_dir
        self._process: subprocess.Popen | None = None
        self._log: Any = None
        self.log_path: Path | None = None

    def preflight(self) -> None:
        self._workspace.require_ready()
        survivors = stack_processes()
        require(not survivors, "LiDAR/navigation processes are already running; "
                "refusing to start another stack: " + "; ".join(survivors[:3]))

    def start(self, *, localization_pcd: Path, tomogram: Path, obstacle_avoidance: bool,
              profile: dict[str, Any], max_speed: float) -> None:
        require(self._process is None or self._process.poll() is not None, "Navigation stack is already running")
        self.preflight()
        for path in (localization_pcd, tomogram):
            require(path.is_file(), f"Missing map file: {path}")
        speed = min(max_speed, 0.6 if not obstacle_avoidance else 0.8)
        env = clean_env(self._workspace.domain_id, {
            "LOCALIZATION_MAP": str(localization_pcd), "PCT_TOMOGRAM": str(tomogram),
            "CHASSIS_OUTPUT_MODE": "off", "START_PAUSED": "true",
            "ENABLE_LOCAL_OBSTACLE_AVOIDANCE": "true" if obstacle_avoidance else "false",
            "ENABLE_PCT_STAIR_CENTERLINE": "false",
            "CONTROLLER_MAX_LINEAR_SPEED": f"{speed:.3f}",
            "CONTROLLER_MAX_ANGULAR_SPEED": f"{float(profile['max_angular_rps']):.3f}",
            "BASE_YAW_OFFSET_DEG": f"{float(profile['base_yaw_offset_deg']):.3f}",
            "LOCALIZATION_Z_OFFSET": f"{float(profile.get('localization_z_offset_m', 0.0)):.3f}",
            **{str(k): str(v) for k, v in (profile.get("stack_env") or {}).items()},
        })
        self._log_dir.mkdir(parents=True, exist_ok=True)
        self.log_path = self._log_dir / f"nav-stack-{time.strftime('%Y%m%d-%H%M%S')}.log"
        self._log = self.log_path.open("wb")
        self._process = subprocess.Popen(
            ["bash", "--noprofile", "--norc", str(self._workspace.launcher)], cwd=self._workspace.root,
            env=env, stdin=subprocess.DEVNULL, stdout=self._log, stderr=subprocess.STDOUT,
            start_new_session=True)
        LOG.info("Navigation stack PID %s (log %s, obstacle avoidance=%s, speed<=%.2f)",
                 self._process.pid, self.log_path, obstacle_avoidance, speed)

    def alive(self) -> bool:
        return self._process is not None and self._process.poll() is None

    @property
    def exit_code(self) -> int | None:
        return None if self._process is None else self._process.poll()

    def stop(self) -> None:
        process, self._process = self._process, None
        try:
            if process is None or process.poll() is not None:
                return
            # The LimX launcher traps TERM, pauses SCAN and sends zero before stopping its nodes.
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=self._workspace.stop_timeout)
            except subprocess.TimeoutExpired:
                LOG.error("Navigation stack did not exit in time; killing its process group")
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        finally:
            if self._log is not None:
                self._log.close()
                self._log = None
