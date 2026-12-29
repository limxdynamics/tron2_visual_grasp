"""Foreground supervisor: preflight checks, then the route web application.

The web application itself starts and stops the LimX navigation stack per map, so
this launcher never spawns ROS nodes.
"""

from __future__ import annotations

import fcntl
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid
from pathlib import Path
from typing import Any

from navigation.protocol import RouteError, integer, number, require
from navigation.runtime import Workspace, stack_processes
from web.bind import LAN_HOST, LOOPBACK_HOST, validate_web_host


def require_free_port(port: int, host: str = LOOPBACK_HOST) -> None:
    host = validate_web_host(host)
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        # Match the web server's bind policy so closed TCP connections in TIME_WAIT
        # do not look like a running listener during an immediate restart.
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            listener.bind((host, port))
        except OSError as exc:
            raise RouteError(
                f"Port {port} is already in use; stop the existing service normally first "
                "(a second instance will not be started)") from exc


class RouteLauncher:
    def __init__(self, project: Path, config_path: Path, cfg: dict[str, Any], *,
                 allow_motion: bool = True, port: int | None = None,
                 host: str | None = None) -> None:
        self.project, self.config_path, self.cfg = project.resolve(), config_path.resolve(), cfg
        self.workspace = Workspace(cfg)
        ros2 = (cfg.get("navigation") or {}).get("ros2") or {}
        self.port = integer(port if port is not None else (cfg.get("navigation") or {}).get("web_port", 8899),
                            "web port", 1, 65535)
        self.host = validate_web_host(
            host if host is not None else (cfg.get("navigation") or {}).get("web_host", LOOPBACK_HOST)
        )
        self.allow_motion = allow_motion
        self.startup_timeout = number(ros2.get("web_startup_timeout_s", 30), "web startup timeout", 5, 120)
        self.stop_requested = threading.Event()
        self.ready = threading.Event()
        self._web: subprocess.Popen | None = None
        self._log: Any = None
        self.log_dir: Path | None = None
        self._instance_lock: Any = None

    def inspect(self) -> None:
        require_free_port(self.port, self.host)
        self.workspace.require_ready()
        survivors = stack_processes()
        require(not survivors, "LiDAR/navigation processes are already running "
                "(another navigation instance or manual navi.sh): " + "; ".join(survivors[:3]))
        print(f"[Check] Navigation workspace: {self.workspace.root}; no leftover LiDAR/navigation processes")

    def _acquire_lock(self) -> None:
        directory = self.project / "captures/route-start"
        directory.mkdir(parents=True, exist_ok=True)
        lock_path = directory / "launcher.lock"
        require(not lock_path.is_symlink(), "Launcher lock must not be a symlink")
        self._instance_lock = lock_path.open("a")
        try:
            fcntl.flock(self._instance_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RouteError("Another launcher instance is already running; do not start a second") from exc

    def _web_ready(self) -> bool:
        require(self._web is not None, "web process missing")
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{self.port}/native/state", timeout=1) as response:
                data = json.loads(response.read(131073))
        except (urllib.error.URLError, TimeoutError, ConnectionError):
            return False
        require(data.get("process_id") == self._web.pid,
                "The web port belongs to a process not started by this launcher; refusing to take over")
        return bool((data.get("navigation") or {}).get("runtime_ok"))

    def _check_web(self) -> None:
        if self._web is not None and self._web.poll() is not None:
            raise RouteError(f"Web service exited, exit={self._web.returncode}; check {self.log_dir}/web.log")

    def _shutdown_web(self) -> None:
        process = self._web
        if process is None or process.poll() is not None:
            return
        print(f"[Stop] Shutting down web service PID {process.pid} normally "
              "(also stopping its navigation stack); waiting for cleanup; no force-kill", flush=True)
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=120)
        except subprocess.TimeoutExpired as exc:
            raise RouteError(f"Web service PID {process.pid} has not exited; check the physical robot and logs. "
                             "SIGKILL was not sent.") from exc

    def run(self) -> int:
        try:
            self._acquire_lock()
            self.inspect()
            self.log_dir = self.project / "captures/route-start" / (
                time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8])
            self.log_dir.mkdir(mode=0o700)
            print(f"[Start] Log directory: {self.log_dir}", flush=True)
            if self.stop_requested.is_set():
                return 130
            command = [str(self.project / "run.sh"), "route", "--config", str(self.config_path),
                       "--web-port", str(self.port), "--web-host", self.host]
            if self.allow_motion:
                command.append("--allow-motion")
            self._log = (self.log_dir / "web.log").open("wb")
            self._web = subprocess.Popen(command, cwd=self.project,
                                         env=dict(os.environ, TRON2_PYTHON=sys.executable, PYTHONUNBUFFERED="1"),
                                         stdin=subprocess.DEVNULL, stdout=self._log, stderr=subprocess.STDOUT,
                                         start_new_session=True)
            deadline = time.monotonic() + self.startup_timeout
            while not self.stop_requested.wait(0.2):
                self._check_web()
                if self._web_ready():
                    break
                require(time.monotonic() < deadline,
                        f"Timed out waiting for startup readiness: ROS 2 bridge is not ready; "
                        f"check {self.log_dir}/web.log")
            if self.stop_requested.is_set():
                return 130
            self.ready.set()
            if self.host == LAN_HOST:
                print(f"\n[Ready] Web UI (explicitly exposed to the LAN; no authentication/TLS; "
                      "trusted networks only): "
                      f"http://<this-host-IP>:{self.port}/")
            else:
                print(f"\n[Ready] Web UI (local only): http://127.0.0.1:{self.port}/")
                print("For remote access, use SSH port forwarding or explicitly add "
                      "--web-host 0.0.0.0 (no authentication/TLS; trusted networks only).")
            print("Navigation stack and task are not started yet. In the web UI, acquire control, "
                  "select and localize a map (optional obstacle-avoidance switch), draw a route and confirm.")
            print("Keep this terminal open. Stop the task in the web UI before exiting; "
                  "Ctrl+C shuts down the web service and its navigation stack normally.", flush=True)
            while not self.stop_requested.wait(0.5):
                self._check_web()
            return 0
        finally:
            try:
                self._shutdown_web()
            finally:
                if self._log is not None:
                    self._log.close()
                if self._instance_lock is not None:
                    self._instance_lock.close()
