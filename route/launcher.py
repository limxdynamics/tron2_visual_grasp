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
            raise RouteError(f"端口 {port} 已被占用；请先正常退出旧业务，不会另起一份") from exc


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
        require(not survivors, "已有雷达/导航进程在运行（另一份导航或手动 navi.sh）：" + "；".join(survivors[:3]))
        print(f"[Check] 导航工作区：{self.workspace.root}；无残留雷达/导航进程")

    def _acquire_lock(self) -> None:
        directory = self.project / "captures/route-start"
        directory.mkdir(parents=True, exist_ok=True)
        lock_path = directory / "launcher.lock"
        require(not lock_path.is_symlink(), "Launcher lock must not be a symlink")
        self._instance_lock = lock_path.open("a")
        try:
            fcntl.flock(self._instance_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RouteError("已有一键启动器运行；不要启动第二份") from exc

    def _web_ready(self) -> bool:
        require(self._web is not None, "web process missing")
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{self.port}/native/state", timeout=1) as response:
                data = json.loads(response.read(131073))
        except (urllib.error.URLError, TimeoutError, ConnectionError):
            return False
        require(data.get("process_id") == self._web.pid, "网页端口不是本启动器启动的进程；拒绝接管")
        return bool((data.get("navigation") or {}).get("runtime_ok"))

    def _check_web(self) -> None:
        if self._web is not None and self._web.poll() is not None:
            raise RouteError(f"网页业务已退出，exit={self._web.returncode}；查看 {self.log_dir}/web.log")

    def _shutdown_web(self) -> None:
        process = self._web
        if process is None or process.poll() is not None:
            return
        print(f"[Stop] 正常退出网页业务 PID {process.pid}（同时停止它启动的导航栈），等待清理；不会强杀", flush=True)
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=120)
        except subprocess.TimeoutExpired as exc:
            raise RouteError(f"网页业务 PID {process.pid} 尚未退出；请检查实体机器人和日志。没有发送 SIGKILL。") from exc

    def run(self) -> int:
        try:
            self._acquire_lock()
            self.inspect()
            self.log_dir = self.project / "captures/route-start" / (
                time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8])
            self.log_dir.mkdir(mode=0o700)
            print(f"[Start] 日志目录：{self.log_dir}", flush=True)
            if self.stop_requested.is_set():
                return 130
            command = [str(self.project / "run.sh"), "route", "--config", str(self.config_path),
                       "--web-port", str(self.port), "--web-host", self.host]
            if self.allow_motion:
                command.append("--allow-motion")
            self._log = (self.log_dir / "web.log").open("wb")
            self._web = subprocess.Popen(command, cwd=self.project,
                                         env=dict(os.environ, REBOT_PYTHON=sys.executable, PYTHONUNBUFFERED="1"),
                                         stdin=subprocess.DEVNULL, stdout=self._log, stderr=subprocess.STDOUT,
                                         start_new_session=True)
            deadline = time.monotonic() + self.startup_timeout
            while not self.stop_requested.wait(0.2):
                self._check_web()
                if self._web_ready():
                    break
                require(time.monotonic() < deadline, f"启动就绪超时：ROS 2 桥接未就绪；查看 {self.log_dir}/web.log")
            if self.stop_requested.is_set():
                return 130
            self.ready.set()
            if self.host == LAN_HOST:
                print(f"\n[Ready] 网页（已显式开放到局域网，无认证/TLS，仅限可信网络）："
                      f"http://<本机IP>:{self.port}/")
            else:
                print(f"\n[Ready] 网页（仅本机）：http://127.0.0.1:{self.port}/")
                print("远程访问请用 SSH 端口转发，或显式加 --web-host 0.0.0.0（无认证/TLS，仅限可信网络）。")
            print("尚未启动导航栈或任务。请在网页取得控制权、选图定位（可选避障开关）、画线并确认。")
            print("保持此终端。退出前先在网页停止任务；Ctrl+C 正常退出网页业务及其导航栈。", flush=True)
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
