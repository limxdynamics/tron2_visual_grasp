"""ROS 2 route client: follows an operator-drawn route with the LimX navigation stack.

The stack (RoboSense driver, FAST-LIO localization, PCT, SCAN-Planner) runs with its
own chassis bridge disabled. This client publishes the drawn polyline as SCAN's
reference path, owns SCAN's pause flag, and exposes SCAN's velocity output as a
"guard" for RouteMotionGate, which stays the only writer of chassis velocity.
"""

from __future__ import annotations

import copy
import logging
import math
import threading
import time
import uuid
from pathlib import Path
from typing import Any, Callable, Sequence

from . import protocol
from .executor import RouteExecutor, densify
from .protocol import RouteError, require
from .robot_profile import resolve_profile
from .runtime import BridgeProcess, NavStack, Workspace, settings

LOG = logging.getLogger(__name__)
EXECUTING = frozenset(("aligning", "tracking", "dwell"))


class NavRouteClient:
    def __init__(self, cfg: dict[str, Any], files: Any, *, allow_motion: bool = False,
                 transport_factory: Callable[..., Any] | None = None, stack: Any = None,
                 profile: dict[str, Any] | None = None, clock: Callable[[], float] = time.monotonic,
                 log_dir: Path | None = None) -> None:
        s = settings(cfg)
        self._cfg, self.files, self._clock = cfg, files, clock
        self._allow_motion = protocol.boolean(allow_motion, "allow_motion")
        self._workspace = Workspace(cfg) if transport_factory is None or stack is None else None
        self._transport_factory = transport_factory or (
            lambda on_message, read_only: BridgeProcess(self._workspace, on_message, read_only=read_only))
        self._stack = stack if stack is not None else NavStack(self._workspace, log_dir or Path("captures/nav"))
        self._profile = profile
        self._obstacle_default = protocol.boolean(s.get("obstacle_avoidance", True), "obstacle_avoidance")
        self._timeout = protocol.number(s.get("request_timeout_s", 5.0), "request_timeout_s", 0.1, 30)
        self._lease_timeout = protocol.number(s.get("task_lease_timeout_s", 0.75), "task_lease_timeout_s", 0.1, 2)
        self._localization_timeout = protocol.number(s.get("localization_timeout_s", 60), "localization_timeout_s", 1, 300)
        self._startup_timeout = protocol.number(s.get("stack_startup_timeout_s", 60), "stack_startup_timeout_s", 1, 300)
        self._pose_timeout = protocol.number(s.get("pose_timeout_s", 0.5), "pose_timeout_s", 0.1, 5)
        stamp_limit = s.get("pose_stamp_age_limit_s", 0.5)
        self._pose_stamp_limit = None if stamp_limit is None else \
            protocol.number(stamp_limit, "pose_stamp_age_limit_s", 0.05, 5)
        self._cmd_timeout = protocol.number(s.get("cmd_timeout_s", 0.3), "cmd_timeout_s", 0.05, 2)
        self._goal_tolerance = protocol.number(s.get("goal_tolerance_m", 0.3), "goal_tolerance_m", 0.05, 2)
        self._approach_threshold = protocol.number(s.get("approach_threshold_m", 0.5), "approach_threshold_m", 0.05, 5)
        self._rejoin_tolerance = protocol.number(s.get("rejoin_tolerance_m", 0.3), "rejoin_tolerance_m", 0.05, 2)
        self._path_step = protocol.number(s.get("path_step_m", 0.1), "path_step_m", 0.02, 1)
        self._path_z_offset = protocol.number(s.get("path_z_offset_m", 0.0), "path_z_offset_m", -2, 2)
        self._condition = threading.Condition(threading.RLock())
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._transport: Any = None
        self._open = False
        self._read_only = True
        self._context: dict[str, Any] = {"state": "idle", "mode": "localization_only", "map": "", "session": "",
                                         "waiting_for": "start_localization"}
        self._selected_map: str | None = None
        self._obstacle_avoidance: bool | None = None
        self._stack_started = False
        self._initial_pose: tuple[float, float, float] | None = None
        self._initial_sent_at: float | None = None
        self._pose: dict[str, Any] | None = None
        self._pose_at: float | None = None
        self._pose_reject = ""
        self._cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._cmd_at: float | None = None
        self._graph: dict[str, int] = {}
        self._graph_at: float | None = None
        self._bridge_errors: list[str] = []
        self._status = self._empty_status("empty")
        self._executor: RouteExecutor | None = None
        self._speed = 0.0
        self._owned: tuple[str, str, str] | None = None
        self._started = False
        self._motion_authorized = False
        self._task_at: float | None = None
        self._failure = ""
        self.command_log: list[str] = []

    # ---- lifecycle --------------------------------------------------------

    def start(self, *, read_only: bool = True) -> None:
        protocol.boolean(read_only, "read_only")
        require(self._transport is None, "create a new client after close")
        self._transport = self._transport_factory(self._on_message, read_only)
        self._transport.start()
        with self._condition:
            self._read_only, self._open = read_only, True
        self._thread = threading.Thread(target=self._monitor, name="nav-route-health", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        with self._condition:
            if self._owned is not None:
                self._revoke("client closing")
            self._open = False
            self._condition.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=2)
        try:
            if self._stack_started:
                self._stack.stop()
        finally:
            if self._transport is not None:
                self._transport.close()

    # ---- inputs -----------------------------------------------------------

    def _on_message(self, data: dict[str, Any]) -> None:
        with self._condition:
            kind = data.get("t")
            now = self._clock()
            try:
                if kind == "pose":
                    require(data.get("frame") == "map", "pose frame must be map")
                    age = protocol.number(data.get("age"), "pose age", -1e12, 1e12)
                    require(self._pose_stamp_limit is None or -0.05 <= age <= self._pose_stamp_limit,
                            f"stale/future pose ({age:+.3f} s)")
                    x, y, z = (protocol.number(data.get(k), f"pose.{k}", -100000, 100000) for k in "xyz")
                    qx, qy, qz, qw = (protocol.number(v, "quaternion", -2, 2) for v in data.get("q") or ())
                    norm = qx * qx + qy * qy + qz * qz + qw * qw
                    require(norm > 1e-6, "zero quaternion")
                    self._pose = {"x": x, "y": y, "z": z, "frame_id": "map", "age_at_receipt": age,
                                  "orientation_xyzw": [qx, qy, qz, qw],
                                  "tilt": math.acos(max(-1, min(1, 1 - 2 * (qx * qx + qy * qy) / norm))),
                                  "yaw": math.atan2(2 * (qw * qz + qx * qy) / norm, 1 - 2 * (qy * qy + qz * qz) / norm)}
                    self._pose_at, self._pose_reject = now, ""
                elif kind == "cmd":
                    self._cmd = tuple(protocol.number(data.get(k), f"cmd.{k}", -10, 10) for k in ("x", "y", "yaw"))
                    self._cmd_at = now
                elif kind == "graph":
                    self._graph = {k: int(v) for k, v in data.items() if k != "t"}
                    self._graph_at = now
                elif kind == "error":
                    self._bridge_errors = (self._bridge_errors + [str(data.get("message"))])[-10:]
                    LOG.error("Navigation bridge error: %s", data.get("message"))
            except RouteError as exc:
                if kind == "pose" and str(exc) != self._pose_reject:
                    LOG.warning("Dropping navigation pose: %s", exc)
                    self._pose_reject = str(exc)
            self._condition.notify_all()

    # ---- helpers ----------------------------------------------------------

    def _fresh(self, stamp: float | None, timeout: float) -> bool:
        return stamp is not None and 0 <= self._clock() - stamp <= timeout

    def _transport_alive(self) -> bool:
        return self._transport is not None and self._transport.alive()

    def _ready(self) -> bool:
        return (self._context["state"] == "localized" and self._transport_alive() and
                self._stack.alive())

    def _send(self, op: str, **values: Any) -> None:
        require(self._open and not self._read_only, "client is closed or read-only")
        self._transport.send({"op": op, **values})

    def _empty_status(self, state: str, message: str = "") -> dict[str, Any]:
        previous = getattr(self, "_status", None)
        return {"state": state, "message": message or state, "map": self._context["map"],
                "session": self._context["session"], "route_id": "", "leg": "outbound",
                "completed_round_trips": 0, "motion_enabled": self._allow_motion, "execute_motion": False,
                "activation": previous["activation"] if previous else 0,
                "segment": 0, "rejoining_line": False}

    def _publish_path(self, points: Sequence[Sequence[float]]) -> None:
        z = (self._pose or {}).get("z", 0.0) + self._path_z_offset
        dense = densify(points, self._path_step)
        self._send("path", points=[[x, y, z] for x, y in dense])

    def _set_status(self, state: str, message: str) -> None:
        self._status["state"], self._status["message"] = state, message
        if self._executor is not None:
            self._status.update(leg=self._executor.leg, segment=self._executor.segment,
                                completed_round_trips=self._executor.completed_round_trips,
                                rejoining_line=self._executor.rejoining)
        self._condition.notify_all()

    def _log(self, action: str) -> None:
        self.command_log.append(action)
        del self.command_log[:-200]

    def _revoke(self, reason: str) -> None:
        self._failure = reason
        self._task_at = None
        if self._open and not self._read_only and self._transport_alive():
            try:
                self._send("pause", value=True)
                self._send("cancel")
            except Exception:
                LOG.exception("Could not pause navigation while revoking route")
        self._owned = None
        self._executor = None
        self._started = False
        self._motion_authorized = False
        self._status = self._empty_status("empty", reason)
        LOG.error("Route authority revoked: %s", reason)
        self._condition.notify_all()

    def _matches_owned(self) -> bool:
        return (self._owned is not None and self._ready() and
                (self._context["map"], self._context["session"]) == self._owned[:2] and
                protocol.identity(self._status, empty=True) == self._owned)

    def _profile_now(self) -> dict[str, Any]:
        if self._profile is None:
            self._profile = resolve_profile(self._cfg)
            LOG.info("Robot profile %s (accid=%s)", self._profile["type"], self._profile.get("accid"))
        return self._profile

    # ---- health -----------------------------------------------------------

    def _tick(self) -> None:
        with self._condition:
            if not self._open:
                return
            if not self._transport_alive():
                if self._owned is not None:
                    self._revoke("ROS 2 bridge process exited")
                self._failure = self._failure or "ROS 2 bridge process exited"
                return
            # Before NavStack.start() returns there is no process yet; that is not an exit.
            if self._context["state"] != "idle" and self._stack_started and not self._stack.alive():
                code = self._stack.exit_code
                if self._owned is not None:
                    self._revoke(f"Navigation stack exited (exit={code})")
                self._context = {"state": "idle", "mode": "localization_only", "map": "", "session": "",
                                 "waiting_for": "start_localization"}
                self._stack_started = False
                self._failure = f"Navigation stack exited (exit={code}); see {getattr(self._stack, 'log_path', '')}"
                return
            if self._context["state"] == "localizing" and self._context["waiting_for"] == "pose":
                if self._fresh(self._pose_at, self._pose_timeout):
                    self._context.update(state="localized", session=uuid.uuid4().hex[:12], waiting_for="none")
                    self._status = self._empty_status("empty")
                    self._condition.notify_all()
                elif self._initial_pose is not None and not self._fresh(self._initial_sent_at, 3.0):
                    x, y, yaw = self._initial_pose
                    self._send("initial_pose", x=x, y=y, yaw=yaw)
                    self._initial_sent_at = self._clock()
            if self._owned is None:
                return
            if not self._matches_owned():
                self._revoke("Localization session or route identity changed; confirm the route again")
                return
            if self._task_at is not None and not self._fresh(self._task_at, self._lease_timeout):
                self._revoke("Task supervisor lease expired; confirm the route again")
                return
            state = self._status["state"]
            if state not in EXECUTING or self._executor is None:
                return
            if not self._fresh(self._pose_at, self._pose_timeout):
                self._revoke(
                    f"Localization pose not updated for over {self._pose_timeout:.2f} s (route state: {state})")
                return
            if self._motion_authorized:
                problem = self._guard_problem()
                if problem:
                    self._revoke(f"Chassis velocity source unavailable: {problem}")
                    return
            action, path = self._executor.update(self._pose)
            if action == "path":
                self._publish_path(path)
                if self._motion_authorized:
                    self._send("pause", value=False)
                self._set_status("tracking", "Executing the confirmed route")
            elif action == "dwell":
                if state != "dwell":
                    self._send("pause", value=True)
                    self._set_status("dwell", "Endpoint dwell")
            elif action == "done":
                self._send("pause", value=True)
                self._set_status("completed", "Route completed")
            else:
                self._set_status(state, self._status["message"])

    def _monitor(self) -> None:
        while not self._stop.wait(0.05):
            try:
                self._tick()
            except Exception as exc:
                LOG.exception("Navigation route health monitor failed")
                with self._condition:
                    self._revoke(f"health monitor failed: {exc}")

    # ---- localization -----------------------------------------------------

    def list_maps(self) -> list[str]:
        return self.files.maps()

    def activate_map(self, map_name: str) -> None:
        name = self.files.map_name(map_name)
        self.files.nav_entry(name)
        with self._condition:
            require(self._owned is None, "Stop the current route before switching maps")
            self._selected_map = name

    def start_localization_only(self, map_name: str, *, timeout_s: float | None = None,
                                initial_pose: Sequence[float] | None = None,
                                obstacle_avoidance: bool | None = None) -> None:
        """Start the stack for this map, send the initial pose and wait for a localized pose."""
        name = self.files.map_name(map_name)
        avoidance = self._obstacle_default if obstacle_avoidance is None else \
            protocol.boolean(obstacle_avoidance, "obstacle_avoidance")
        pose = self._initial_pose_value(initial_pose)
        entry = self.files.nav_entry(name)
        profile = self._profile_now()
        with self._condition:
            require(self._open and not self._read_only, "client is closed or read-only")
            require(self._selected_map == name, "activate the requested map with this client first")
            require(self._owned is None, "Stop the current route first")
        if self._stack.alive():
            self.stop_localization()
        with self._condition:
            self._failure = ""
            self._pose = self._pose_at = None
            self._context = {"state": "localizing", "mode": "localization_only", "map": name, "session": "",
                             "waiting_for": "stack"}
            self._obstacle_avoidance = avoidance
        try:
            self._stack.start(localization_pcd=entry["localization_pcd"], tomogram=entry["tomogram"],
                              obstacle_avoidance=avoidance, profile=profile,
                              max_speed=float(profile["max_linear_mps"]))
        except Exception as exc:
            with self._condition:
                self._context = {"state": "idle", "mode": "localization_only", "map": "", "session": "",
                                 "waiting_for": "start_localization"}
                self._failure = f"Navigation stack failed to start: {exc}"
                self._condition.notify_all()
            raise
        with self._condition:
            self._stack_started = True
        self._log("start_localization")
        deadline = self._clock() + self._startup_timeout
        with self._condition:
            while not self._stack_endpoints_ready():
                require(self._stack.alive(),
                        f"Navigation stack failed to start; see {getattr(self._stack, 'log_path', '')}")
                remaining = deadline - self._clock()
                require(remaining > 0,
                        "Navigation stack did not publish localization/control topics before timeout; "
                        "see the navigation log")
                self._condition.wait(min(remaining, 0.1))
            self._send("pause", value=True)
            self._context["waiting_for"] = "pose"
            self._initial_pose, self._initial_sent_at = pose, None
        self.wait_localized(timeout_s if timeout_s is not None else self._localization_timeout)

    def _stack_endpoints_ready(self) -> bool:
        graph = self._graph if self._fresh(self._graph_at, 2.0) else {}
        return (graph.get("pose_publishers", 0) >= 1 and graph.get("initial_pose_subscribers", 0) >= 1 and
                graph.get("pause_subscribers", 0) >= 1 and graph.get("cmd_publishers", 0) >= 1)

    def _initial_pose_value(self, value: Sequence[float] | None) -> tuple[float, float, float]:
        if value is None:
            value = (settings(self._cfg).get("default_initial_pose") or [0.0, 0.0, 0.0])
        require(isinstance(value, (list, tuple)) and len(value) == 3, "initial_pose must be [x, y, yaw]")
        x, y = (protocol.number(v, "initial pose", -100000, 100000) for v in value[:2])
        return x, y, protocol.number(value[2], "initial yaw", -2 * math.pi, 2 * math.pi)

    def wait_localized(self, timeout_s: float) -> None:
        deadline = self._clock() + timeout_s
        with self._condition:
            while self._context["state"] != "localized":
                require(self._context["state"] == "localizing", self._failure or "Localization stopped")
                remaining = deadline - self._clock()
                require(remaining > 0, "Localization did not converge: set the robot's current initial pose "
                        "(position and heading) on the map and retry")
                self._condition.wait(min(remaining, 0.1))

    def set_initial_pose(self, initial_pose: Sequence[float]) -> None:
        pose = self._initial_pose_value(initial_pose)
        with self._condition:
            require(self._owned is None, "Cannot reset the initial pose while a route is executing; stop the route first")
            require(self._context["state"] in ("localizing", "localized"), "Start localization first")
            self._initial_pose, self._initial_sent_at = pose, None
            if self._context["state"] == "localized":
                self._context.update(state="localizing", waiting_for="pose", session="")
                self._pose = self._pose_at = None
            self._log("initial_pose")
        self.wait_localized(self._localization_timeout)

    def stop_localization(self) -> None:
        with self._condition:
            require(self._owned is None, "Stop the current route first")
            self._context = {"state": "idle", "mode": "localization_only", "map": "", "session": "",
                             "waiting_for": "start_localization"}
            self._pose = self._pose_at = None
            self._initial_pose = None
        self._stack.stop()
        self._stack_started = False
        self._log("stop_localization")

    # ---- route ------------------------------------------------------------

    def load_route(self, points: Sequence[Sequence[float]], *, speed: float,
                   return_to_start: bool = True, round_trips: int = 0,
                   endpoint_dwell: float = 1.0) -> dict[str, Any]:
        options = protocol.route_options(points, speed, return_to_start, round_trips, endpoint_dwell)
        profile = self._profile_now()
        limit = float(profile["max_linear_mps"])
        if not self._obstacle_avoidance:
            limit = min(limit, 0.6)
        require(options["speed"] <= limit + 1e-9,
                f"{profile['type']} {'without obstacle avoidance: ' if not self._obstacle_avoidance else ''}"
                f"route speed limit {limit:.2f} m/s")
        with self._condition:
            require(self._open and not self._read_only, "client is closed or read-only")
            require(self._owned is None, "stop existing route/operation first")
            require(self._ready() and self._fresh(self._pose_at, self._pose_timeout),
                    "fresh localization and navigation stack required")
            self._owned = (self._context["map"], self._context["session"], uuid.uuid4().hex)
            self._executor = RouteExecutor(options, goal_tolerance=self._goal_tolerance,
                                           approach_threshold=self._approach_threshold,
                                           rejoin_tolerance=self._rejoin_tolerance, clock=self._clock)
            self._speed = options["speed"]
            self._started = False
            self._motion_authorized = False
            self._failure = ""
            self._task_at = None
            self._status = {**self._empty_status("ready", "Route loaded; not started"),
                            "map": self._owned[0], "session": self._owned[1], "route_id": self._owned[2]}
            self._log("load")
            return copy.deepcopy(self._status)

    def renew_task_lease(self) -> None:
        with self._condition:
            require(self._open and not self._read_only and self._matches_owned(), "no fresh owned route to renew")
            require(not self._failure and self._status["state"] not in ("fault", "completed"),
                    "route has faulted/completed; cannot renew")
            if self._task_at is not None and not self._fresh(self._task_at, self._lease_timeout):
                self._revoke("task supervisor lease expired before renewal")
                raise RouteError("expired task lease cannot be renewed; confirm a new route")
            self._task_at = self._clock()

    def start_route(self, *, execute_motion: bool = False) -> dict[str, Any]:
        protocol.boolean(execute_motion, "execute_motion")
        require(not execute_motion or self._allow_motion, "real motion requires explicit --allow-motion")
        with self._condition:
            require(self._matches_owned() and self._status["state"] == "ready" and not self._started,
                    "start requires this client's ready route")
            require(not self._failure and self._fresh(self._pose_at, self._pose_timeout),
                    "fresh real pose and healthy route required")
            if execute_motion:
                problem = self._guard_problem()
                require(not problem, f"Chassis velocity source unavailable: {problem}")
            self._motion_authorized = execute_motion
            self._publish_path(self._executor.begin(self._pose))
            self._send("pause", value=not execute_motion)
            self._status.update(execute_motion=execute_motion, activation=self._status["activation"] + 1)
            self._started = True
            self._set_status("tracking", "Executing the entire confirmed route")
            self._log("start")
            return copy.deepcopy(self._status)

    def pause_route(self) -> dict[str, Any]:
        with self._condition:
            require(self._matches_owned() and self._status["state"] in EXECUTING,
                    "pause requires this client's executing route")
            self._send("pause", value=True)
            self._set_status("paused", "Route paused")
            self._log("pause")
            return copy.deepcopy(self._status)

    def resume_route(self) -> dict[str, Any]:
        with self._condition:
            require(self._matches_owned() and self._started and self._status["state"] == "paused",
                    "resume requires this client's paused route; faults need new confirmation")
            require(not self._failure and self._fresh(self._pose_at, self._pose_timeout),
                    "fresh pose and healthy route required")
            if self._motion_authorized:
                problem = self._guard_problem()
                require(not problem, f"Chassis velocity source unavailable: {problem}")
            executor = self._executor
            if executor.dwelling_until is not None:
                executor.dwelling_until = self._clock()
            self._publish_path(executor.rejoin(self._pose))
            self._send("pause", value=not self._motion_authorized)
            self._status["activation"] += 1
            self._set_status("tracking", "Continuing on the original route, direction and segment")
            self._log("resume")
            return copy.deepcopy(self._status)

    def stop_route(self) -> dict[str, Any]:
        with self._condition:
            require(self._owned is not None, "no owned route to stop")
            if self._transport_alive():
                self._send("pause", value=True)
                self._send("cancel")
            self._owned = None
            self._executor = None
            self._started = False
            self._motion_authorized = False
            self._task_at = None
            self._status = self._empty_status("empty", "Route stopped")
            self._log("stop")
            return copy.deepcopy(self._status)

    # ---- outputs ----------------------------------------------------------

    def _guard_problem(self) -> str:
        if not self._transport_alive():
            return "ROS 2 bridge process is not running"
        if self._context["state"] != "localized" or not self._stack.alive():
            return "Navigation stack is not ready for localization"
        graph = self._graph if self._fresh(self._graph_at, 2.0) else {}
        if graph.get("cmd_publishers", 0) < 1:
            return "SCAN controller is not publishing /sdk_cmd_vel"
        if graph.get("cmd_subscribers", 1) > 1:
            return "Another /sdk_cmd_vel subscriber detected (possibly the LimX chassis bridge); refusing dual-path drive"
        return ""

    def _guard(self) -> dict[str, Any]:
        status = self._status
        owned = (self._owned is not None and self._motion_authorized and status["execute_motion"] and
                 status["state"] in EXECUTING)
        fresh = self._fresh(self._cmd_at, self._cmd_timeout)
        linear = lateral = angular = 0.0
        if owned and fresh and status["state"] != "dwell":
            profile = self._profile or {}
            x, y, yaw = self._cmd
            linear = max(-float(profile.get("max_reverse_mps", 0.0)), min(self._speed, x))
            if profile.get("allow_lateral"):
                lateral = max(-self._speed, min(self._speed, y))
            limit = float(profile.get("max_angular_rps", 0.3))
            angular = max(-limit, min(limit, yaw))
        return {"bridge_enabled": True, "motion_enabled": self._allow_motion, "owned": owned,
                "map": status["map"], "session": status["session"], "route_id": status["route_id"],
                "activation": status["activation"], "linear": linear, "lateral": lateral, "angular": angular,
                "reason": "" if not owned or fresh else "SCAN velocity output timed out; treating it as zero",
                "cmd_age_s": None if self._cmd_at is None else self._clock() - self._cmd_at}

    def snapshot(self) -> dict[str, Any]:
        with self._condition:
            now = self._clock()
            transport = self._transport_alive()
            problem = self._guard_problem()
            return copy.deepcopy({
                "connected": self._open and transport, "read_only": self._read_only,
                "motion_allowed": self._allow_motion and not problem,
                "runtime_ok": self._open and transport, "manager_online": self._stack.alive(),
                "clock_ready": self._open and transport,
                "clock_error": "" if transport else "ROS 2 bridge process is not running",
                "guard": self._guard(), "guard_fresh": transport and self._ready(),
                "guard_age_s": 0.0, "guard_problem": problem,
                "context": self._context, "context_ready": self._ready(),
                "status": self._status, "status_fresh": transport and self._open,
                "pose": self._pose, "pose_fresh": self._fresh(self._pose_at, self._pose_timeout),
                "pose_age_s": None if self._pose_at is None else now - self._pose_at,
                "pose_reject": self._pose_reject,
                "owned_route": self._owned, "pending": None, "fault": self._failure,
                "obstacle_avoidance": self._obstacle_avoidance if self._obstacle_avoidance is not None
                else self._obstacle_default,
                "robot_type": (self._profile or {}).get("type"),
                "initial_pose": self._initial_pose, "graph": self._graph,
                "stack_log": str(getattr(self._stack, "log_path", "") or ""),
                "bridge_errors": self._bridge_errors,
            })
