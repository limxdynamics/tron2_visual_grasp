"""Whole-route patrol and in-place pickup over ROS 2 navigation, with explicit SDK handoff."""

from __future__ import annotations

import copy
import logging
import secrets
import threading
import time
from pathlib import Path
from typing import Any, Callable

from navigation.client import EXECUTING
from navigation.protocol import RouteError, boolean, identity, number, require
from .court_scan import validate_layout
from .motion import GatedRobot, RouteMotionGate
from .pick_region import pick_polygon
from .pickup import RouteCorridor, pickup_settings
from .settings import RouteSettings

LOG = logging.getLogger(__name__)


class NativeRouteMission:
    def __init__(self, client: Any, files: Any, backend_factory: Callable, console: Any,
                 cfg: dict[str, Any], *, clock: Callable[[], float] = time.monotonic,
                 config_path: Path | None = None, detector_ready: Callable[[], bool] | None = None,
                 scanner: Callable[[dict[str, Any], Callable[[], bool]], dict[str, Any]] | None = None) -> None:
        self.client, self.files, self._factory, self.console, self.cfg = client, files, backend_factory, console, cfg
        self._clock = clock
        self._detector_ready = detector_ready
        self._scanner = scanner
        self._scan: dict[str, Any] | None = None
        self.settings = RouteSettings(cfg, config_path)
        native = (cfg.get("navigation") or {}).get("ros2") or {}
        self._handoff_timeout = number(native.get("handoff_timeout_s", 8), "handoff timeout", 1, 30)
        self._phase_timeout = number(native.get("pickup_timeout_s", 600), "pickup timeout", 10, 1800)
        self._browser_heartbeat_required = boolean(
            native.get("browser_heartbeat_required", True), "browser_heartbeat_required")
        self._lock = threading.RLock()
        self._operations = threading.Lock()
        self._stop = threading.Event()
        self._pause = threading.Event()
        self._closed = threading.Event()
        self._worker: threading.Thread | None = None
        self._supervisor = threading.Thread(target=self._supervise, name="route-task-supervisor", daemon=True)
        self._state, self._message, self._fault = "IDLE", "Waiting for map selection and route confirmation", ""
        self._owner: str | None = None
        self._browser_at = 0.0
        self._browser_detached = False
        self._draft: dict[str, Any] | None = None
        self._confirmed = False
        self._motion = False
        self._backend: Any = None
        self._gate: RouteMotionGate | None = None
        self._picks = 0
        self._phase_since = clock()
        pickup_cfg = (cfg.get("navigation") or {}).get("route_pickup") or {}
        self._manual_half_width = (pickup_settings(cfg)["half_width_m"]
                                   if boolean(pickup_cfg.get("enabled", False), "route_pickup.enabled") else None)
        self._corridor: RouteCorridor | None = None
        self._supervisor.start()

    def _set(self, state: str, message: str) -> None:
        with self._lock:
            self._state, self._message, self._phase_since = state, message, self._clock()
        self.console.add_event(f"{state}: {message}", "err" if state == "FAULT" else "info")

    def claim(self) -> str:
        with self._lock:
            require(self._owner is None or
                    (self._clock() - self._browser_at > 2 and
                     (not self._browser_heartbeat_required or (not self.running and not self._confirmed))),
                    "Another page holds task control; release or stop it there and wait for disconnect")
            self._owner = secrets.token_urlsafe(24)
            self._browser_at = self._clock()
            self._browser_detached = False
            return self._owner

    def heartbeat(self, token: str) -> None:
        with self._lock:
            require(bool(token) and token == self._owner, "This page does not have control")
            if self._browser_heartbeat_required and self._clock() - self._browser_at > 2:
                self._fault_stop("Page control lease expired; the task must be confirmed again")
                raise RouteError("Page heartbeat timed out")
            self._browser_at = self._clock()
            self._browser_detached = False

    def _check_owner(self, token: str) -> None:
        require(bool(token) and token == self._owner and self._clock() - self._browser_at <= 2,
                "Acquire page control and keep the heartbeat active first")

    @property
    def running(self) -> bool:
        return self._worker is not None and self._worker.is_alive()

    def _abort(self) -> bool:
        return self._stop.is_set() or self._pause.is_set() or bool(self._fault)

    def _fault_stop(self, message: str) -> None:
        with self._lock:
            if not self._fault:
                self._fault = message
                self._set("FAULT", message)
            self._stop.set()
            gate = self._gate
        if gate is not None:
            try:
                gate.interrupt()
            except Exception:
                LOG.exception("Unable to send task fault zero")

    def _supervise(self) -> None:
        while not self._closed.wait(0.1):
            try:
                with self._lock:
                    active = self.running or self._confirmed
                    expired = self._clock() - self._browser_at > 2
                    phase_expired = self._state in ("PREPARING", "PICKING", "RECOVERING") and \
                        self._clock() - self._phase_since > self._phase_timeout
                if not active:
                    continue
                if self._stop.is_set():
                    if not self.running:
                        self._release_route()
                        self._confirmed = False
                    continue
                if expired:
                    if self._browser_heartbeat_required:
                        self._fault_stop("Page heartbeat timed out; automatic recovery disabled")
                    else:
                        with self._lock:
                            if not self._browser_detached:
                                self._browser_detached = True
                                self.console.add_event(
                                    "Page disconnected; the task continues on this host. Reopen to acquire control; "
                                    "device-loss stop protection remains active",
                                    "warn")
                if phase_expired:
                    self._fault_stop("Task phase timed out; automatic recovery disabled")
                snap = self.client.snapshot()
                if snap["fault"] or not snap["context_ready"] or not snap["status_fresh"]:
                    self._fault_stop(snap["fault"] or "Localization/route status lease expired")
                if self._gate is not None and self._gate.fault:
                    self._fault_stop(self._gate.fault)
                if self._stop.is_set():
                    continue  # the next tick releases the route once the worker exits
                if snap["status"].get("state") != "completed":
                    self.client.renew_task_lease()
                if self._gate is not None:
                    self._gate.renew()
            except Exception as exc:
                LOG.exception("Native task supervisor failed")
                self._fault_stop(str(exc))

    def _wrapper(self, robot: Any) -> GatedRobot:
        expected = self.client.snapshot()["robot_type"]
        require(robot.chassis_type == expected, "Navigation and pickup chassis identities do not match; stopping the task")
        gate = RouteMotionGate(self.client, robot.set_base_twist, lambda: robot.is_running,
                               corridor=self._corridor)
        with self._lock:
            self._gate = gate
        gate.start()
        return GatedRobot(robot, gate)

    def _wait_guard_released(self, *, paused: bool) -> None:
        deadline = self._clock() + self._handoff_timeout
        while self._clock() < deadline:
            require(not self._stop.is_set(), self._fault or "Task stopped")
            snap = self.client.snapshot()
            require(not snap["fault"] and snap["context_ready"] and snap["status_fresh"],
                    snap["fault"] or "Localization/execution status is invalid")
            guard = snap["guard"]
            status = snap["status"]
            released = (snap["guard_fresh"] and guard.get("bridge_enabled") and not guard.get("owned") and
                        identity(guard, empty=True) == identity(status, empty=True) and
                        guard.get("activation") == status.get("activation"))
            if (not paused or status["state"] == "paused") and released:
                return
            time.sleep(0.05)
        raise RouteError("Could not confirm the guard released chassis output; refusing to switch chassis control")

    def _pause_route(self) -> None:
        if self._gate is not None:
            self._gate.select("hold")
        state = self.client.snapshot()["status"].get("state")
        if state in EXECUTING:
            self.client.pause_route()
        require(self.client.snapshot()["status"].get("state") == "paused", "Route did not enter the paused state")
        if self._motion:
            self._wait_guard_released(paused=True)

    def _resume_route(self) -> None:
        require(not self._abort(), self._fault or "Task paused or stopped")
        if self._motion:
            self._wait_guard_released(paused=True)
            require(self._backend is not None, "Pickup backend is unavailable")
            self._backend.on_state("PATROL")
            require(not self._abort(), "Resume cancelled by the operator")
        self.client.resume_route()
        if self._gate is not None:
            require(not self._abort(), "Resume cancelled by the operator")
            self._gate.select("route")
        self._set("PATROL" if self._motion else "DRY_RUN", "Continuing on the original route, direction and segment")

    def _manual_pause(self) -> None:
        self._pause_route()
        self._set("PAUSED", "Manually paused; explicit resume in the web UI is required")
        while self._pause.is_set() and not self._stop.wait(0.05):
            pass
        if not self._stop.is_set():
            self._resume_route()

    def _run(self) -> None:
        try:
            if self._motion:
                self._set("PREPARING", "Operator authorized; initializing camera and motion interfaces")
                self._backend = self._factory(self._wrapper, self._abort)
                if self._corridor is not None:
                    self._backend.configure_route_pickup(self.client, self._corridor)
                require(not self._stop.is_set(), "Preparation cancelled")
                require(self._gate is not None, "Pickup backend did not install the chassis motion gate")
                self._gate.select("hold")
                self._wait_guard_released(paused=False)
            self.client.renew_task_lease()
            self.client.start_route(execute_motion=self._motion)
            require(not self._stop.is_set(), "Start cancelled")
            if self._gate is not None and not self._pause.is_set():
                self._gate.select("route")
            self._set("PATROL" if self._motion else "DRY_RUN", "Executing the entire confirmed route")
            frames = 0
            active_s = frame_wait_s = detect_s = 0.0
            court_scan = self._corridor is not None and self._corridor.area is not None
            while not self._stop.is_set():
                if self._pause.is_set():
                    self._manual_pause()
                    continue
                cycle_start = self._clock()
                snap = self.client.snapshot()
                require(not snap["fault"], snap["fault"])
                status = snap["status"]
                if status.get("state") == "completed":
                    self._set("COMPLETED", "Route completed")
                    break
                scan_ready = (self._corridor is None or
                              (court_scan and status.get("state") in EXECUTING) or
                              (status.get("state") == "tracking" and status.get("leg") in ("outbound", "return")
                               and not status.get("rejoining_line", False)))
                frame = self._backend.scan_frame() if self._motion and scan_ready else None
                if frame is None:
                    self._stop.wait(0.05)
                    continue
                frames += 1
                active_s += self._clock() - cycle_start
                frame_wait_s += frame.frame_wait_s
                detect_s += frame.detect_s
                if active_s >= 1.0:
                    LOG.info("[RouteScan] frames=%d fps=%.1f frame_wait_ms=%.1f detect_ms=%.1f cycle_ms=%.1f",
                             frames, frames / active_s, 1000 * frame_wait_s / frames,
                             1000 * detect_s / frames, 1000 * active_s / frames)
                    frames = 0
                    active_s = frame_wait_s = detect_s = 0.0
                if frame.confirmed:
                    if self._abort() or self.client.snapshot()["status"].get("state") == "completed":
                        continue
                    self._set("YIELDING", "Tennis ball found; pausing the route and confirming stop")
                    self._pause_route()
                    if self._abort():
                        continue
                    if self._corridor is not None:
                        scope = "current view" if court_scan else "original route corridor"
                        self._set("PICKING", f"Approaching and dropping balls nearest-first within the {scope}")
                        count = self._backend.collect_nearest_batch(self._abort, self._record_collection)
                    else:
                        self._gate.select("vision")
                        self._set("PICKING", "Visual approach, squat, grasp and drop, stow arm and stand")
                        count = self._backend.approach_and_collect(should_abort=self._abort, single_pick=False)
                        self._record_collection(count)
                    self._gate.select("hold")
                    if self._stop.is_set():
                        break
                    if self._pause.is_set():
                        continue
                    self._set("RECOVERING", f"Completed {count} drops this cycle; returning to the original route")
                    self._resume_route()
        except Exception as exc:
            LOG.exception("Native route task failed")
            if not self._stop.is_set() or self._fault:
                self._fault_stop(str(exc))
        finally:
            self._stop.set()
            if self._gate is not None:
                try:
                    self._gate.close()
                except Exception:
                    LOG.exception("Motion gate cleanup failed")
                    self._fault_stop("Failed to confirm chassis stop")
            try:
                self._release_route()
            except Exception:
                LOG.exception("Native route stop failed; permission will expire")
                self._fault_stop("Route stop acknowledgment failed")
            if self._backend is not None:
                try:
                    self._backend.close()
                except Exception:
                    LOG.exception("Pickup backend cleanup failed")
                    self._fault_stop("Pickup resource cleanup failed")
            with self._lock:
                self._backend, self._gate = None, None
                self.settings.clear_applied()
                self._confirmed = False
                if not self._fault and self._state != "COMPLETED":
                    self._set("STOPPED", "Task stopped; running it again requires route re-confirmation")

    def _release_route(self) -> None:
        if self.client.snapshot()["owned_route"] is not None:
            self.client.stop_route()

    def _record_collection(self, count: int) -> None:
        with self._lock:
            self._picks += count
        if self._corridor is not None and count:
            self.console.add_event(
                f"Completed {count} drops; continuing to search for the nearest pickable tennis ball", "ok")

    def _localize(self, data: dict[str, Any]) -> None:
        snap = self.client.snapshot()
        require(not snap.get("offline"), "Offline preview cannot start localization")
        require(not self._confirmed, "Stop the confirmed route first")
        name = self.files.map_name(data["map"])
        avoidance = data.get("obstacle_avoidance")
        require(avoidance is None or type(avoidance) is bool, "obstacle_avoidance must be a boolean")
        if (snap["context_ready"] and snap["context"]["map"] == name and
                avoidance in (None, snap["obstacle_avoidance"]) and data.get("initial_pose") is None):
            self._set("IDLE", "Using the existing localization session; not restarting")
            return
        enabled = snap["obstacle_avoidance"] if avoidance is None else avoidance
        self._set("LOCALIZING", f"Starting navigation and localization for map {name} "
                                 f"(obstacle avoidance {'ON' if enabled else 'OFF'})")
        try:
            self.client.activate_map(name)
            self.client.start_localization_only(name, initial_pose=data.get("initial_pose"),
                                                obstacle_avoidance=avoidance)
        except Exception:
            self._set("IDLE", "Localization not ready; set the robot's initial pose on the map and retry")
            raise
        self._set("IDLE", "Localization ready; draw a route")

    def _confirm(self, draft: dict[str, Any]) -> None:
        require(self._detector_ready is None or self._detector_ready(),
                "YOLO is warming up; confirm the route once warm-up completes")
        snap = self.client.snapshot()
        require(snap["context_ready"] and snap["context"]["map"] == draft["map"],
                "Route map does not match the current localization-only map")
        self._stop.clear()
        self._pause.clear()
        self._fault = ""
        self.client.load_route(**{k: v for k, v in draft.items() if k not in ("map", "pick_area")})
        if self._stop.is_set():
            self.client.stop_route()
            raise RouteError("Route confirmation was cancelled by a stop request")
        self._confirmed = True
        self.client.renew_task_lease()
        self._set("READY", "Route confirmed; motion has not started")

    def _start_task(self, data: dict[str, Any]) -> None:
        draft = self._draft
        if not self._confirmed or self._fault or draft is None:
            raise RouteError("Confirm the route first")
        motion = data.get("execute_motion")
        require(type(motion) is bool, "execute_motion must be a boolean")
        if motion:
            require(data.get("confirmation") == "CONFIRM", "Real-robot tasks require explicit confirmation")
            snap = self.client.snapshot()
            require(snap["motion_allowed"], "Real motion requires --allow-motion and a ready navigation velocity source: " +
                    str(snap.get("guard_problem") or ""))
        corridor = None
        if draft.get("pick_area") is not None or self._manual_half_width is not None:
            corridor = RouteCorridor.from_draft(draft, self.cfg)
            if motion:
                corridor.check_start(self.client.snapshot())
        self._corridor = corridor
        self._motion = motion
        self._stop.clear()
        self._pause.clear()
        self._worker = threading.Thread(target=self._run, name="native-route-task", daemon=True)
        self._worker.start()

    def dispatch(self, action: str, data: dict[str, Any], token: str) -> dict[str, Any]:
        with self._lock:
            self._check_owner(token)
        if action in ("stop", "pause"):
            (self._stop if action == "stop" else self._pause).set()
            if self._gate is not None:
                self._gate.interrupt(pause=action == "pause")
            if not self.running and action == "stop":
                self._release_route()
                self._confirmed = False
                self._set("STOPPED", "Route stopped")
            return self.snapshot()
        if action == "resume":
            require(self._state == "PAUSED" and self.running, "Task is not manually paused")
            require(not self._motion or data.get("confirmation") == "CONFIRM",
                    "Resuming real motion requires explicit confirmation")
            require(not self._fault, self._fault)
            self._pause.clear()
            return self.snapshot()
        require(self._operations.acquire(blocking=False), "Another settings operation is in progress")
        try:
            if action in ("settings", "settings-save"):
                result = self.settings.apply(data) if action == "settings" else self.settings.save(data)
                self.console.add_event(
                    f"Settings v{result['revision']} " +
                    ("submitted; each group takes effect at its next activation boundary"
                     if action == "settings" else "saved to config (comments preserved)"),
                    "ok")
                return result
            require(not self.running, "Cannot edit the route or switch maps while a task is running")
            if action == "localize":
                self._localize(data)
            elif action == "initial_pose":
                require(not self._confirmed, "Stop the confirmed route first")
                self._set("LOCALIZING", "Initial pose sent; waiting for point-cloud matching")
                try:
                    self.client.set_initial_pose(data.get("pose"))
                except Exception:
                    self._set("IDLE", "Localization did not converge; check the initial pose and retry")
                    raise
                self._set("IDLE", "Localization ready; draw a route")
            elif action == "stop_localization":
                require(not self._confirmed, "Stop the route first")
                self.client.stop_localization()
                self._set("IDLE", "Localization started by this client has stopped")
            elif action in ("draft", "confirm", "save"):
                require(not self._confirmed, "Stop the confirmed route before making changes")
                draft = self.files.validate_draft(data)
                self._draft = draft
                if action == "save":
                    self.files.save(draft)
                elif action == "confirm":
                    self._confirm(draft)
            elif action == "load":
                require(not self._confirmed, "Stop the confirmed route first")
                self._draft = self.files.load(data["map"])
            elif action == "layout":
                return {"layout": self.files.load_layout(self.files.map_name(data["map"]))}
            elif action == "scan":
                self._scan_court(data)
            elif action == "start":
                self._start_task(data)
            elif action == "release":
                require(not self._confirmed, "Stop the route before releasing the page")
                self._owner = None
            else:
                raise RouteError("Unknown action")
            return self.snapshot()
        except Exception as exc:
            self.console.add_event(str(exc), "err", toast=True)
            raise
        finally:
            self._operations.release()

    def _scan_court(self, data: dict[str, Any]) -> None:
        require(self._scanner is not None, "Offline preview cannot run a whole-court scan")
        require(not self._confirmed, "Stop the confirmed route first")
        require(data.get("confirmation") == "CONFIRM",
                "Scanning raises the robot arm and requires explicit confirmation")
        require(self._detector_ready is None or self._detector_ready(),
                "YOLO is warming up; scan after warm-up completes")
        snap = self.client.snapshot()
        require(snap["motion_allowed"],
                "Raised-arm scanning requires --allow-motion and ready navigation localization")
        layout = validate_layout(data)
        pick_polygon(layout["area"])
        require(snap["context_ready"] and snap["pose_fresh"] and snap["context"]["map"] == layout["map"],
                "Localize successfully on the current map before scanning")
        self.files.save_layout(layout)
        self._stop.clear()
        self._fault = ""
        with self._lock:
            self._scan = None
        self._set("SCANNING", "Raising arm to view the court, detecting and projecting tennis balls")
        try:
            result = self._scanner(layout, self._stop.is_set)
        except Exception:
            self._set("IDLE", "Whole-court scan failed")
            raise
        with self._lock:
            self._scan = result
        self._set("IDLE", f"Detected {len(result['balls'])} balls; route passes {len(result['order'])} balls, "
                          f"length {result['length_m']} m; review and confirm the route")

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            area_route = (self._draft or {}).get("pick_area") is not None
            return {"state": self._state, "message": self._message, "fault": self._fault,
                    "court_scan": copy.deepcopy(self._scan),
                    "running": self.running, "confirmed": self._confirmed, "picks": self._picks,
                    "browser_heartbeat_required": self._browser_heartbeat_required,
                    "browser_connected": self._owner is not None and self._clock() - self._browser_at <= 2,
                    "motion": self._motion, "draft": copy.deepcopy(self._draft),
                    "base": self._gate.snapshot() if self._gate else {"owner": "none", "fault": ""},
                    "pickup_policy": {"enabled": area_route or self._manual_half_width is not None,
                                      "half_width_m": None if area_route else self._manual_half_width,
                                      "selection": "nearest_metric", "return": "after_batch",
                                      "drop": "alternating_side" if
                                      (self.cfg.get("mission") or {}).get("drop_alternate_side", False)
                                      else "existing_random_side" if
                                      (self.cfg.get("mission") or {}).get("drop_random_side", False)
                                      else "existing_fixed_pose"},
                    "navigation": self.client.snapshot()}

    def close(self) -> None:
        self._stop.set()
        if self._gate is not None:
            try:
                self._gate.interrupt()
            except Exception:
                LOG.exception("Unable to send close zero; hardware stop/watchdog is required")
        if self._worker is not None:
            self._worker.join(timeout=60)
            require(not self._worker.is_alive(), "Pickup operation has not exited; cleanup cannot be considered complete")
        self._release_route()
        self._closed.set()
        self._supervisor.join(timeout=2)
