"""Single SDK base-velocity writer for guarded route following and visual approach."""

from __future__ import annotations

import logging
import threading
import time
from typing import Any, Callable

from navigation.protocol import RouteError, identity, number, require
from .pickup import RouteCorridor

LOG = logging.getLogger(__name__)


class RouteMotionGate:
    def __init__(self, client: Any, send: Callable[[float, float, float], None],
                 healthy: Callable[[], bool], *, clock: Callable[[], float] = time.monotonic,
                 corridor: RouteCorridor | None = None) -> None:
        self.client, self._send, self._healthy, self._clock = client, send, healthy, clock
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._owner = "none"
        self._since = clock()
        self._lease = clock()
        self._vision = (0.0, 0.0, 0.0)
        self._vision_at = clock()
        self._seen_route = False
        self._touched = False
        self.fault = ""
        self.corridor = corridor
        self._boundary_blocked = ""
        self._route_identity: tuple[str, ...] | None = None

    def start(self) -> None:
        require(self._thread is None, "motion gate already started")
        self._thread = threading.Thread(target=self._run, name="native-sdk-velocity", daemon=True)
        self._thread.start()

    def renew(self) -> None:
        with self._lock:
            require(not self.fault and not self._stop.is_set(), self.fault or "motion gate closed")
            if self._owner != "none" and self._clock() - self._lease > 0.5:
                self._fail("motion task lease expired")
                raise RouteError(self.fault)
            self._lease = self._clock()

    def interrupt(self, *, pause: bool = False) -> None:
        """Stop an active stream without reclaiming a chassis released for kneeling."""
        with self._lock:
            if self._owner != "none" or (not pause and self._touched):
                self.select("hold" if pause else "none")

    def select(self, owner: str) -> None:
        require(owner in ("none", "hold", "route", "vision"), "invalid base owner")
        with self._lock:
            require(owner == "none" or (not self.fault and self._healthy()), "SDK control is not healthy")
            self._owner = "none"
            if self._touched or owner != "none":
                self._send(0.0, 0.0, 0.0)
                # A failed release still owes the chassis a zero on shutdown.
                self._touched = owner != "none"
            self._since = self._lease = self._clock()
            self._vision = (0.0, 0.0, 0.0)
            self._vision_at = self._clock()
            self._seen_route = False
            if owner == "vision":
                self._boundary_blocked = ""
                state = self.client.snapshot() if self.corridor is not None else None
                if state is not None:
                    require(state["owned_route"] is not None, "visual pickup requires an owned route")
                    self._route_identity = tuple(state["owned_route"])
            self._owner = owner

    def vision_twist(self, x: float, y: float, yaw: float) -> None:
        # Match signaling's documented per-axis saturation, including the
        # existing visual controller's 1.05 rad/s yaw setting.
        command = tuple(max(-1.0, min(1.0, number(v, "SDK twist", -2, 2))) for v in (x, y, yaw))
        with self._lock:
            if self._owner in ("none", "hold") and command == (0.0, 0.0, 0.0):
                return  # Stream shutdown may repeat a stop after authority was revoked.
            require(self._owner == "vision" and not self.fault, "visual approach does not own the base")
            self._vision, self._vision_at = command, self._clock()

    def _route_twist(self) -> tuple[float, float, float]:
        state = self.client.snapshot()
        require(state["context_ready"] and state["status_fresh"] and state["guard_fresh"],
                "route/guard lease expired")
        status, guard = state["status"], state["guard"]
        require(guard["bridge_enabled"] and guard["motion_enabled"], "guard is not isolated SDK mode")
        route = identity(status, empty=True)
        require(state["owned_route"] is not None and tuple(state["owned_route"]) == route,
                "route ownership changed")
        require(status["execute_motion"] and status["state"] in ("aligning", "tracking", "dwell", "completed"),
                "route no longer authorized")
        if status["state"] == "completed":
            return (0.0, 0.0, 0.0)
        matching = identity(guard, empty=True) == route
        if not (guard["owned"] and matching and guard["activation"] == status["activation"]):
            require(not self._seen_route and self._clock() - self._since <= 0.5,
                    "guard did not acquire or lost route output")
            return (0.0, 0.0, 0.0)
        require(state["guard_age_s"] <= 0.25, "guard output expired")
        self._seen_route = True
        return (number(guard["linear"], "route speed", -1, 1),
                number(guard.get("lateral", 0.0), "route lateral speed", -1, 1),
                number(guard["angular"], "route yaw", -1, 1))

    def _constrain(self, command: tuple[float, float, float]) -> tuple[float, float, float]:
        if self.corridor is None or self._owner not in ("vision", "route"):
            return command
        state = self.client.snapshot()
        require(state["pose_fresh"] and state["pose"] is not None and
                state["context_ready"] and state["status_fresh"], "corridor requires fresh map pose and route")
        number(state.get("pose_age_s"), "corridor pose age", 0, 0.2)
        require(state["owned_route"] is not None and
                tuple(state["owned_route"]) == identity(state["status"], empty=True),
                "corridor route identity changed")
        pose = state["pose"]
        require(self.corridor.permits(pose, (0, 0, 0)), "robot center is outside the original route +/-1m corridor")
        if self._owner == "vision":
            guard = state["guard"]
            require(tuple(state["owned_route"]) == self._route_identity and state["status"]["state"] == "paused" and
                    state["guard_fresh"] and guard["bridge_enabled"] and not guard["owned"] and
                    identity(guard, empty=True) == self._route_identity and
                    guard["activation"] == state["status"]["activation"],
                    "visual pickup requires matching paused route and released guard")
            if self._boundary_blocked:
                return (0.0, 0.0, 0.0)
        if not self.corridor.permits(pose, command):
            if self._owner == "route":
                raise RouteError("predicted route motion exceeds original route corridor")
            self._boundary_blocked = ("Predicted approach would cross the original route boundary; "
                                      "stopping this approach at zero speed and preparing to rejoin")
            LOG.warning(self._boundary_blocked)
            return (0.0, 0.0, 0.0)
        return command

    def _fail(self, reason: str) -> None:
        self.fault = reason
        self._owner = "none"
        LOG.error("SDK motion gate fault: %s", reason)
        if self._touched:
            try:
                self._send(0.0, 0.0, 0.0)
            except Exception:
                LOG.exception("SDK zero command failed; hardware watchdog/stop is required")

    def tick(self) -> None:
        with self._lock:
            if self._owner == "none":
                return
            try:
                require(self._healthy(), "action WebSocket disconnected")
                require(0 <= self._clock() - self._lease <= 0.5, "motion task lease expired")
                command = (0.0, 0.0, 0.0)
                if self._owner == "route":
                    command = self._route_twist()
                elif self._owner == "vision":
                    require(0 <= self._clock() - self._vision_at <= 0.25 or
                            self._vision == command, "visual command expired")
                    command = self._vision
                self._send(*self._constrain(command))
                self._touched = True
            except Exception as exc:
                self._fail(str(exc))

    def _run(self) -> None:
        while not self._stop.wait(1 / 30):
            self.tick()

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {"owner": self._owner, "fault": self.fault, "boundary_blocked": self._boundary_blocked,
                    "corridor_half_width_m": self.corridor.half_width if self.corridor else None}

    def close(self) -> None:
        self._stop.set()
        try:
            self.interrupt()
        finally:
            if self._thread is not None:
                self._thread.join(timeout=2)


class GatedRobot:
    """Keep arm/posture APIs unchanged; all planar commands go through the gate."""

    def __init__(self, robot: Any, gate: RouteMotionGate) -> None:
        self._robot, self.gate = robot, gate

    def __getattr__(self, name: str) -> Any:
        return getattr(self._robot, name)

    def kneel(self) -> None:
        # WF owns the chassis until it stands. Stop the twist stream, even zero holds.
        self.gate.select("none")
        self._robot.kneel()

    def set_base_twist(self, x: float, y: float, yaw: float) -> None:
        self.gate.vision_twist(x, y, yaw)
