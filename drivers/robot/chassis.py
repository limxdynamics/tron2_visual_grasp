"""TRON2 chassis identification and acknowledged control requests."""

from __future__ import annotations

import math
import re
import threading
import uuid
from typing import Any, Callable

ROBOT_TYPES = ("WF", "SF")
_ACCID = re.compile(r"(WF|SF)_[A-Za-z0-9]+_[A-Za-z0-9]+")


def configured_chassis(cfg: dict[str, Any]) -> str:
    """Use the existing chassis selector for both pickup and navigation."""
    ros2 = (cfg.get("navigation") or {}).get("ros2") or {}
    return str(ros2.get("robot_type", "auto")).strip().upper()


def chassis_from_accid(accid: str | None) -> str | None:
    match = _ACCID.fullmatch(str(accid))
    return match.group(1) if match else None


class MatchedRequest:
    """Match both response title and GUID. Acknowledgement is not motion completion."""

    def __init__(self, title: str, timeout_s: float) -> None:
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError(f"{title} timeout must be positive and finite")
        self.title = title
        self.response_title = title.replace("request_", "response_", 1)
        self._timeout = timeout_s
        self._condition = threading.Condition()
        self._guid: str | None = None
        self._response: dict[str, Any] | None = None

    def request(self, send: Callable[..., None], data: dict[str, Any], label: str) -> dict[str, Any]:
        guid = str(uuid.uuid4())
        with self._condition:
            if self._guid is not None:
                raise RuntimeError(f"{self.title} already pending")
            self._guid = guid
            self._response = None
        try:
            send(self.title, data, guid=guid)
            with self._condition:
                self._condition.wait_for(lambda: self._response is not None, self._timeout)
                if self._response is None:
                    raise RuntimeError(f"{label}: no response within {self._timeout:g}s")
                result = self._response.get("result", "missing result")
                if result != "success":
                    raise RuntimeError(f"{label} rejected: {result}")
                return self._response
        finally:
            with self._condition:
                self._guid = None

    def reply(self, title: str, guid: str | None, data: Any) -> None:
        with self._condition:
            if not self._guid or guid != self._guid or self._response is not None:
                return
            if title == "notify_invalid_request":
                self._response = {"result": f"invalid request: {data}"}
            elif title == self.response_title:
                self._response = data if isinstance(data, dict) else {"result": "invalid reply"}
            else:
                return
            self._condition.notify_all()

    def disconnected(self) -> None:
        with self._condition:
            if self._guid is not None and self._response is None:
                self._response = {"result": "WebSocket disconnected"}
                self._condition.notify_all()
