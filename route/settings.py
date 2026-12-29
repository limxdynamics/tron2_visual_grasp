"""Allowlisted route tuning, consumed as immutable snapshots at action boundaries."""

from __future__ import annotations

import copy
import threading
from pathlib import Path
from typing import Any

import yaml

from grasping.servo import ApproachControlConfig
from navigation.protocol import integer, number, require
from utils.config_edit import save_config_values

# Bounds limit the web editor, not the robot's collision/velocity safety envelope.
FIELDS = [
    ("detection.conf_threshold", "检测置信度", "detection", "", 0.01, 1, 0.01),
    ("mission.detect_on_frames", "触发命中帧数", "scan", "帧", 1, 60, 1),
    ("mission.detect_window_frames", "检测窗口（0 = 连续）", "scan", "帧", 0, 120, 1),
    ("mission.approach.timeout_s", "靠近超时", "approach", "s", 1, 120, 0.5),
    ("mission.approach.control.lost_timeout_s", "丢球放弃超时（0 = 关闭）", "approach", "s", 0, 30, 0.1),
    ("mission.approach.control.stop_bottom_ratio", "停车线高度比例", "approach", "", 0.1, 0.98, 0.01),
    ("mission.approach.control.bottom_tolerance_ratio", "停车线默认容差（未单独配置侧）", "approach", "", 0.005, 0.2, 0.005),
    ("mission.approach.control.bottom_far_tolerance_ratio", "停车线偏远容差", "approach", "", 0, 0.2, 0.005),
    ("mission.approach.control.bottom_near_tolerance_ratio", "停车线偏近容差", "approach", "", 0, 0.2, 0.005),
    ("mission.approach.control.stop_line_restart_frames", "再次起步确认帧数（同侧出带）", "approach", "帧", 1, 60, 1),
    ("mission.approach.control.center_tolerance", "水平对准容差", "approach", "", 0.005, 0.5, 0.005),
    ("mission.approach.control.center_offset", "目标中心偏移（+右）", "approach", "", -0.5, 0.5, 0.01),
    ("mission.approach.control.min_forward_mps", "最低前进速度", "approach", "m/s", 0, 1, 0.01),
    ("mission.approach.control.max_forward_mps", "最高前进速度", "approach", "m/s", 0.01, 1, 0.01),
    ("mission.approach.control.slow_zone_ratio", "停车线前减速区", "approach", "", 0.01, 1, 0.01),
    ("mission.approach.control.forward_kp", "前进 PD 比例增益 kp", "approach", "", 0.05, 10, 0.05),
    ("mission.approach.control.forward_kd", "前进 PD 微分增益 kd", "approach", "", 0, 5, 0.05),
    ("mission.approach.control.forward_kd_filter_s", "微分项滤波时间常数", "approach", "s", 0, 1, 0.01),
    ("mission.approach.control.max_reverse_mps", "最高后退速度", "approach", "m/s", 0.01, 0.5, 0.01),
    ("mission.approach.control.yaw_gain", "转向比例增益", "approach", "", 0, 8, 0.1),
    ("mission.approach.control.min_yaw_rps", "最低修正角速度", "approach", "rad/s", 0, 2, 0.01),
    ("mission.approach.control.max_yaw_rps", "最高转向角速度", "approach", "rad/s", 0, 2, 0.01),
    ("mission.approach.control.arrive_frames", "连续到位确认帧", "approach", "帧", 1, 60, 1),
    ("mission.approach.control.target_distance_m", "深度模式目标距离", "approach", "m", 0.1, 2, 0.01),
    ("mission.approach.control.distance_tolerance_m", "深度模式距离容差", "approach", "m", 0.005, 0.3, 0.005),
    ("mission.approach.control.forward_gain", "深度模式前进增益", "approach", "", 0, 3, 0.05),
    ("grasp_pipeline.grasp.insertion_depth_m", "向目标顶面下插深度", "grasp", "m", 0, 0.06, 0.001),
    ("grasp_pipeline.grasp.pregrasp_offset_m", "预抓取回退距离", "grasp", "m", 0.01, 0.2, 0.005),
    ("grasp_pipeline.grasp.move_duration_s", "抓取插值时间", "grasp", "s", 0.2, 5, 0.01),
]
GROUPS = {
    "detection": "下一检测帧",
    "scan": "下一巡线扫描 / 逐球重扫",
    "approach": "下一次视觉靠近",
    "grasp": "下一次单球抓取",
}


def get_value(cfg: dict[str, Any], path: str) -> Any:
    value = cfg
    for key in path.split("."):
        if not isinstance(value, dict) or key not in value:
            raise KeyError(path)
        value = value[key]
    return value


def set_value(cfg: dict[str, Any], path: str, value: Any) -> None:
    parts = path.split(".")
    for key in parts[:-1]:
        cfg = cfg.setdefault(key, {})
    cfg[parts[-1]] = value


class RouteSettings:
    def __init__(self, cfg: dict[str, Any], path: Path | None = None) -> None:
        self._lock = threading.RLock()
        self._cfg = copy.deepcopy(cfg)
        self.path = path.resolve() if path is not None else None
        self._file_bytes = self.path.read_bytes() if self.path else None
        if self._file_bytes is not None:
            require(yaml.safe_load(self._file_bytes) == cfg, "Configuration changed during startup; restart required")
        self._fields = {}
        self._values = {}
        for path_key, label, group, unit, low, high, step in FIELDS:
            try:
                value = get_value(cfg, path_key)
            except KeyError:
                continue  # Partial custom configs retain their existing runtime defaults.
            self._fields[path_key] = dict(path=path_key, label=label, group=group, unit=unit,
                                         min=low, max=high, step=step, integer=unit == "帧",
                                         nullable=path_key.endswith((
                                             ".stop_bottom_ratio", ".bottom_far_tolerance_ratio",
                                             ".bottom_near_tolerance_ratio", ".slow_zone_ratio",
                                             ".forward_kp",
                                         )))
            self._values[path_key] = value
        self._saved = dict(self._values)
        self._revision = 0
        self._applied: dict[str, dict[str, Any]] = {}
        self._backup = ""

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {"revision": self._revision, "values": dict(self._values),
                    "fields": list(self._fields.values()), "groups": GROUPS,
                    "applied": copy.deepcopy(self._applied),
                    "unsaved": self._values != self._saved,
                    "config": str(self.path) if self.path else None, "backup": self._backup}

    def apply(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            require(type(payload.get("revision")) is int and payload["revision"] == self._revision,
                    "Parameter version changed; refresh parameters and try again")
            changes = payload.get("values")
            require(isinstance(changes, dict) and bool(changes), "A non-empty parameter object is required")
            require(changes.keys() <= self._fields.keys(), "One or more parameters are not editable")
            values = dict(self._values)
            for path, value in changes.items():
                field = self._fields[path]
                if value is None and field["nullable"]:
                    values[path] = None
                elif field["integer"]:
                    values[path] = integer(value, path, field["min"], field["max"])
                else:
                    values[path] = number(value, path, field["min"], field["max"])
            candidate = copy.deepcopy(self._cfg)
            for path, value in values.items():
                set_value(candidate, path, value)
            mission = candidate.get("mission") or {}
            hits = mission.get("detect_on_frames", 3)
            window = mission.get("detect_window_frames", 0)
            require(window == 0 or window >= hits, "Detection window must be 0 or at least the trigger frame count")
            ApproachControlConfig.from_dict((mission.get("approach") or {}).get("control") or {})
            if values != self._values:
                self._values = values
                self._revision += 1
            return self.snapshot()

    def consume(self, group: str) -> dict[str, Any]:
        with self._lock:
            values = {path: value for path, value in self._values.items()
                      if self._fields[path]["group"] == group}
            self._applied[group] = dict(values)
            return values

    def clear_applied(self) -> None:
        with self._lock:
            self._applied.clear()

    def save(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            require(payload.get("confirmation") == "SAVE", "Saving to config requires explicit confirmation")
            require(type(payload.get("revision")) is int and payload["revision"] == self._revision,
                    "Parameter version changed; refresh parameters and try again")
            require(self.path is not None, "No config file path was provided to this launch")
            changes = {path: value for path, value in self._values.items()
                       if value != self._saved[path]}
            backup = save_config_values(self.path, self._file_bytes, changes, tag="route")
            self._file_bytes = self.path.read_bytes()
            self._saved = dict(self._values)
            if backup is not None:
                self._backup = str(backup)
            return self.snapshot()
