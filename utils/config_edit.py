"""Explicit, comment-preserving edits of existing YAML values."""

from __future__ import annotations

import copy
import json
import os
import stat
import tempfile
from pathlib import Path
from typing import Any

import yaml


def save_config_values(path: Path, expected: bytes, values: dict[str, Any],
                       *, tag: str) -> Path | None:
    original = path.read_bytes()
    if original != expected:
        raise RuntimeError("配置文件已被其他程序修改；请重新启动后再保存，避免覆盖现场修改")
    source = original.decode("utf-8")
    root = yaml.compose(source)
    desired = copy.deepcopy(yaml.safe_load(source))
    replacements = []
    for dotted, value in values.items():
        node, parent = root, desired
        parts = dotted.split(".")
        for index, key in enumerate(parts):
            if not isinstance(node, yaml.MappingNode):
                raise ValueError(f"{dotted} 的父项必须是 YAML mapping")
            matches = [(k, v) for k, v in node.value if k.value == key]
            if len(matches) != 1:
                raise ValueError(f"配置项 {dotted} 缺失或重复")
            key_node, node = matches[0]
            if node.start_mark.index < key_node.end_mark.index:
                raise ValueError(f"{dotted} 不支持 YAML 引用")
            if index < len(parts) - 1:
                parent = parent[key]
        if not isinstance(node, yaml.ScalarNode) and not (
                isinstance(node, yaml.SequenceNode) and node.flow_style):
            raise ValueError(f"{dotted} 保存需要独立标量或行内数组")
        start, end = node.start_mark.index, node.end_mark.index
        if "\n" in source[start:end] or source[start:start + 1] in ("&", "*", "!"):
            raise ValueError(f"{dotted} 不支持多行、锚点或标签")
        replacements.append((start, end, json.dumps(value, ensure_ascii=False, allow_nan=False)))
        parent[parts[-1]] = value
    edited = source
    for start, end, value in sorted(replacements, reverse=True):
        edited = edited[:start] + value + edited[end:]
    if yaml.safe_load(edited) != desired:
        raise ValueError("保存影响了其他配置，已拒绝写入")
    if edited.encode("utf-8") == original:
        return None
    mode = stat.S_IMODE(path.stat().st_mode)
    temporary: Path | None = None
    try:
        with tempfile.NamedTemporaryFile("wb", prefix=path.name + f".{tag}-backup.",
                                         suffix=".bak", dir=path.parent, delete=False) as handle:
            backup = Path(handle.name)
            os.fchmod(handle.fileno(), mode)
            handle.write(original)
            handle.flush()
            os.fsync(handle.fileno())
        with tempfile.NamedTemporaryFile("wb", prefix="." + path.name + f".{tag}.",
                                         dir=path.parent, delete=False) as handle:
            temporary = Path(handle.name)
            os.fchmod(handle.fileno(), mode)
            handle.write(edited.encode("utf-8"))
            handle.flush()
            os.fsync(handle.fileno())
        if path.read_bytes() != original:
            raise RuntimeError("保存期间配置文件发生变化，未覆盖；请重新启动调参工具")
        os.replace(temporary, path)
        return backup
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
