"""Bounded local map previews and map-bound route drafts; no robot interfaces."""

from __future__ import annotations

import hashlib
import copy
import json
import os
import tempfile
import threading
from pathlib import Path
from typing import Any, BinaryIO

import cv2
import numpy as np
import yaml

from navigation.protocol import decode, fields, number, require, route_options, text


_PREVIEW_SIDE = 1600
_BINARY_FILE_LIMIT = 8 * 1024**3
_MAX_DIMENSION = 1_000_000
_SPACE = b" \t\r\n\v\f"


def _pgm_token(stream: BinaryIO) -> tuple[bytes, bytes]:
    token = bytearray()
    while True:
        require(stream.tell() < 65536, "PGM header exceeds 64 KiB")
        char = stream.read(1)
        require(bool(char), "truncated PGM header")
        if char in _SPACE:
            if token:
                return bytes(token), char
        elif char == b"#" and not token:
            while char not in (b"\n", b"\r"):
                require(stream.tell() < 65536, "PGM comment exceeds header budget")
                char = stream.read(1)
                require(bool(char), "truncated PGM comment")
        else:
            token.extend(char)
            require(len(token) <= 32, "PGM header token too long")


def _preview_pgm(path: Path) -> tuple[int, int, np.ndarray]:
    """Sample binary PGM rows without allocating or decoding the full source grid."""
    with path.open("rb") as stream:
        file_size = os.fstat(stream.fileno()).st_size
        require(file_size <= _BINARY_FILE_LIMIT, "map file exceeds 8 GiB preview input budget")
        magic, _ = _pgm_token(stream)
        require(magic in (b"P5", b"P2"), "unsupported map PGM")
        values = []
        delimiter = b""
        for _ in range(3):
            token, delimiter = _pgm_token(stream)
            require(token.isdigit(), "invalid numeric PGM header")
            values.append(int(token))
        width, height, maximum = values
        require(0 < width <= _MAX_DIMENSION and 0 < height <= _MAX_DIMENSION,
                "PGM dimensions must be 1..1000000")
        require(0 < maximum <= 65535, "PGM maximum must be 1..65535")
        scale = min(1.0, _PREVIEW_SIDE / max(width, height))
        out_width, out_height = max(1, round(width * scale)), max(1, round(height * scale))
        columns = np.minimum(((np.arange(out_width) + 0.5) * width / out_width).astype(np.int64), width - 1)
        rows = np.minimum(((np.arange(out_height) + 0.5) * height / out_height).astype(np.int64), height - 1)
        if magic == b"P2":
            # Retain the old bounded ASCII-map support. Large maps should use
            # binary P5 so previewing never has to parse every source pixel.
            require(width * height <= 32_000_000 and file_size <= 128_000_000,
                    "large ASCII P2 map: convert to binary P5 for bounded preview")
            source = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
            require(source is not None and source.shape == (height, width), "map image cannot be decoded")
            sampled = source[np.ix_(rows, columns)]
            require(int(sampled.max()) <= maximum, "PGM sample exceeds declared maximum")
            preview = ((sampled.astype(np.uint32) * 255 + maximum // 2) // maximum).astype(np.uint8)
            return width, height, preview

        bytes_per_pixel = 1 if maximum < 256 else 2
        row_bytes = width * bytes_per_pixel
        raster_bytes = row_bytes * height
        # A binary raster can begin with whitespace or '#': do not skip it.
        # Accept CRLF only when file length proves the LF is a header byte.
        if delimiter == b"\r" and file_size - stream.tell() == raster_bytes + 1:
            require(stream.read(1) == b"\n", "invalid PGM raster separator")
        offset = stream.tell()
        require(file_size - offset == raster_bytes, "PGM raster length mismatch/truncated map")
        dtype = np.dtype("u1" if bytes_per_pixel == 1 else ">u2")
        preview = np.empty((out_height, out_width), dtype=np.uint8)
        for target_row, source_row in enumerate(rows):
            stream.seek(offset + int(source_row) * row_bytes)
            raw = stream.read(row_bytes)  # At most 2 MB, irrespective of total map area.
            require(len(raw) == row_bytes, "map changed/truncated during preview")
            sampled = np.frombuffer(raw, dtype=dtype)[columns]
            require(int(sampled.max()) <= maximum, "PGM sample exceeds declared maximum")
            preview[target_row] = (sampled.astype(np.uint32) * 255 + maximum // 2) // maximum
        return width, height, preview


def _file_revision(path: Path) -> tuple[int, int, int, int, int]:
    stat = path.stat()
    return stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns


class RouteFiles:
    def __init__(self, map_root: str | Path, route_root: str | Path) -> None:
        self.map_root = Path(map_root).expanduser().resolve()
        self.route_root = Path(route_root).expanduser().resolve()
        self._lock = threading.Lock()
        self._cache: tuple[Any, dict, bytes] | None = None

    def map_name(self, name: str) -> str:
        text(name, "map")
        require(name != "." and ".." not in name and "/" not in name and "\\" not in name, "invalid map name")
        return name

    def _map_dir(self, name: str) -> Path:
        name = self.map_name(name)
        path = (self.map_root if name == "default" else self.map_root / name).resolve()
        require(path == self.map_root or self.map_root in path.parents, "map escapes configured root")
        return path

    def maps(self) -> list[str]:
        require(self.map_root.is_dir(), f"map directory unavailable: {self.map_root}")
        names = [p.name for p in self.map_root.iterdir() if p.is_dir() and (p / "limx.yaml").is_file()]
        if (self.map_root / "limx.yaml").is_file():
            names.append("default")
        require(len(names) <= 256, "too many maps")
        return sorted(names)

    def nav_entry(self, name: str) -> dict[str, Path]:
        from navigation.maps import nav_entry
        return nav_entry(self._map_dir(name))

    def preview(self, name: str) -> tuple[dict[str, Any], bytes]:
        directory = self._map_dir(name)
        meta_path, image_path = directory / "limx.yaml", directory / "limx.pgm"
        for path in (meta_path, image_path):
            require(self.map_root in path.resolve().parents, "map file escapes configured root")
        meta_revision, image_revision = _file_revision(meta_path), _file_revision(image_path)
        require(meta_revision[2] <= 65536, "map metadata too large")
        key = (name, meta_revision, image_revision)
        with self._lock:
            if self._cache is not None and self._cache[0] == key:
                return copy.deepcopy(self._cache[1]), self._cache[2]
            config = yaml.safe_load(meta_path.read_text())
            require(isinstance(config, dict), "invalid map metadata")
            resolution = number(config.get("resolution"), "map resolution", 0.001, 10)
            origin = config.get("origin")
            require(isinstance(origin, list) and len(origin) == 3, "map origin must be [x,y,yaw]")
            origin = [number(v, "map origin", -100000, 100000) for v in origin]
            width, height, image = _preview_pgm(image_path)
            require(_file_revision(meta_path) == meta_revision and _file_revision(image_path) == image_revision,
                    "map changed during preview; retry after map activation completes")
            ok, encoded = cv2.imencode(".png", image)
            require(bool(ok), "map preview encoding failed")
            metadata = {"map": name, "width": width, "height": height,
                        "resolution": resolution, "origin": origin}
            result = encoded.tobytes()
            self._cache = (key, metadata, result)
            return copy.deepcopy(metadata), result

    def validate_draft(self, data: dict[str, Any]) -> dict[str, Any]:
        fields(data, {"map", "points", "speed", "return_to_start", "round_trips", "endpoint_dwell"}, {"pick_area"})
        draft = {"map": self.map_name(data["map"]), **route_options(
            data["points"], data["speed"], data["return_to_start"], data["round_trips"], data["endpoint_dwell"])}
        if "pick_area" in data:
            from .pick_region import pick_polygon
            from shapely.geometry import LineString
            require(pick_polygon(data["pick_area"]).covers(LineString(draft["points"])),
                    "Route extends outside the pick area")
            draft["pick_area"] = data["pick_area"]
        return draft

    def _draft_path(self, map_name: str) -> Path:
        digest = hashlib.sha256(self.map_name(map_name).encode()).hexdigest()
        return self.route_root / f"{digest}.json"

    def _write_json(self, target: Path, payload: dict[str, Any]) -> None:
        self.route_root.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile("w", dir=self.route_root, delete=False, encoding="utf-8") as handle:
                temporary = Path(handle.name)
                json.dump(payload, handle, allow_nan=False, ensure_ascii=False)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temporary, target)
        finally:
            if temporary is not None and temporary.exists():
                temporary.unlink()

    def save(self, data: dict[str, Any]) -> None:
        draft = self.validate_draft(data)
        self._write_json(self._draft_path(draft["map"]), {"version": 1, "draft": draft})

    def _layout_path(self, map_name: str) -> Path:
        return self._draft_path(map_name).with_suffix(".court.json")

    def save_layout(self, layout: dict[str, Any]) -> None:
        from .court_scan import validate_layout
        layout = validate_layout(layout)
        self._write_json(self._layout_path(layout["map"]), {"version": 1, "layout": layout})

    def load_layout(self, map_name: str) -> dict[str, Any] | None:
        from .court_scan import validate_layout
        path = self._layout_path(map_name)
        if not path.is_file():
            return None
        require(path.stat().st_size <= 262144, "saved court layout too large")
        data = decode(path.read_text(), max_bytes=262144)
        require(data.get("version") == 1, "unsupported court layout version")
        layout = validate_layout(data["layout"])
        require(layout["map"] == map_name, "saved court layout map mismatch")
        return layout

    def load(self, map_name: str) -> dict[str, Any]:
        path = self._draft_path(map_name)
        require(path.stat().st_size <= 262144, "saved route too large")
        data = decode(path.read_text(), max_bytes=262144)
        require(type(data.get("version")) is int and data["version"] == 1, "unsupported route file version")
        draft = self.validate_draft(data["draft"])
        require(draft["map"] == map_name, "saved route map mismatch")
        return draft
