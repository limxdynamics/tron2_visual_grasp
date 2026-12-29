"""Navigation map catalog: register LimX FAST-LIO maps for routes.

Each catalog entry is config/nav_maps/<name>/ with limx.yaml + limx.pgm (the web preview
that drawn routes are expressed in) and nav.yaml pointing at the FAST-LIO localization
PCD and the PCT tomogram used by the stack.
"""

from __future__ import annotations

import os
import re
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml

from .protocol import RouteError, number, require
from .runtime import Workspace, settings

_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]*$")
_PCT_RSC = Path("PCT_planner-RC2026_Map_Planner/rsc")


def lzf_decompress(data: bytes, expected: int) -> bytes:
    output = bytearray()
    index = 0
    while index < len(data):
        control = data[index]
        index += 1
        if control < 32:
            output += data[index:index + control + 1]
            index += control + 1
            continue
        length = control >> 5
        if length == 7:
            length += data[index]
            index += 1
        start = len(output) - ((control & 0x1F) << 8) - data[index] - 1
        index += 1
        require(start >= 0, "corrupt LZF stream")
        for offset in range(length + 2):
            output.append(output[start + offset])
    require(len(output) == expected, "LZF size mismatch")
    return bytes(output)


def read_pcd_xyz(path: Path) -> np.ndarray:
    """x/y/z of every finite point of an ascii, binary or binary_compressed PCD file."""
    with path.open("rb") as stream:
        header: dict[str, list[str]] = {}
        while True:
            line = stream.readline()
            require(bool(line), f"truncated PCD header: {path}")
            parts = line.decode("ascii", "replace").strip().split()
            if not parts or parts[0].startswith("#"):
                continue
            header[parts[0].upper()] = parts[1:]
            if parts[0].upper() == "DATA":
                break
        body = stream.read()
    names = header["FIELDS"]
    sizes = [int(v) for v in header["SIZE"]]
    types = header["TYPE"]
    counts = [int(v) for v in header.get("COUNT", ["1"] * len(names))]
    points = int(header.get("POINTS", [str(int(header["WIDTH"][0]) * int(header["HEIGHT"][0]))])[0])
    require(all(axis in names for axis in "xyz"), "PCD has no x/y/z fields")
    kinds = {("F", 4): "f4", ("F", 8): "f8", ("I", 1): "i1", ("I", 2): "i2", ("I", 4): "i4",
             ("U", 1): "u1", ("U", 2): "u2", ("U", 4): "u4", ("I", 8): "i8", ("U", 8): "u8"}
    fields = [(name if name != "_" else f"_pad{i}", "<" + kinds[(kind, size)], (count,) if count > 1 else ())
              for i, (name, size, kind, count) in enumerate(zip(names, sizes, types, counts))]
    mode = header["DATA"][0].lower()
    if mode == "ascii":
        columns = np.loadtxt(body.decode("ascii").splitlines(), dtype=float, ndmin=2)
        offsets = np.cumsum([0] + counts)
        xyz = np.stack([columns[:, offsets[names.index(axis)]] for axis in "xyz"], axis=1)
    elif mode == "binary":
        dtype = np.dtype(fields)
        array = np.frombuffer(body, dtype=dtype, count=points)
        xyz = np.stack([array[axis].astype(float) for axis in "xyz"], axis=1)
    elif mode == "binary_compressed":
        compressed, raw = np.frombuffer(body[:8], dtype="<u4")
        data = lzf_decompress(body[8:8 + int(compressed)], int(raw))
        # Compressed PCD stores each field as one contiguous column.
        columns, offset = {}, 0
        for (name, kind, shape), count in zip(fields, counts):
            width = np.dtype(kind).itemsize * count
            column = np.frombuffer(data, dtype=kind, count=points * count, offset=offset)
            columns[name] = column[::count] if count > 1 else column
            offset += width * points
        xyz = np.stack([columns[axis].astype(float) for axis in "xyz"], axis=1)
    else:
        raise RouteError(f"unsupported PCD DATA {mode}")
    return xyz[np.isfinite(xyz).all(axis=1)]


def occupancy_preview(points: np.ndarray, resolution: float = 0.05,
                      band: tuple[float, float] = (0.15, 1.8)) -> tuple[np.ndarray, list[float]]:
    """Top-down preview: obstacles in a height band above the estimated floor are dark."""
    require(len(points) > 0, "PCD has no finite points")
    floor = float(np.percentile(points[:, 2], 2))
    low, high = points.min(axis=0)[:2], points.max(axis=0)[:2]
    width, height = (np.floor((high - low) / resolution).astype(int) + 1)
    require(width * height <= 400_000_000, "map too large for a preview raster")
    cols = ((points[:, 0] - low[0]) / resolution).astype(int)
    rows = height - 1 - ((points[:, 1] - low[1]) / resolution).astype(int)
    image = np.full((height, width), 205, np.uint8)
    image[rows, cols] = 254
    obstacle = (points[:, 2] >= floor + band[0]) & (points[:, 2] <= floor + band[1])
    image[rows[obstacle], cols[obstacle]] = 0
    return image, [float(low[0]), float(low[1]), 0.0]


def write_preview(directory: Path, image: np.ndarray, resolution: float, origin: list[float]) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    height, width = image.shape
    (directory / "limx.pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode() + image.tobytes())
    (directory / "limx.yaml").write_text(yaml.safe_dump({
        "image": "limx.pgm", "resolution": resolution, "origin": origin,
        "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.196}, sort_keys=False))


def alignment_score(points: np.ndarray, directory: Path) -> float:
    """Share of PCD obstacle cells that land near dark cells of the preview map (1.0 = aligned)."""
    meta = yaml.safe_load((directory / "limx.yaml").read_text())
    image = cv2.imread(str(directory / "limx.pgm"), cv2.IMREAD_UNCHANGED)
    require(image is not None, "cannot read preview map")
    resolution = number(meta["resolution"], "resolution", 0.001, 10)
    ox, oy, yaw = (float(v) for v in meta["origin"])
    occupied = cv2.dilate((image < 100).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
    floor = float(np.percentile(points[:, 2], 2))
    band = points[(points[:, 2] >= floor + 0.15) & (points[:, 2] <= floor + 1.8)]
    if not len(band):
        return 0.0
    dx, dy = band[:, 0] - ox, band[:, 1] - oy
    u = (np.cos(-yaw) * dx - np.sin(-yaw) * dy) / resolution
    v = (np.sin(-yaw) * dx + np.cos(-yaw) * dy) / resolution
    cols, rows = u.astype(int), image.shape[0] - 1 - v.astype(int)
    inside = (cols >= 0) & (cols < image.shape[1]) & (rows >= 0) & (rows < image.shape[0])
    if not inside.any():
        return 0.0
    cells = np.unique(np.stack([rows[inside], cols[inside]], axis=1), axis=0)
    return float(occupied[cells[:, 0], cells[:, 1]].mean())


class NavMapCatalog:
    def __init__(self, cfg: dict[str, Any], project_root: Path) -> None:
        s = settings(cfg)
        self.catalog = (project_root / s.get("map_catalog", "config/nav_maps")).resolve()
        self.preview_resolution = number(s.get("preview_resolution_m", 0.05), "preview_resolution_m", 0.01, 1)
        self._cfg = cfg

    @staticmethod
    def check_name(name: str) -> str:
        require(bool(_NAME.match(name)) and len(name) <= 64,
                "Map name may contain only letters, digits, dots, underscores and hyphens")
        return name

    def _write_entry(self, name: str, localization: Path, tomogram: Path, source: str) -> Path:
        directory = self.catalog / name
        directory.mkdir(parents=True, exist_ok=True)
        (directory / "nav.yaml").write_text(yaml.safe_dump({
            "localization_pcd": str(localization.resolve()), "tomogram": str(tomogram.resolve()),
            "source": source}, sort_keys=False, allow_unicode=True))
        return directory

    def add_limx(self, name: str, *, force: bool = False) -> Path:
        """Register a map built with ./navi.sh map/save/pct (fast_lio_<name> in the PCT rsc folder)."""
        workspace = Workspace(self._cfg)
        stem = name if name.startswith("fast_lio_") else f"fast_lio_{self.check_name(name)}"
        localization = workspace.root / _PCT_RSC / "pcd" / f"{stem}.pcd"
        tomogram = workspace.root / _PCT_RSC / "tomogram" / f"{stem}.pickle"
        for path in (localization, tomogram):
            require(path.is_file(), f"Missing {path}; first run ./navi.sh map/save/pct in the navigation repository")
        target_name = stem.removeprefix("fast_lio_")
        target = self.catalog / target_name
        require(force or not (target / "nav.yaml").exists(),
                f"Directory already contains map {target_name}; use --force to overwrite")
        image, origin = occupancy_preview(read_pcd_xyz(localization), self.preview_resolution)
        write_preview(target, image, self.preview_resolution, origin)
        return self._write_entry(target_name, localization, tomogram, "limx")

    def entries(self) -> list[dict[str, Any]]:
        if not self.catalog.is_dir():
            return []
        result = []
        for directory in sorted(p for p in self.catalog.iterdir() if p.is_dir()):
            entry = {"name": directory.name, "preview": (directory / "limx.yaml").is_file()}
            try:
                data = yaml.safe_load((directory / "nav.yaml").read_text())
                entry.update(data)
                entry["ready"] = all(Path(data[k]).is_file() for k in ("localization_pcd", "tomogram"))
            except (OSError, KeyError, TypeError, yaml.YAMLError) as exc:
                entry.update(ready=False, error=str(exc))
            result.append(entry)
        return result


def nav_entry(directory: Path) -> dict[str, Path]:
    path = directory / "nav.yaml"
    require(path.is_file(),
            f"Map {directory.name} has no navigation data yet; run ./run.sh nav-map add {directory.name} first")
    require(path.stat().st_size <= 65536, "nav.yaml too large")
    data = yaml.safe_load(path.read_text())
    require(isinstance(data, dict), "invalid nav.yaml")
    entry = {}
    for key in ("localization_pcd", "tomogram"):
        value = Path(os.path.expanduser(str(data.get(key, ""))))
        require(value.is_absolute() and value.is_file(), f"Map {directory.name}: {key} does not exist: {value}")
        entry[key] = value
    return entry
