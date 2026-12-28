"""Image-plane jaw geometry and RGB-D projection, independent of the detector."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

import numpy as np


def get_depth_mm(depth_map: np.ndarray, u: int, v: int, roi_size: int = 5) -> float:
    """Sample the median valid depth from a small window."""
    h, w = depth_map.shape
    half = roi_size // 2
    x1, x2 = max(0, u - half), min(w, u + half + 1)
    y1, y2 = max(0, v - half), min(h, v + half + 1)
    roi = depth_map[y1:y2, x1:x2]
    valid = roi[roi > 0]
    return float(np.median(valid)) if len(valid) > 0 else 0.0


def class_grasp_point(table: Any, class_name: str) -> tuple[float, bool, bool]:
    """Per-class (slide ratio, prefer_near, jaws_along_long_axis)."""
    entries = table or {}
    wanted = str(class_name).strip().lower()
    entry = next(
        (value for key, value in entries.items() if str(key).strip().lower() == wanted),
        None,
    )
    if entry is None:
        entry = entries.get("default")
    if not entry:
        return 0.0, True, False
    edge = str(entry.get("edge", "near")).strip().lower()
    if edge not in ("near", "far"):
        raise ValueError("class_grasp_point edge must be 'near' or 'far'")
    jaw_axis = str(entry.get("jaw_axis", "short")).strip().lower()
    if jaw_axis not in ("short", "long"):
        raise ValueError("class_grasp_point jaw_axis must be 'short' or 'long'")
    return float(entry.get("offset_ratio", 0.0)), edge == "near", jaw_axis == "long"


def normalize(vec: np.ndarray) -> Optional[np.ndarray]:
    norm = float(np.linalg.norm(vec))
    if norm < 1e-8:
        return None
    return (vec / norm).astype(np.float32)


def _line_from_center(center: np.ndarray, vec: np.ndarray) -> np.ndarray:
    return np.stack([center - 0.5 * vec, center + 0.5 * vec], axis=0).astype(np.float32)


def _measure_open_span(
    points: np.ndarray,
    center: np.ndarray,
    open_dir_uv: np.ndarray,
    slide_dir_uv: np.ndarray,
    slide_target: float,
    span_px: float,
) -> Optional[tuple[np.ndarray, np.ndarray, float]]:
    """Mask thickness across one slice of the object, taken at slide_target."""
    rel = points - center.reshape(1, 2)
    slide_coord = rel @ slide_dir_uv
    open_coord = rel @ open_dir_uv

    band_half_width_px = float(np.clip(span_px * 0.04, 2.0, 12.0))
    band_mask = np.abs(slide_coord - slide_target) <= band_half_width_px
    if int(np.count_nonzero(band_mask)) < 24:
        band_half_width_px = float(np.clip(span_px * 0.08, 4.0, 18.0))
        band_mask = np.abs(slide_coord - slide_target) <= band_half_width_px
    if int(np.count_nonzero(band_mask)) < 24:
        return None

    band_open = open_coord[band_mask]
    open_min = float(np.percentile(band_open, 5.0))
    open_max = float(np.percentile(band_open, 95.0))
    grasp_span_px = open_max - open_min
    if grasp_span_px < 2.0:
        return None

    open_center = 0.5 * (open_min + open_max)
    refined_center = center + slide_target * slide_dir_uv + open_center * open_dir_uv
    short_edge_points = _line_from_center(refined_center, open_dir_uv * grasp_span_px)
    return refined_center.astype(np.float32), short_edge_points, float(grasp_span_px)


def _refine_grasp_line_from_mask(
    mask: np.ndarray,
    center: np.ndarray,
    open_dir_uv: np.ndarray,
    span_px: float,
) -> Optional[tuple[np.ndarray, np.ndarray, float]]:
    """Use the mask's central cross-section to refine the grasp point.

    The jaw direction still comes from the OBB/min-area-rect. We only replace the
    grasp center with the midpoint of the mask's actual thickness around the
    object's median slice, which is more reliable for curved or asymmetric shapes
    such as bananas.
    """
    ys, xs = np.nonzero(mask > 0)
    if len(xs) < 32:
        return None

    points = np.column_stack([xs, ys]).astype(np.float32)
    slide_dir_uv = np.array([-open_dir_uv[1], open_dir_uv[0]], dtype=np.float32)
    slide_center = float(np.median((points - center.reshape(1, 2)) @ slide_dir_uv))
    return _measure_open_span(points, center, open_dir_uv, slide_dir_uv, slide_center, span_px)


def _shift_toward_short_edge(
    mask: np.ndarray,
    depth_mm: np.ndarray,
    center: np.ndarray,
    open_dir_uv: np.ndarray,
    long_dir_uv: np.ndarray,
    band_span_px: float,
    ratio: float,
    prefer_near: bool,
    K: Optional[np.ndarray] = None,
    cam_to_base: Optional[np.ndarray] = None,
) -> Optional[tuple[np.ndarray, np.ndarray, float]]:
    """Slide the grasp point along the long axis, toward one short edge.

    Grasping a bag at its neck holds far better than closing on its wide middle.
    The offset is measured on the mask, so the point never leaves the object.

    Which end counts as "near" is decided in the base frame when cam_to_base is
    given. Camera depth cannot do it: the grasp camera looks straight down, so
    both ends of something lying flat sit at the same range and the comparison
    reduces to depth noise.
    """
    ys, xs = np.nonzero(mask > 0)
    if len(xs) < 32:
        return None

    points = np.column_stack([xs, ys]).astype(np.float32)
    long_coord = (points - center.reshape(1, 2)) @ long_dir_uv
    positive = long_coord[long_coord > 0.0]
    negative = long_coord[long_coord < 0.0]
    if len(positive) < 16 or len(negative) < 16:
        return None
    extents = (float(np.percentile(positive, 95.0)), float(np.percentile(negative, 5.0)))

    def _edge_depth(extent: float) -> float:
        point = center + extent * long_dir_uv
        u = int(round(float(point[0])))
        v = int(round(float(point[1])))
        h, w = depth_mm.shape
        if not (0 <= u < w and 0 <= v < h):
            return 0.0
        return get_depth_mm(depth_mm, u, v, 7)

    def _edge_rank(extent: float, depth: float) -> float:
        """How close this end is to the robot; smaller wins for prefer_near."""
        if K is None or cam_to_base is None:
            return depth
        point = center + extent * long_dir_uv
        position = backproject(float(point[0]), float(point[1]), depth / 1000.0, K)
        base = np.asarray(cam_to_base, dtype=np.float64) @ np.array(
            [position[0], position[1], position[2], 1.0], dtype=np.float64)
        return float(base[0])

    depths = [_edge_depth(extent) for extent in extents]
    valid = [
        (_edge_rank(extent, depth), extent)
        for depth, extent in zip(depths, extents) if depth > 0.0
    ]
    if valid:
        chosen = (min if prefer_near else max)(valid, key=lambda item: item[0])[1]
    else:
        # No depth to compare: fall back to the longer side, which has more object.
        chosen = max(extents, key=abs)
    target = chosen * float(np.clip(ratio, 0.0, 1.0))

    if abs(float(np.dot(open_dir_uv, long_dir_uv))) < 0.1:
        # Jaws run across the long axis, so the slice at the shifted position also
        # gives the real jaw width there, which is narrower at a bag's neck.
        return _measure_open_span(points, center, open_dir_uv, long_dir_uv, target, band_span_px)

    # Jaws already span the long axis: measure at the centre, then translate.
    refined = _refine_grasp_line_from_mask(mask, center, open_dir_uv, band_span_px)
    if refined is None:
        return None
    refined_center, _, grasp_span_px = refined
    shifted = (refined_center + target * long_dir_uv).astype(np.float32)
    return shifted, _line_from_center(shifted, open_dir_uv * grasp_span_px), grasp_span_px


def _short_edge(rect_points: np.ndarray) -> tuple[np.ndarray, float]:
    best_vec = rect_points[1] - rect_points[0]
    best_len = float(np.linalg.norm(best_vec))
    for i in range(4):
        p0 = rect_points[i]
        p1 = rect_points[(i + 1) % 4]
        vec = p1 - p0
        length = float(np.linalg.norm(vec))
        if length < best_len:
            best_vec = vec
            best_len = length
    return best_vec.astype(np.float32), best_len


def backproject(u: float, v: float, z_m: float, K: np.ndarray) -> np.ndarray:
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])
    x = (u - cx) * z_m / fx
    y = (v - cy) * z_m / fy
    return np.array([x, y, z_m], dtype=np.float32)


def pixel_vec_to_3d(vec_uv: np.ndarray, z_m: float, K: np.ndarray) -> np.ndarray:
    fx, fy = max(float(K[0, 0]), 1e-6), max(float(K[1, 1]), 1e-6)
    return np.array([float(vec_uv[0]) * z_m / fx, float(vec_uv[1]) * z_m / fy, 0.0], dtype=np.float32)


@dataclass(frozen=True)
class GraspLine:
    center: np.ndarray
    endpoints: np.ndarray
    direction: Optional[np.ndarray]
    span_px: float
    cross_px: float


def fit_grasp_line(
    rect_points: np.ndarray,
    mask: np.ndarray,
    depth_mm: np.ndarray,
    K: np.ndarray,
    class_name: str,
    grasp_point_table: Any,
    cam_to_base: Optional[np.ndarray],
) -> GraspLine:
    center = rect_points.mean(axis=0).astype(np.float32)

    short_vec_uv, short_len_px = _short_edge(rect_points)
    edge_lengths = [float(np.linalg.norm(rect_points[(i + 1) % 4] - rect_points[i])) for i in range(4)]
    long_len_px = max(edge_lengths)
    slide_ratio, prefer_near, jaws_along_long = class_grasp_point(grasp_point_table, class_name)

    short_dir = normalize(short_vec_uv)
    long_dir_uv = (
        np.array([-short_dir[1], short_dir[0]], dtype=np.float32)
        if short_dir is not None else None
    )
    if jaws_along_long and long_dir_uv is not None:
        # Jaws close across the long side instead, e.g. pinching a bag flat.
        open_dir_uv = long_dir_uv
        open_len_px, cross_len_px = long_len_px, short_len_px
    else:
        open_dir_uv = short_dir
        open_len_px, cross_len_px = short_len_px, long_len_px
    short_dir_uv = open_dir_uv
    grasp_span_px = open_len_px
    short_edge_points = _line_from_center(center, (open_dir_uv if open_dir_uv is not None else short_vec_uv) * open_len_px)

    if short_dir_uv is not None:
        refined = None
        if slide_ratio > 0.0 and long_dir_uv is not None:
            refined = _shift_toward_short_edge(
                mask, depth_mm, center, short_dir_uv, long_dir_uv, cross_len_px,
                slide_ratio, prefer_near, K=K, cam_to_base=cam_to_base,
            )
        if refined is None:
            refined = _refine_grasp_line_from_mask(mask, center, short_dir_uv, cross_len_px)
        if refined is not None:
            center, short_edge_points, grasp_span_px = refined

    return GraspLine(center, short_edge_points, short_dir_uv, grasp_span_px, cross_len_px)
