"""Utilities for simple OBB/min-area-rect grasp estimation."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

import cv2
import numpy as np

from .common_utils import detection_count, tensor_to_numpy
from .grasp_geometry import backproject, fit_grasp_line, get_depth_mm, normalize, pixel_vec_to_3d
from .transforms import grasp_axes_to_tcp_rotation, grasp_clearance_reason


@dataclass
class GraspPose:
    class_name: str
    conf: float
    bbox_xyxy: tuple[int, int, int, int]
    center_px: tuple[int, int]
    position: Optional[np.ndarray]
    rotation: Optional[np.ndarray]
    tcp_rotation: Optional[np.ndarray]
    jaw_width_m: float
    object_length_m: float
    angle_deg: float
    rect_points: np.ndarray
    short_edge_points: np.ndarray
    valid_depth_pixels: int
    rejected_reason: Optional[str] = None

    @property
    def is_valid(self) -> bool:
        return self.rejected_reason is None and self.position is not None and self.rotation is not None


def estimate_grasps(
    results: list[Any],
    depth_mm: np.ndarray,
    K: np.ndarray,
    depth_quantile: float = 0.75,
    grasp_point_table: Any = None,
    cam_to_base: Optional[np.ndarray] = None,
) -> list[GraspPose]:
    grasps: list[GraspPose] = []
    for result in results:
        for index in range(detection_count(result)):
            grasps.append(estimate_grasp(
                result, index, depth_mm, K,
                depth_quantile=depth_quantile,
                grasp_point_table=grasp_point_table,
                cam_to_base=cam_to_base,
            ))
    return grasps


def grasp_distance_m(grasp: GraspPose) -> float:
    """Straight-line distance from the camera origin (eye-in-hand ~= tool) to the grasp point."""
    return float(np.linalg.norm(grasp.position))


def select_best_grasp(grasps: list[GraspPose]) -> Optional[GraspPose]:
    """Pick the valid grasp nearest to the camera, so we grasp the closest object first."""
    valid = [grasp for grasp in grasps if grasp.is_valid]
    if not valid:
        return None
    return min(valid, key=grasp_distance_m)


def reject_unsafe_grasps(
    grasps: list[GraspPose],
    cam_to_base: Optional[np.ndarray],
    min_base_x_m: Optional[float],
) -> Optional[str]:
    """Mark near-body candidates invalid before normal or locked-target selection."""
    if min_base_x_m is None:
        return None
    first_reason = None
    for grasp in grasps:
        if not grasp.is_valid:
            continue
        if cam_to_base is None:
            reason = "unsafe grasp: base transform unavailable"
        else:
            position_base = (cam_to_base @ np.append(grasp.position, 1.0))[:3]
            reason = grasp_clearance_reason(position_base, min_base_x_m)
        if reason is not None:
            grasp.rejected_reason = reason
            if first_reason is None:
                first_reason = reason
    return first_reason


GRASP_ROI_SIDES = ("left", "right", "top", "bottom")


def parse_grasp_roi(roi_cfg: Any) -> Optional[tuple[float, float, float, float]]:
    """Validated (left, right, top, bottom) margin ratios; None when absent or all zero."""
    if not roi_cfg:
        return None
    margins = []
    for side in GRASP_ROI_SIDES:
        try:
            value = float(roi_cfg.get(side, 0.0) or 0.0)
        except (TypeError, ValueError):
            raise ValueError(f"grasp roi.{side} must be a number in [0, 1)") from None
        if not np.isfinite(value) or not 0.0 <= value < 1.0:
            raise ValueError(f"grasp roi.{side} must be a finite number in [0, 1)")
        margins.append(value)
    left, right, top, bottom = margins
    if left + right >= 1.0 or top + bottom >= 1.0:
        raise ValueError("grasp roi: left+right and top+bottom must each be < 1")
    return None if not any(margins) else (left, right, top, bottom)


def grasp_roi_px(
    margins: Optional[tuple[float, float, float, float]], width: int, height: int,
) -> Optional[tuple[int, int, int, int]]:
    """Kept pixel box (x1, y1, x2, y2), end-exclusive; None disables the ROI."""
    if margins is None:
        return None
    left, right, top, bottom = margins
    return (int(np.ceil(width * left)), int(np.ceil(height * top)),
            width - int(np.ceil(width * right)), height - int(np.ceil(height * bottom)))


def reject_outside_roi(
    grasps: list[GraspPose], roi_px: Optional[tuple[int, int, int, int]],
) -> None:
    """Mark candidates whose grasp point lies outside the ROI invalid."""
    if roi_px is None:
        return
    x1, y1, x2, y2 = roi_px
    for grasp in grasps:
        if not grasp.is_valid:
            continue
        u, v = grasp.center_px
        if not (x1 <= u < x2 and y1 <= v < y2):
            grasp.rejected_reason = f"outside grasp ROI (u={u}, v={v})"


def draw_grasp_roi(image: np.ndarray, roi_px: Optional[tuple[int, int, int, int]]) -> None:
    if roi_px is None:
        return
    x1, y1, x2, y2 = roi_px
    cv2.rectangle(image, (x1, y1), (x2 - 1, y2 - 1), (255, 255, 0), 2)
    cv2.putText(image, "GRASP ROI", (x1 + 6, y1 + 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)


def draw_grasp(image: np.ndarray, grasp: GraspPose) -> None:
    x1, y1, x2, y2 = grasp.bbox_xyxy
    color = (0, 255, 0) if grasp.is_valid else (0, 165, 255)
    cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)

    rect_pts = np.round(grasp.rect_points).astype(np.int32)
    cv2.polylines(image, [rect_pts], True, (255, 200, 0), 2, cv2.LINE_AA)

    p0, p1 = np.round(grasp.short_edge_points).astype(np.int32)
    cv2.line(image, tuple(p0), tuple(p1), (255, 255, 255), 3, cv2.LINE_AA)
    cv2.circle(image, grasp.center_px, 5, (0, 0, 255), -1)

    if grasp.is_valid:
        x_m, y_m, z_m = grasp.position.tolist()
        line1 = f"{grasp.class_name} {grasp.conf:.2f} jaw={grasp.jaw_width_m * 100:.1f}cm"
        line2 = f"X:{x_m:.3f} Y:{y_m:.3f} Z:{z_m:.3f} ang:{grasp.angle_deg:.1f}"
    else:
        line1 = f"{grasp.class_name} {grasp.conf:.2f}"
        line2 = grasp.rejected_reason or "invalid"

    bg_w = max(len(line1), len(line2)) * 10
    cv2.rectangle(image, (x1, y1 - 42), (x1 + bg_w, y1), (0, 0, 0), -1)
    cv2.putText(image, line1, (x1 + 4, y1 - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
    cv2.putText(image, line2, (x1 + 4, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)


def estimate_grasp(
    result: Any,
    index: int,
    depth_mm: np.ndarray,
    K: np.ndarray,
    depth_quantile: float = 0.75,
    grasp_point_table: Any = None,
    cam_to_base: Optional[np.ndarray] = None,
) -> GraspPose:
    class_name, conf, bbox_xyxy = _detection_meta(result, index)
    rect_points = _rect_points(result, index, depth_mm.shape, bbox_xyxy)
    mask = _depth_mask(result, index, depth_mm.shape, rect_points)
    line = fit_grasp_line(rect_points, mask, depth_mm, K, class_name, grasp_point_table, cam_to_base)
    center, short_edge_points, short_dir_uv = line.center, line.endpoints, line.direction
    center_px = (round(float(center[0])), round(float(center[1])))
    depth_values = depth_mm[mask > 0]
    depth_values = depth_values[depth_values > 0]
    if len(depth_values) == 0:
        center_depth = get_depth_mm(depth_mm, center_px[0], center_px[1], 5)
        if center_depth > 0:
            depth_values = np.array([center_depth], dtype=np.float32)

    def rejected(reason: str) -> GraspPose:
        return GraspPose(
            class_name=class_name,
            conf=conf,
            bbox_xyxy=bbox_xyxy,
            center_px=center_px,
            position=None,
            rotation=None,
            tcp_rotation=None,
            jaw_width_m=0.0,
            object_length_m=0.0,
            angle_deg=0.0,
            rect_points=rect_points,
            short_edge_points=short_edge_points,
            valid_depth_pixels=int(len(depth_values)),
            rejected_reason=reason,
        )

    if len(depth_values) == 0 or short_dir_uv is None:
        return rejected("no_valid_depth_or_rect")

    depth_quantile = float(np.clip(depth_quantile, 0.0, 1.0))
    z_m = float(np.quantile(depth_values, depth_quantile) / 1000.0)
    position = backproject(float(center[0]), float(center[1]), z_m, K)
    approach = normalize(-position)
    if approach is None:
        approach = np.array([0.0, 0.0, -1.0], dtype=np.float32)

    open_axis = pixel_vec_to_3d(short_dir_uv, z_m, K)
    open_axis = open_axis - float(np.dot(open_axis, approach)) * approach
    open_axis = normalize(open_axis)
    if open_axis is None:
        return rejected("open_axis_failed")

    if open_axis[0] < 0:
        open_axis = -open_axis
    grip_axis = normalize(np.cross(open_axis, approach))
    if grip_axis is None:
        return rejected("grasp_axis_failed")
    open_axis = normalize(np.cross(approach, grip_axis))
    if open_axis is None:
        return rejected("grasp_axis_failed")

    rotation = np.column_stack([grip_axis, open_axis, approach]).astype(np.float32)
    tcp_rotation = grasp_axes_to_tcp_rotation(rotation[:, 0], rotation[:, 1], rotation[:, 2]).astype(np.float32)

    jaw_width_m = float(np.linalg.norm(pixel_vec_to_3d(short_dir_uv * line.span_px, z_m, K)))
    object_length_m = float(np.linalg.norm(pixel_vec_to_3d(short_dir_uv * line.cross_px, z_m, K)))
    angle_deg = float(np.degrees(np.arctan2(short_dir_uv[1], short_dir_uv[0])))

    return GraspPose(
        class_name=class_name,
        conf=conf,
        bbox_xyxy=bbox_xyxy,
        center_px=center_px,
        position=position,
        rotation=rotation,
        tcp_rotation=tcp_rotation,
        jaw_width_m=jaw_width_m,
        object_length_m=object_length_m,
        angle_deg=angle_deg,
        rect_points=rect_points,
        short_edge_points=short_edge_points,
        valid_depth_pixels=int(len(depth_values)),
    )


def _safe_attr_row(container: Any, attr: str, index: int) -> Optional[np.ndarray]:
    values = getattr(container, attr, None)
    if values is None:
        return None
    try:
        return tensor_to_numpy(values[index])
    except Exception:
        return None


def _obb_points(result: Any, index: int) -> Optional[np.ndarray]:
    obb = getattr(result, "obb", None)
    if obb is None:
        return None
    points = _safe_attr_row(obb, "xyxyxyxy", index)
    if points is None:
        points = _safe_attr_row(obb, "xyxyxyxyn", index)
    if points is None:
        return None
    points = np.asarray(points, dtype=np.float32)
    if points.ndim == 3 and points.shape[0] == 1:
        points = points[0]
    if points.ndim == 1 and points.size == 8:
        points = points.reshape(4, 2)
    if points.shape != (4, 2):
        return None
    if float(np.max(np.abs(points))) <= 1.5:
        h, w = result.orig_shape[:2]
        points = points * np.array([w, h], dtype=np.float32)
    return points.astype(np.float32)


def _detection_meta(result: Any, index: int) -> tuple[str, float, tuple[int, int, int, int]]:
    names = getattr(result, "names", {})
    obb = getattr(result, "obb", None)
    if obb is not None:
        cls_row = _safe_attr_row(obb, "cls", index)
        conf_row = _safe_attr_row(obb, "conf", index)
        xyxy_row = _safe_attr_row(obb, "xyxy", index)
        if cls_row is not None and conf_row is not None:
            cls_id = int(np.asarray(cls_row).reshape(-1)[0])
            conf = float(np.asarray(conf_row).reshape(-1)[0])
            if xyxy_row is not None:
                x1, y1, x2, y2 = [int(v) for v in np.asarray(xyxy_row).reshape(-1)[:4]]
            else:
                points = _obb_points(result, index)
                min_xy = np.floor(points.min(axis=0)).astype(np.int32)
                max_xy = np.ceil(points.max(axis=0)).astype(np.int32)
                x1, y1, x2, y2 = int(min_xy[0]), int(min_xy[1]), int(max_xy[0]), int(max_xy[1])
            return names.get(cls_id, str(cls_id)), conf, (x1, y1, x2, y2)

    box = result.boxes[index]
    x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].cpu().numpy()]
    cls_id = int(box.cls[0])
    conf = float(box.conf[0])
    return names.get(cls_id, str(cls_id)), conf, (x1, y1, x2, y2)


def _rect_from_mask(mask: np.ndarray) -> Optional[np.ndarray]:
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    if len(contour) < 3:
        return None
    rect = cv2.minAreaRect(contour.astype(np.float32))
    return cv2.boxPoints(rect).astype(np.float32)


def _rect_points(
    result: Any,
    index: int,
    image_shape: tuple[int, int],
    bbox_xyxy: tuple[int, int, int, int],
) -> np.ndarray:
    points = _obb_points(result, index)
    if points is not None:
        return points

    masks = getattr(result, "masks", None)
    boxes = getattr(result, "boxes", None)
    if masks is not None and boxes is not None and len(masks.data) == len(boxes):
        mask = masks.data[index].cpu().numpy()
        mask = cv2.resize(mask, (image_shape[1], image_shape[0]), interpolation=cv2.INTER_NEAREST)
        rect = _rect_from_mask((mask > 0.5).astype(np.uint8))
        if rect is not None:
            return rect

    x1, y1, x2, y2 = bbox_xyxy
    return np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]], dtype=np.float32)


def _depth_mask(result: Any, index: int, image_shape: tuple[int, int], rect_points: np.ndarray) -> np.ndarray:
    masks = getattr(result, "masks", None)
    boxes = getattr(result, "boxes", None)
    if masks is not None and boxes is not None and len(masks.data) == len(boxes):
        mask = masks.data[index].cpu().numpy()
        mask = cv2.resize(mask, (image_shape[1], image_shape[0]), interpolation=cv2.INTER_NEAREST)
        return (mask > 0.5).astype(np.uint8)

    polygon = np.round(rect_points).astype(np.int32)
    mask = np.zeros(image_shape, dtype=np.uint8)
    cv2.fillPoly(mask, [polygon], 1)
    return mask
