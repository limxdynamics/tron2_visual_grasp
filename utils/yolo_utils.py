"""YOLO tennis detector loading and detection parsing."""

from __future__ import annotations

import gc
from dataclasses import dataclass
from typing import Any, Callable, Optional

import numpy as np

from .common_utils import class_name, clip_bbox, detection_count


@dataclass
class YoloDetection:
    """One detection; `mask` is the full-frame uint8 ball silhouette."""

    result_index: int
    detection_index: int
    class_name: str
    conf: float
    bbox_xyxy: tuple[int, int, int, int]
    mask: Optional[np.ndarray] = None


Detector = Callable[[np.ndarray], tuple[Any, list[YoloDetection]]]


def release_model(model: Any) -> None:
    if hasattr(model, "close"):
        model.close()
    gc.collect()


def load_yolo(cfg: dict[str, Any]) -> tuple[Any, dict[str, Any]]:
    """Build the YOLO tennis detector; results follow the ultralytics OBB API."""
    from .yolo_tennis import YoloTennisDetector

    det_cfg = cfg.get("detection", {})
    conf = float(det_cfg.get("conf_threshold", 0.35))
    cam_cfg = cfg.get("camera") or {}
    warmup_shape = (int(cam_cfg.get("color_height", 720)), int(cam_cfg.get("color_width", 1280)))
    model = YoloTennisDetector(det_cfg["yolo"], warmup_shape)
    print(f"Loaded YOLO tennis detector {model.model_path} on {model.device}")
    return model, {"device": model.device, "model_name": model.model_path.name, "conf": conf}


def detect_objects(
    model: Any,
    color_bgr: np.ndarray,
    yolo_opts: dict[str, Any],
) -> tuple[list[Any], list[YoloDetection]]:
    results = model.predict(color_bgr, conf=float(yolo_opts.get("conf", 0.35)))
    image_shape = color_bgr.shape[:2]
    detections: list[YoloDetection] = []
    for result_index, result in enumerate(results):
        obb = result.obb
        for i in range(detection_count(result)):
            detections.append(YoloDetection(
                result_index, i,
                class_name(result.names, int(obb.cls[i])),
                float(obb.conf[i]),
                clip_bbox(obb.xyxy[i], image_shape),
                result.masks.data[i],
            ))
    return results, detections
