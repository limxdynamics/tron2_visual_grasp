"""Ultralytics YOLO tennis detector returning ultralytics OBB-style results with full-frame masks."""

from __future__ import annotations

import os
import threading
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import cv2
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent


class _Array(np.ndarray):
    """CPU array compatible with grasp helpers expecting tensor.cpu().numpy()."""

    def cpu(self) -> _Array:
        return self

    def numpy(self) -> np.ndarray:
        return np.asarray(self)


class _OBB(SimpleNamespace):
    def __len__(self) -> int:
        return len(self.conf)


def validate_side_margin(margin: Any) -> float:
    if (isinstance(margin, bool) or not isinstance(margin, (int, float))
            or not np.isfinite(margin) or not 0.0 <= margin < 0.5):
        raise ValueError("roi_side_margin_ratio must be a finite number in [0, 0.5)")
    return float(margin)


def side_margin_px(width: int, ratio: float) -> int:
    return int(np.ceil(width * ratio))


def draw_side_roi(image: np.ndarray, ratio: float) -> np.ndarray:
    """Annotate a display copy only; keep perception and raw recording untouched."""
    h, w = image.shape[:2]
    margin = side_margin_px(w, ratio)
    if margin == 0:
        return image.copy()
    display = image.copy()
    display[:, :margin] = cv2.convertScaleAbs(display[:, :margin], alpha=0.4)
    display[:, w-margin:] = cv2.convertScaleAbs(display[:, w-margin:], alpha=0.4)
    colour = (0, 215, 255)
    if 2 * margin < w:
        cv2.rectangle(display, (margin, 0), (w-margin-1, h-1), colour, 1)
    label = f"ROI {max(0, w - 2 * margin) / w:.0%} | sides ignored"
    cv2.putText(display, label, (min(margin + 8, max(0, w - 280)), min(52, h-1)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
    cv2.putText(display, label, (min(margin + 8, max(0, w - 280)), min(52, h-1)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1)
    return display


def _rows(container: Any, attr: str, width: int) -> np.ndarray:
    return np.asarray(getattr(container, attr).cpu().numpy(), dtype=np.float32).reshape(-1, width)


class YoloTennisDetector:
    """Wraps a detect, segment or OBB model; grasp code reads the results unchanged."""

    def __init__(self, options: dict[str, Any], warmup_shape: tuple[int, int] = (720, 1280)) -> None:
        # Never let ultralytics pip-install missing packages on the robot mid-mission.
        os.environ.setdefault("YOLO_AUTOINSTALL", "false")
        from ultralytics import YOLO
        from ultralytics.utils import DEFAULT_CFG_DICT

        path = Path(str(options["model"])).expanduser()
        if not path.is_absolute():
            path = PROJECT_ROOT / path
        if not path.is_file():
            raise FileNotFoundError(f"YOLO model not found: {path} (set detection.yolo.model)")
        self.model_path = path
        self.model = YOLO(str(path))
        names = self.model.names
        self.model_names = dict(names) if isinstance(names, dict) else dict(enumerate(names))

        self.predict_kwargs: dict[str, Any] = {
            "imgsz": int(options.get("imgsz", 640)),
            "iou": float(options.get("iou", 0.5)),
            "max_det": max(1, int(options.get("max_det", 10))),
            "verbose": False,
        }
        half = bool(options.get("half", False))
        if "quantize" in DEFAULT_CFG_DICT:
            self.predict_kwargs["quantize"] = 16 if half else None
        else:
            self.predict_kwargs["half"] = half
        if options.get("device") is not None:
            self.predict_kwargs["device"] = options["device"]
        keep = options.get("classes")
        if keep is not None:
            wanted = {str(n).strip().lower() for n in ([keep] if isinstance(keep, str) else keep)}
            ids = sorted(i for i, n in self.model_names.items() if str(n).strip().lower() in wanted)
            if not ids:
                raise ValueError(f"detection.yolo.classes {sorted(wanted)} not in model classes "
                                 f"{list(self.model_names.values())}")
            self.predict_kwargs["classes"] = ids
        rename = options.get("class_name")
        self.class_name = None if rename is None else str(rename)
        self.roi_side_margin_ratio = validate_side_margin(options.get("roi_side_margin_ratio", 0.0))
        self.reject_edge = bool(options.get("reject_edge", True))
        self._lock = threading.Lock()
        # The first inference is slow; pay it here rather than inside a control loop.
        self.predict(np.zeros((*warmup_shape, 3), dtype=np.uint8))
        self.device = str(getattr(getattr(self.model, "predictor", None), "device", "unknown"))

    def draw_roi(self, image: np.ndarray) -> np.ndarray:
        return draw_side_roi(image, self.roi_side_margin_ratio)

    def predict(self, image: np.ndarray, **kwargs: Any) -> list[Any]:
        with self._lock:
            raw = self.model.predict(image, conf=float(kwargs.get("conf", 0.25)), **self.predict_kwargs)[0]
        h, w = image.shape[:2]
        src = raw.obb if getattr(raw, "obb", None) is not None else raw.boxes
        n = 0 if src is None else len(src)
        xyxy = _rows(src, "xyxy", 4) if n else np.zeros((0, 4), dtype=np.float32)
        conf = _rows(src, "conf", 1)[:, 0] if n else np.zeros(0, dtype=np.float32)
        cls = _rows(src, "cls", 1)[:, 0].astype(int) if n else np.zeros(0, dtype=int)
        polygons = raw.masks.xy if getattr(raw, "masks", None) is not None else None

        margin = side_margin_px(w, self.roi_side_margin_ratio)
        keep = []
        for i, (x1, y1, x2, y2) in enumerate(xyxy):
            # A ball cut by the frame border gives an unreliable centre and grasp size.
            if self.reject_edge and (x1 <= 0 or y1 <= 0 or x2 >= w - 1 or y2 >= h - 1):
                continue
            if x1 < margin or x2 > w - margin:
                continue
            keep.append(i)

        count = len(keep)
        masks = np.zeros((count, h, w), dtype=np.uint8)
        boxes = xyxy[keep].reshape(count, 4)
        for k, i in enumerate(keep):
            if polygons is not None and len(polygons[i]) >= 3:
                cv2.fillPoly(masks[k], [np.round(polygons[i]).astype(np.int32)], 1)
            if not masks[k].any():
                # Box-only models: the ball silhouette is the ellipse inscribed in the box.
                x1, y1, x2, y2 = boxes[k]
                centre = (int(round((x1 + x2) / 2)), int(round((y1 + y2) / 2)))
                axes = (max(1, int(round((x2 - x1) / 2))), max(1, int(round((y2 - y1) / 2))))
                cv2.ellipse(masks[k], centre, axes, 0, 0, 360, 1, cv2.FILLED)

        if self.class_name is None:
            names, cls_out = self.model_names, cls[keep].astype(np.float32)
        else:
            names, cls_out = {0: self.class_name}, np.zeros(count, dtype=np.float32)
        x1, y1, x2, y2 = (boxes[:, j] for j in range(4))
        corners = np.stack([np.stack([x1, y1], 1), np.stack([x2, y1], 1),
                            np.stack([x2, y2], 1), np.stack([x1, y2], 1)], axis=1)
        obb = _OBB(cls=cls_out, conf=conf[keep].astype(np.float32), xyxy=boxes,
                   xyxyxyxy=corners.reshape(count, 4, 2).astype(np.float32))
        return [SimpleNamespace(obb=obb, boxes=[None] * count,
                                masks=SimpleNamespace(data=masks.view(_Array)),
                                names=names, orig_shape=(h, w))]
