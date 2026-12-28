"""Classical colour and shape detection with the existing OBB result contract."""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace
from typing import Any

import cv2
import numpy as np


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
        raise ValueError("tennis roi_side_margin_ratio must be a finite number in [0, 0.5)")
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


class TennisDetector:
    """Reject non-round colour blobs; no neural model or actuator dependencies."""

    def __init__(self, options: dict[str, Any]) -> None:
        self.options = options
        self._hsv_lock = threading.RLock()
        self._last_frame: tuple[np.ndarray, float, float] | None = None
        self.set_hsv_bounds(options["hsv_lower"], options["hsv_upper"])
        self.set_min_chroma(options.get("min_chroma", 0))
        self.roi_side_margin_ratio = validate_side_margin(options.get("roi_side_margin_ratio", 0.0))
        kernel_size = int(options["morph_kernel_px"])
        if kernel_size < 1 or kernel_size % 2 == 0:
            raise ValueError("tennis morph_kernel_px must be a positive odd integer")
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))

    def get_hsv_bounds(self) -> tuple[list[int], list[int]]:
        with self._hsv_lock:
            return self.lower.tolist(), self.upper.tolist()

    @staticmethod
    def validate_hsv_bounds(lower: Any, upper: Any) -> tuple[np.ndarray, np.ndarray]:
        lower = np.asarray(lower, dtype=float)
        upper = np.asarray(upper, dtype=float)
        if (lower.shape != (3,) or upper.shape != (3,)
                or not np.all(np.isfinite(lower)) or not np.all(np.isfinite(upper))
                or np.any(lower != np.floor(lower)) or np.any(upper != np.floor(upper))
                or np.any(lower < 0) or np.any(upper > [179, 255, 255])
                or np.any(lower > upper)):
            raise ValueError("tennis HSV bounds must be ordered H:0..179, S/V:0..255")
        return lower.astype(np.uint8), upper.astype(np.uint8)

    def set_hsv_bounds(self, lower: Any, upper: Any) -> None:
        lower, upper = self.validate_hsv_bounds(lower, upper)
        with self._hsv_lock:
            self.lower = lower
            self.upper = upper

    def get_min_chroma(self) -> int:
        with self._hsv_lock:
            return self.min_chroma

    def set_min_chroma(self, value: Any) -> None:
        if type(value) is not int or not 0 <= value <= 255:
            raise ValueError("tennis min_chroma must be an integer 0..255")
        with self._hsv_lock:
            self.min_chroma = value

    def last_frame(self) -> tuple[np.ndarray, float, float] | None:
        """Most recent (BGR frame, time.time() stamp, conf) passed to predict()."""
        return self._last_frame

    def _side_margin(self, width: int) -> int:
        return side_margin_px(width, self.roi_side_margin_ratio)

    def draw_roi(self, image: np.ndarray) -> np.ndarray:
        return draw_side_roi(image, self.roi_side_margin_ratio)

    @staticmethod
    def to_hsv(image: np.ndarray) -> np.ndarray:
        """The exact HSV image thresholded by the detector (also used for colour picking)."""
        return cv2.cvtColor(cv2.GaussianBlur(image, (3, 3), 0), cv2.COLOR_BGR2HSV)

    def hsv_masks(self, image: np.ndarray, lower: np.ndarray, upper: np.ndarray,
                  min_chroma: int | None = None) -> tuple[np.ndarray, np.ndarray]:
        """Raw inRange mask (after the chroma floor) and the morphologically cleaned mask."""
        hsv = self.to_hsv(image)
        if min_chroma is None:
            min_chroma = self.get_min_chroma()
        colour = cv2.inRange(hsv, lower, upper)
        if min_chroma > 0:
            # Chroma S*V/255 equals max(B,G,R) - min(B,G,R). In shadow or backlight,
            # sensor noise inflates S on dark grey ground/walls while their chroma
            # stays low; a shaded ball keeps a visibly coloured chroma.
            chroma = (hsv[:, :, 1].astype(np.uint16) * hsv[:, :, 2] + 127) // 255
            colour[chroma < min_chroma] = 0
        cleaned = cv2.morphologyEx(colour, cv2.MORPH_CLOSE, self.kernel)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_OPEN, self.kernel)
        return colour, cleaned

    def predict(self, image: np.ndarray, hsv: tuple[Any, Any] | None = None,
                **kwargs: Any) -> list[Any]:
        """Detect balls; ``hsv`` overrides the bounds for a preview without caching the frame."""
        return self.preview(image, hsv=hsv, **kwargs)[0]

    def preview(self, image: np.ndarray, hsv: tuple[Any, Any] | None = None,
                **kwargs: Any) -> tuple[list[Any], np.ndarray]:
        """Return the detections and the exact pre-morphology colour mask."""
        o = self.options
        h, w = image.shape[:2]
        side_margin = self._side_margin(w)
        if hsv is None:
            self._last_frame = (image.copy(), time.time(), float(kwargs.get("conf", 0.0)))
            with self._hsv_lock:
                lower, upper = self.lower, self.upper
        else:
            lower, upper = self.validate_hsv_bounds(*hsv)
        colour, cleaned = self.hsv_masks(image, lower, upper)
        contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if not float(o["min_area_px"]) <= area <= float(o["max_area_fraction"]) * h * w:
                continue
            x, y, bw, bh = cv2.boundingRect(contour)
            # An incomplete silhouette gives an unreliable centre and grasp size.
            if x <= 0 or y <= 0 or x + bw >= w or y + bh >= h:
                continue
            if x < side_margin or x + bw > w - side_margin:
                continue
            aspect = min(bw, bh) / max(bw, bh)
            perimeter = cv2.arcLength(contour, True)
            if perimeter <= 0:
                continue
            circularity = min(1.0, 4.0 * np.pi * area / perimeter**2)
            hull_area = cv2.contourArea(cv2.convexHull(contour))
            solidity = area / hull_area if hull_area > 0 else 0.0
            (_, _), radius = cv2.minEnclosingCircle(contour)
            fill = min(1.0, area / (np.pi * radius**2)) if radius > 0 else 0.0
            if (aspect < float(o["min_aspect_ratio"])
                    or circularity < float(o["min_circularity"])
                    or solidity < float(o["min_solidity"])
                    or fill < float(o["min_circle_fill"])):
                continue
            local = np.zeros((bh, bw), dtype=np.uint8)
            cv2.drawContours(local, [contour - [x, y]], -1, 1, cv2.FILLED)
            pixels = local > 0
            colour_fraction = float(np.count_nonzero(colour[y:y+bh, x:x+bw][pixels])) / np.count_nonzero(pixels)
            if colour_fraction < float(o["min_colour_fraction"]):
                continue
            # A shape quality score, not a calibrated class probability.
            score = float(np.mean([aspect, circularity, solidity, fill, colour_fraction]))
            if score < float(kwargs.get("conf", 0.0)):
                continue
            # Axis-aligned bounds avoid unstable contour rotation on a round ball.
            points = np.array([[x, y], [x+bw-1, y], [x+bw-1, y+bh-1], [x, y+bh-1]], dtype=np.float32)
            candidates.append((score, points, (x, y, x+bw-1, y+bh-1), local))
        candidates.sort(key=lambda item: item[0], reverse=True)
        candidates = candidates[:max(1, int(o["max_det"]))]
        count = len(candidates)
        masks = np.zeros((count, h, w), dtype=np.uint8)
        for i, (_, _, (x1, y1, x2, y2), local) in enumerate(candidates):
            masks[i, y1:y2+1, x1:x2+1] = local
        obb = _OBB(
            cls=np.zeros(count, dtype=np.float32),
            conf=np.asarray([c[0] for c in candidates], dtype=np.float32),
            xyxy=np.asarray([c[2] for c in candidates], dtype=np.float32).reshape(count, 4),
            xyxyxyxy=np.asarray([c[1] for c in candidates], dtype=np.float32).reshape(count, 4, 2),
        )
        return [SimpleNamespace(obb=obb, boxes=[None] * count,
                                masks=SimpleNamespace(data=masks.view(_Array)),
                                names={0: str(o["class_name"])}, orig_shape=(h, w))], colour
