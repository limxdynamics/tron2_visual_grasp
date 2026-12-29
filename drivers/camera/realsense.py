"""Intel RealSense camera driver.

RealsenseCamera:
  open() / close(): manage the pyrealsense2 pipeline.
  get_frame(): return color-aligned BGR and depth-mm frames.
  K / D: camera matrix and distortion coefficients.
"""
from __future__ import annotations

import numpy as np
from pathlib import Path
from typing import Optional, Tuple

from .base import CameraDriver, CameraFrameError


class RealsenseCamera(CameraDriver):
    """Intel RealSense RGB-D camera driver."""

    def __init__(
        self,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
        calib_dir: Optional[str] = None,
        serial: Optional[str] = None,
        model: Optional[str] = None,
        record_path: Optional[str] = None,
        auto_exposure: bool = True,
        exposure_us: Optional[float] = None,
        auto_exposure_setpoint: Optional[int] = None,
        auto_white_balance: Optional[bool] = None,
        white_balance_k: Optional[float] = None,
    ) -> None:
        self._w = width
        self._h = height
        self._fps = fps
        self._calib_dir = Path(calib_dir) if calib_dir else None
        self._serial = str(serial) if serial else None
        self._model = (model or "").lower()
        self._record_path = str(record_path) if record_path else None
        self._auto_exposure = bool(auto_exposure)
        self._exposure_us = float(exposure_us) if exposure_us is not None else None
        if auto_exposure_setpoint is not None and (
            type(auto_exposure_setpoint) is not int or auto_exposure_setpoint <= 0
        ):
            raise ValueError("camera.auto_exposure_setpoint must be a positive integer or null")
        self._auto_exposure_setpoint = auto_exposure_setpoint
        if auto_white_balance is not None and type(auto_white_balance) is not bool:
            raise ValueError("camera.auto_white_balance must be true, false or null")
        self._auto_white_balance = auto_white_balance
        self._white_balance_k = float(white_balance_k) if white_balance_k is not None else None
        if auto_white_balance is False and self._white_balance_k is None:
            raise ValueError("camera.white_balance_k is required when camera.auto_white_balance is false")

        self._pipeline = None
        self._align = None
        self._recorder = None
        self._rs = None
        self._color_sensor = None
        self._depth_scale_mm: float = 1.0   # raw uint16 to mm
        self._K: Optional[np.ndarray] = None
        self._D: Optional[np.ndarray] = None
        self._aruco = None
        self._reset_frame_failures()

    # Lifecycle

    def open(self) -> None:
        try:
            import pyrealsense2 as rs
        except ImportError as e:
            raise RuntimeError(f"pyrealsense2 is not installed: {e}") from e

        errors = []
        serial = self._resolve_serial(rs)
        for width, height, fps in self._profile_candidates():
            pipeline = rs.pipeline()
            config = rs.config()
            if serial:
                # Without this librealsense grabs whichever device enumerates first,
                # which silently picks the wrong camera on a multi-camera host.
                config.enable_device(serial)
            config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
            config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
            if self._record_path:
                config.enable_record_to_file(self._record_path)
            try:
                profile = pipeline.start(config)
                self._pipeline = pipeline
                self._align = rs.align(rs.stream.color)
                if self._record_path:
                    self._recorder = profile.get_device().as_recorder()
                    self._recorder.pause()
                self._w, self._h, self._fps = width, height, fps
                self._reset_frame_failures()
                break
            except RuntimeError as e:
                errors.append(f"{width}x{height}@{fps}: {e}")
                try:
                    pipeline.stop()
                except Exception:
                    pass
        else:
            raise RuntimeError(
                "RealSense camera not found or no RGB-D profile is available:\n  "
                + "\n  ".join(errors)
                + "\n  Check USB connection or other camera clients."
            )

        # Intrinsics
        intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        cx = getattr(intr, "ppx", getattr(intr, "cx", None))
        cy = getattr(intr, "ppy", getattr(intr, "cy", None))
        if cx is None or cy is None:
            raise RuntimeError(f"Invalid RealSense intrinsics: {intr!r}")
        self._K = np.array([
            [intr.fx, 0,        cx],
            [0,        intr.fy, cy],
            [0,        0,       1      ],
        ], dtype=np.float64)

        # raw uint16 * depth_scale (m/unit) * 1000 -> mm
        dev = profile.get_device()
        ds = dev.first_depth_sensor().get_depth_scale()
        self._depth_scale_mm = ds * 1000.0
        self._rs = rs
        self._color_sensor = self._find_color_sensor(rs, dev)
        try:
            exposure_status = self._configure_color_exposure(dev)
            white_balance_status = self._configure_white_balance()
        except (RuntimeError, ValueError):
            self.close()
            raise

        self._D = self._load_distortion()
        print(f"[RealsenseCamera] Ready ({dev.get_info(rs.camera_info.name)} "
              f"SN={dev.get_info(rs.camera_info.serial_number)}, "
              f"{intr.width}x{intr.height}, depth_scale={ds:.6f} m/unit, "
              f"exposure={exposure_status}, white_balance={white_balance_status})")

    def _resolve_serial(self, rs) -> Optional[str]:
        """Serial of the device to open, from camera.serial or camera.type."""
        devices = [
            (d.get_info(rs.camera_info.name), d.get_info(rs.camera_info.serial_number))
            for d in rs.context().query_devices()
        ]
        if self._serial:
            if not any(sn == self._serial for _, sn in devices):
                raise RuntimeError(
                    f"RealSense serial {self._serial} not connected. Found: "
                    + (", ".join(f"{n} ({s})" for n, s in devices) or "none")
                )
            return self._serial

        wanted = "d405" if "d405" in self._model else None
        if wanted is None:
            return None
        matches = [(n, s) for n, s in devices if wanted in n.lower().replace(" ", "")]
        if not matches:
            raise RuntimeError(
                f"No RealSense {wanted.upper()} connected (camera.type={self._model!r}). Found: "
                + (", ".join(f"{n} ({s})" for n, s in devices) or "none")
                + "\n  Fix camera.type or set camera.serial in config/default.yaml."
            )
        if len(matches) > 1:
            raise RuntimeError(
                f"Several RealSense {wanted.upper()} units connected; set camera.serial. "
                + ", ".join(f"{n} ({s})" for n, s in matches)
            )
        return matches[0][1]

    def close(self) -> None:
        if self._pipeline is not None:
            try:
                self._pipeline.stop()
            except Exception:
                pass
            self._pipeline = None
            self._recorder = None
            self._color_sensor = None

    def resume_recording(self) -> None:
        if self._recorder is None:
            raise RuntimeError("RealSense recording is not configured")
        self._recorder.resume()

    def pause_recording(self) -> None:
        if self._recorder is None:
            raise RuntimeError("RealSense recording is not configured")
        self._recorder.pause()

    # Frames

    def get_frame(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        if self._pipeline is None:
            return None, None
        try:
            frames = self._pipeline.wait_for_frames(500)
            aligned = self._align.process(frames)
            cf = aligned.get_color_frame()
            df = aligned.get_depth_frame()
            if not cf or not df:
                self._record_frame_failure("missing color or depth frame")
                return None, None

            color_bgr = np.asanyarray(cf.get_data())
            depth_raw = np.asanyarray(df.get_data())   # uint16, depth units
            depth_mm  = (depth_raw * self._depth_scale_mm).astype(np.uint16)
            self._reset_frame_failures()
            return color_bgr, depth_mm
        except CameraFrameError:
            raise
        except RuntimeError as exc:
            self._record_frame_failure(str(exc))
            return None, None

    # Intrinsics

    @property
    def K(self) -> np.ndarray:
        if self._K is None:
            raise RuntimeError("Camera is not open")
        return self._K

    @property
    def D(self) -> np.ndarray:
        if self._D is None:
            raise RuntimeError("Camera is not open")
        return self._D

    # Exposure

    def get_exposure_controls(self) -> Optional[dict]:
        sensor = self._require_color_sensor()
        exposure = self._rs.option.exposure
        automatic = self._rs.option.enable_auto_exposure
        if not sensor.supports(exposure) or not sensor.supports(automatic):
            return None
        limits = sensor.get_option_range(exposure)
        return {
            "auto": bool(sensor.get_option(automatic)),
            "value": float(sensor.get_option(exposure)),
            "min": float(limits.min), "max": float(limits.max),
            "step": float(limits.step) or 1.0,
        }

    @property
    def auto_exposure(self) -> bool:
        return self._auto_exposure

    @property
    def exposure_us(self) -> Optional[float]:
        return self._exposure_us

    @property
    def exposure_range_us(self) -> Tuple[float, float]:
        sensor = self._require_color_sensor()
        limits = sensor.get_option_range(self._rs.option.exposure)
        return float(limits.min), float(limits.max)

    def set_auto_exposure(self, enabled: bool) -> None:
        sensor = self._require_color_sensor()
        option = self._rs.option.enable_auto_exposure
        if not sensor.supports(option):
            raise RuntimeError("RealSense color sensor does not support automatic exposure control")
        sensor.set_option(option, 1.0 if enabled else 0.0)
        self._auto_exposure = bool(enabled)

    def set_exposure_us(self, exposure_us: float) -> None:
        sensor = self._require_color_sensor()
        option = self._rs.option.exposure
        if not sensor.supports(option):
            raise RuntimeError("RealSense color sensor does not support manual exposure control")
        value = float(exposure_us)
        low, high = self.exposure_range_us
        if not low <= value <= high:
            raise ValueError(
                f"exposure_us={value:g} is outside the supported range {low:g}..{high:g} us"
            )
        if self._auto_exposure:
            # librealsense keeps overriding the manual value while auto exposure runs.
            self.set_auto_exposure(False)
        sensor.set_option(option, value)
        self._exposure_us = value

    # White balance

    def get_white_balance_controls(self) -> Optional[dict]:
        sensor = self._require_color_sensor()
        kelvin = self._rs.option.white_balance
        automatic = self._rs.option.enable_auto_white_balance
        if not sensor.supports(kelvin) or not sensor.supports(automatic):
            return None
        limits = sensor.get_option_range(kelvin)
        return {
            "auto": bool(sensor.get_option(automatic)),
            "value": float(sensor.get_option(kelvin)),
            "min": float(limits.min), "max": float(limits.max),
            "step": float(limits.step) or 1.0,
        }

    def set_auto_white_balance(self, enabled: bool) -> None:
        sensor = self._require_color_sensor()
        option = self._rs.option.enable_auto_white_balance
        if not sensor.supports(option):
            raise RuntimeError("RealSense color sensor does not support automatic white balance")
        sensor.set_option(option, 1.0 if enabled else 0.0)
        self._auto_white_balance = bool(enabled)

    def set_white_balance_k(self, kelvin: float) -> None:
        sensor = self._require_color_sensor()
        option = self._rs.option.white_balance
        if not sensor.supports(option):
            raise RuntimeError("RealSense color sensor does not support manual white balance")
        value = float(kelvin)
        limits = sensor.get_option_range(option)
        if not limits.min <= value <= limits.max:
            raise ValueError(
                f"white_balance_k={value:g} is outside the supported range "
                f"{limits.min:g}..{limits.max:g} K"
            )
        # Like exposure, auto white balance keeps overriding a manual value.
        self.set_auto_white_balance(False)
        sensor.set_option(option, value)
        self._white_balance_k = value

    # Internals

    def _find_color_sensor(self, rs, device):
        sensor = next(
            (
                candidate
                for candidate in device.query_sensors()
                if any(profile.stream_type() == rs.stream.color
                       for profile in candidate.get_stream_profiles())
            ),
            None,
        )
        if sensor is None:
            raise RuntimeError("RealSense color stream sensor is unavailable; cannot configure exposure")
        return sensor

    def _require_color_sensor(self):
        if self._rs is None or self._color_sensor is None:
            raise RuntimeError("Camera is not open")
        return self._color_sensor

    def _configure_color_exposure(self, device) -> str:
        self.set_auto_exposure(self._auto_exposure)
        if self._auto_exposure:
            target = self._auto_exposure_setpoint
            if target is not None:
                # D405 color shares the stereo sensor; this control does not
                # adjust a separate RGB sensor on other RealSense models.
                if not self._require_color_sensor().is_depth_sensor():
                    raise RuntimeError(
                        "camera.auto_exposure_setpoint requires color on the depth sensor"
                    )
                advanced = self._rs.rs400_advanced_mode(device)
                if not advanced.is_enabled():
                    raise RuntimeError(
                        "camera.auto_exposure_setpoint requires enabled RealSense advanced mode; "
                        "enable it separately while camera tasks are stopped"
                    )
                control = advanced.get_ae_control()
                control.meanIntensitySetPoint = target
                advanced.set_ae_control(control)
                actual = advanced.get_ae_control().meanIntensitySetPoint
                if actual != target:
                    raise RuntimeError(
                        f"RealSense auto exposure setpoint readback {actual} != requested {target}"
                    )
                return f"auto (setpoint={actual})"
            return "auto"
        if self._exposure_us is None:
            raise ValueError("camera.exposure_us is required when camera.auto_exposure is false")
        self.set_exposure_us(self._exposure_us)
        return f"manual {self._exposure_us:g} us"

    def _configure_white_balance(self) -> str:
        if self._auto_white_balance is None:
            return "device default"
        if self._auto_white_balance:
            self.set_auto_white_balance(True)
            return "auto"
        self.set_white_balance_k(self._white_balance_k)
        return f"manual {self._white_balance_k:g} K"

    def _load_distortion(self) -> np.ndarray:
        if self._calib_dir is not None:
            npz_path = self._calib_dir / "intrinsics.npz"
            if npz_path.exists():
                try:
                    data = np.load(str(npz_path))
                    D = data["dist_coeffs"].flatten()
                    if abs(D[0]) > 5.0:
                        print(f"[RealsenseCamera] Invalid k1={D[0]:.2f}; using zero distortion")
                        return np.zeros((1, 5), dtype=np.float64)
                    return D.reshape(1, -1)
                except Exception as exc:
                    print(f"[RealsenseCamera] Unable to read lens distortion from "
                          f"{npz_path}: {exc}; using zero distortion")
        return np.zeros((1, 5), dtype=np.float64)

    def _profile_candidates(self) -> list[tuple[int, int, int]]:
        requested = (int(self._w), int(self._h), int(self._fps))
        candidates = [
            requested,
            (1280, 720, 15),
            (848, 480, 30),
            (640, 480, 30),
            (640, 480, 15),
        ]
        unique = []
        seen = set()
        for item in candidates:
            if item not in seen:
                unique.append(item)
                seen.add(item)
        return unique
