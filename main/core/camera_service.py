import time
from dataclasses import dataclass
from typing import Optional, Tuple
import cv2
import numpy as np

from . import config as cfg
from .auto_exposure import AdaptiveEnhancer, AutoExposure


@dataclass
class FramePacket:
    frame: np.ndarray
    timestamp: float
    dt: float
    cap_ms: float
    is_fresh: bool = True
    exp: int = cfg.EXPOSURE_VAL
    gain: int = 0
    enhance_mode: str = "OFF"
    raw_mean: float = 0.0


class CameraService:
    """Shared camera service with duplicate rejection, AutoExposure, and AdaptiveEnhancer."""

    def __init__(
        self,
        cam_index: int = cfg.CAMERA_INDEX,
        width: int = cfg.IMG_W,
        height: int = cfg.IMG_H,
        target_fps: int = cfg.TARGET_FPS,
        use_dshow: bool = cfg.USE_DSHOW,
    ):
        self.cam_index = cam_index
        self.width = width
        self.height = height
        self.target_fps = target_fps
        self.use_dshow = use_dshow

        self._cap: Optional[cv2.VideoCapture] = None
        self._ae: Optional[AutoExposure] = None
        self._enhancer: Optional[AdaptiveEnhancer] = None

        self._exposure_val: int = cfg.AE_START_EXP if cfg.ENABLE_AUTO_EXPOSURE else cfg.EXPOSURE_VAL
        self._exposure_locked: bool = False
        self._last_thumb: Optional[np.ndarray] = None
        self._last_fresh_ts: Optional[float] = None
        self._paused: bool = False

        # Runtime diagnostics
        self.frames_ok: int = 0
        self.duplicates_skipped: int = 0

    @property
    def is_open(self) -> bool:
        return self._cap is not None and self._cap.isOpened()

    @property
    def exposure_val(self) -> int:
        if self._ae is not None and self._ae.exp is not None:
            return int(self._ae.exp)
        return self._exposure_val

    @property
    def exposure_locked(self) -> bool:
        return self._exposure_locked

    def set_exposure_lock(self, locked: bool) -> None:
        """Freeze minor AE adjustments while tracking a drone (emergency jumps still active)."""
        self._exposure_locked = bool(locked)

    def open(self) -> bool:
        """Open camera stream and initialize AutoExposure + AdaptiveEnhancer."""
        if self.is_open:
            self._paused = False
            return True

        backend = cv2.CAP_DSHOW if self.use_dshow else cv2.CAP_ANY
        cap = cv2.VideoCapture(self.cam_index, backend)
        if not cap.isOpened():
            print(f"[Camera] ERROR: Failed to open camera index {self.cam_index}")
            return False

        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.target_fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        # Initialize AutoExposure (or fallback to fixed manual exposure)
        if cfg.ENABLE_AUTO_EXPOSURE:
            self._ae = AutoExposure(
                cap,
                exp_bright=cfg.AE_EXP_BRIGHT,
                exp_dark=cfg.AE_EXP_DARK,
                start_exp=cfg.AE_START_EXP,
                target=cfg.AE_TARGET_MEAN,
                use_gain=cfg.AE_USE_GAIN,
            )
            self._exposure_val = int(self._ae.exp)
        else:
            self._ae = None
            if cfg.MANUAL_EXPOSURE:
                cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
                cap.set(cv2.CAP_PROP_EXPOSURE, self._exposure_val)

        # Initialize AdaptiveEnhancer (SKY / LOW_LIGHT / OFF)
        if cfg.ENABLE_ADAPTIVE_ENHANCER:
            self._enhancer = AdaptiveEnhancer(
                sky_on_exp=cfg.ENH_SKY_ON_EXP,
                sky_off_exp=cfg.ENH_SKY_OFF_EXP,
            )
        else:
            self._enhancer = None

        self._cap = cap
        self._paused = False
        self._last_thumb = None
        self._last_fresh_ts = None

        actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        print(
            f"[Camera] Opened index={self.cam_index} ({actual_w}x{actual_h}, "
            f"AE={'ON' if self._ae else 'OFF'}, ENH={'ON' if self._enhancer else 'OFF'}, "
            f"exp={self.exposure_val})"
        )
        return True

    def pause(self) -> None:
        """Release camera hardware during Mode D Standby to save power."""
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        self._ae = None
        self._paused = True
        self._last_thumb = None
        self._last_fresh_ts = None
        print("[Camera] Paused (Standby)")

    def resume(self) -> bool:
        """Re-open camera and re-bind AutoExposure when waking from Standby."""
        if self.is_open:
            self._paused = False
            return True
        return self.open()

    def set_exposure(self, value: int) -> None:
        """Manual exposure override for testing (synchronized with AutoExposure)."""
        if self._ae is not None:
            self._ae.set_exposure(int(value))
            self._exposure_val = int(self._ae.exp)
        else:
            self._exposure_val = max(-13, min(-1, int(value)))
            if self.is_open and self._cap is not None:
                self._cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
                self._cap.set(cv2.CAP_PROP_EXPOSURE, self._exposure_val)
        print(f"[Camera] Exposure set to {self.exposure_val}")

    def adjust_exposure(self, delta: int) -> None:
        self.set_exposure(self.exposure_val + delta)

    def _is_duplicate(self, raw_frame: np.ndarray) -> bool:
        """Fast strided check on RAW frame to skip repeated USB driver frames."""
        thumb = raw_frame[::16, ::16, 1]
        if self._last_thumb is None or thumb.shape != self._last_thumb.shape:
            self._last_thumb = thumb.copy()
            return False

        mean_diff = float(cv2.absdiff(thumb, self._last_thumb).mean())
        if mean_diff < cfg.DUP_FRAME_DIFF_THRESH:
            return True

        self._last_thumb = thumb.copy()
        return False

    def _process_vision(
        self, raw_frame: np.ndarray
    ) -> Tuple[np.ndarray, int, int, str, float]:
        """Run AutoExposure on RAW frame first, then apply AdaptiveEnhancer."""
        exp_val = self._exposure_val
        gain_val = 0
        enh_mode = "OFF"
        raw_mean = 0.0

        if self._ae is not None:
            stats = self._ae.update(raw_frame, locked=self._exposure_locked)
            exp_val = int(self._ae.exp)
            gain_val = int(self._ae.gain)
            self._exposure_val = exp_val
            raw_mean = float(stats["mean"])

            if self._enhancer is not None:
                enh_mode = self._enhancer.update_state(exp_val, self._ae.exp_bright, raw_mean)
                out_frame = self._enhancer.apply(raw_frame)
                return out_frame, exp_val, gain_val, enh_mode, raw_mean

        elif self._enhancer is not None:
            small = cv2.resize(raw_frame, (160, 120), interpolation=cv2.INTER_AREA)
            raw_mean = float(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).mean())
            enh_mode = self._enhancer.update_state(exp_val, cfg.AE_EXP_BRIGHT, raw_mean)
            out_frame = self._enhancer.apply(raw_frame)
            return out_frame, exp_val, gain_val, enh_mode, raw_mean

        return raw_frame, exp_val, gain_val, enh_mode, raw_mean

    def read(self, lock_exposure: Optional[bool] = None) -> Optional[FramePacket]:
        """Read one fresh frame, update AE on raw pixels, and return enhanced FramePacket."""
        if self._paused or not self.is_open or self._cap is None:
            return None

        if lock_exposure is not None:
            self._exposure_locked = bool(lock_exposure)

        t_start = time.perf_counter()
        raw_frame = None
        is_fresh = False

        for attempt in range(cfg.MAX_DUP_RETRIES + 1):
            ret, frame = self._cap.read()
            if not ret or frame is None:
                return None

            raw_frame = frame
            if not self._is_duplicate(raw_frame):
                is_fresh = True
                break

            self.duplicates_skipped += 1
            if attempt < cfg.MAX_DUP_RETRIES:
                time.sleep(0.002)

        if raw_frame is None:
            return None

        out_frame, exp_val, gain_val, enh_mode, raw_mean = self._process_vision(raw_frame)

        now = time.perf_counter()
        dt = (now - self._last_fresh_ts) if self._last_fresh_ts is not None else (1.0 / self.target_fps)
        dt = max(1e-4, min(dt, 0.5))
        self._last_fresh_ts = now
        self.frames_ok += 1

        return FramePacket(
            frame=out_frame,
            timestamp=now,
            dt=dt,
            cap_ms=(now - t_start) * 1000.0,
            is_fresh=is_fresh,
            exp=exp_val,
            gain=gain_val,
            enhance_mode=enh_mode,
            raw_mean=raw_mean,
        )

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        self._ae = None
        self._paused = False
        self._last_thumb = None
        print("[Camera] Closed")