import csv
import math
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Deque, List, Optional, Tuple
import cv2
import numpy as np
from ultralytics import YOLO

from core import config as cfg
from core.base_mode import (
    AlertEvent,
    BaseMode,
    ModeContext,
    ModeOutput,
    MotionCommand,
    TelemetryState,
)
from .tracking_math import DualAxisTracker, DualTrackResult, angle_to_clock_hour


@dataclass
class DetectionBox:
    x1: float
    y1: float
    x2: float
    y2: float
    cx: float
    cy: float
    w: float
    h: float
    area: float
    conf: float
    edge_x: bool
    edge_y: bool


class ModeACSVLogger:
    """Structured CSV logger for lab evaluation & before/after comparisons."""

    HEADER = [
        "t_s", "dt_ms", "cap_ms", "yolo_ms", "state", "det", "conf",
        "cx", "cy", "box_w", "box_h", "edge_x", "edge_y",
        "ex_raw", "ey_raw", "ex_filt", "ey_filt",
        "vx_px_s", "vy_px_s", "w_pan_p", "w_pan_d", "w_pan_ff", "w_pan_cmd",
        "w_tilt_p", "w_tilt_d", "w_tilt_ff", "tilt_cmd",
        "esp_pan", "esp_tilt", "drone_pan", "clock_hr",
        "pan_dz", "tilt_dz", "ff_cut_x", "ff_cut_y",
        "armed", "scan_en", "ff_en", "dz_en",
    ]

    def __init__(self, log_dir: Path = cfg.LOG_DIR):
        self.log_dir = Path(log_dir)
        self._file = None
        self._writer = None
        self._t0 = 0.0
        self.active = False
        self.filepath: Optional[Path] = None
        self.rows_written = 0


    def start(self, tag: str = "run") -> Path:
        self.stop()
        self.log_dir.mkdir(parents=True, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.filepath = self.log_dir / f"mode_a_{tag}_{ts}.csv"
        self._file = open(self.filepath, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        self._writer.writerow(self.HEADER)
        self._t0 = time.perf_counter()
        self.rows_written = 0
        self.active = True
        print(f"[ModeA-CSV] Recording started -> {self.filepath}")
        return self.filepath

    def log(self, row: List) -> None:
        if not self.active or self._writer is None:
            return
        self._writer.writerow(row)
        self.rows_written += 1

    def elapsed_s(self) -> float:
        return time.perf_counter() - self._t0 if self.active else 0.0

    def stop(self) -> None:
        if self._file is not None:
            self._file.flush()
            self._file.close()
            self._file = None
            self._writer = None
            print(f"[ModeA-CSV] Recording saved ({self.rows_written} rows) -> {self.filepath}")
        self.active = False


class ModeADrone(BaseMode):
    """
    Mode A (Anti-Drone Sky Shield):
      - 2-Layer Step-and-Stare Zigzag Scan (30 deg step, 1.2s dwell, -15/-37 deg Tilt)
      - Joystick override + Sector Scan lock (+/-60 deg) + ZERO support
      - 3-of-5 Confirmation Filter (anti false-positive)
      - Fast Kalman + PD + Anti-Overshoot FF + Hysteresis Deadzone
      - 3-Stage Recovery (COASTING -> LOCAL_SEARCH -> SCANNING)
      - Smart Alert Cooldown + Wire Limit Warning + Radar/RF Cueing Hook
    """

    name = "MODE_A"

    def __init__(
        self,
        model: Optional[YOLO] = None,
        model_path: Path = cfg.MODEL_PATH,
        armed: bool = True,
        scan_enabled: bool = True,
    ):
        self.model = model if model is not None else YOLO(str(model_path))
        self.tracker = DualAxisTracker(cfg.IMG_W, cfg.IMG_H)
        self.csv_logger = ModeACSVLogger()

        # Runtime switches (useful for both field & lab evaluation)
        self.armed: bool = bool(armed)
        self.scan_enabled: bool = bool(scan_enabled)
        self.ff_enabled: bool = True
        self.dz_enabled: bool = True

        # Internal state machine: SCANNING | CONFIRMING | TRACKING | LOCKED | COASTING | LOCAL_SEARCH | CUED
        self.state: str = "SCANNING"
        self._confirm_buf: Deque[bool] = deque(maxlen=cfg.CONFIRM_WINDOW_FRAMES)
        self._confirm_start_t: float = 0.0
        self._last_det: Optional[DetectionBox] = None
        self._last_box_diag: float = 100.0
        self._coast_start_t: float = 0.0

        # 2-Layer Step-and-Stare Scan state
        self._scan_layer: int = 0       # 0 -> -15 deg, 1 -> -37 deg
        self._scan_dir: int = 1         # +1 right, -1 left
        self._scan_waypoints: List[float] = []
        self._scan_wp_idx: int = 0
        self._scan_moving: bool = False
        self._scan_dwell_start_t: float = 0.0
        self._scan_cmd_sent: bool = False

        # Sector Scan (Scenario 13)
        self.sector_enabled: bool = False
        self.sector_center_pan: float = 0.0
        self._manual_tilt_deg: float = cfg.SCAN_TILT_LAYERS_DEG[0]
        self._was_joy_active: bool = False

        # Local Search state (Stage 2 recovery)
        self._local_targets: List[Tuple[float, float]] = []
        self._local_idx: int = 0
        self._local_start_t: float = 0.0
        self._local_cmd_sent: bool = False

        # External Radar/RF Cue state (Scenario 14)
        self._cue_target: Optional[Tuple[float, float]] = None
        self._cue_start_t: float = 0.0
        self._cue_cmd_sent: bool = False

        # Alert anti-spam state (Scenario 6)
        self._last_alert_t: float = 0.0
        self._last_alert_clock: Optional[int] = None
        self._last_limit_alert_t: float = 0.0

        # Pending disarm stop pulse
        self._need_disarm_stop: bool = False

    # ------------------------------------------------------------------
    # External Controls & Hooks
    # ------------------------------------------------------------------
    def set_armed(self, armed: bool) -> None:
        self.armed = bool(armed)
        if not self.armed:
            self._need_disarm_stop = True
        print(f"[ModeA] Motors {'ARMED' if self.armed else 'DISARMED'}")

    def set_scan_enabled(self, enabled: bool) -> None:
        self.scan_enabled = bool(enabled)
        self._scan_cmd_sent = False
        print(f"[ModeA] Auto-Scan {'ON' if self.scan_enabled else 'OFF'}")

    def toggle_sector_scan(self, center_pan_deg: float) -> None:
        self.sector_enabled = not self.sector_enabled
        self.sector_center_pan = float(
            np.clip(center_pan_deg, cfg.SCAN_PAN_MIN_DEG, cfg.SCAN_PAN_MAX_DEG)
        )
        self._rebuild_scan_waypoints(current_pan=center_pan_deg)
        if self.sector_enabled:
            print(
                f"[ModeA] Sector Scan ON (center={self.sector_center_pan:+.1f} deg, "
                f"+/-{cfg.SECTOR_HALF_WIDTH_DEG:.0f} deg)"
            )
        else:
            print("[ModeA] Sector Scan OFF (Full 330 deg 2-Layer Scan)")

    def cue_to_angle(self, pan_deg: float, tilt_deg: float = -20.0) -> None:
        """Hook for external Radar/RF/Acoustic sensor cueing (Scenario 14)."""
        p = float(np.clip(pan_deg, cfg.SCAN_PAN_MIN_DEG, cfg.SCAN_PAN_MAX_DEG))
        t = float(np.clip(tilt_deg, cfg.TILT_MIN_DEG, cfg.TILT_MAX_DEG))
        if self.state in ("TRACKING", "LOCKED"):
            return  # Do not interrupt an already locked visual target
        self._cue_target = (p, t)
        self._cue_start_t = time.perf_counter()
        self._cue_cmd_sent = False
        self.state = "CUED"
        print(f"[ModeA] External cue received -> pan={p:+.1f}, tilt={t:+.1f}")

    # ------------------------------------------------------------------
    # BaseMode Lifecycle
    # ------------------------------------------------------------------
    def on_enter(self, telemetry: TelemetryState) -> None:
        self.tracker.clear()
        self._confirm_buf.clear()
        self._last_det = None
        self._last_alert_t = 0.0
        self._last_alert_clock = None
        self._last_limit_alert_t = 0.0
        self._was_joy_active = False
        self._cue_target = None

        self.state = "SCANNING"
        self._scan_layer = 0
        self._scan_dir = 1
        self._manual_tilt_deg = telemetry.tilt_deg
        self._rebuild_scan_waypoints(current_pan=telemetry.pan_deg)
        print(
            f"[ModeA] Entered (armed={int(self.armed)}, scan={int(self.scan_enabled)}, "
            f"pan={telemetry.pan_deg:+.1f}, tilt={telemetry.tilt_deg:+.1f})"
        )

    def on_exit(self) -> None:
        self.tracker.clear()
        self._confirm_buf.clear()
        self._last_det = None
        self._cue_target = None
        if self.csv_logger.active:
            self.csv_logger.stop()
        print("[ModeA] Exited cleanly")

    # ------------------------------------------------------------------
    # Scan Waypoint Planner (2-Layer Zigzag + Optional Sector Restriction)
    # ------------------------------------------------------------------
    def _rebuild_scan_waypoints(self, current_pan: float) -> None:
        if self.sector_enabled:
            p_min = max(cfg.SCAN_PAN_MIN_DEG, self.sector_center_pan - cfg.SECTOR_HALF_WIDTH_DEG)
            p_max = min(cfg.SCAN_PAN_MAX_DEG, self.sector_center_pan + cfg.SECTOR_HALF_WIDTH_DEG)
        else:
            p_min = cfg.SCAN_PAN_MIN_DEG
            p_max = cfg.SCAN_PAN_MAX_DEG

        step = max(5.0, cfg.SCAN_PAN_STEP_DEG)
        wps: List[float] = []
        v = p_min
        while v < p_max - 1e-3:
            wps.append(round(v, 1))
            v += step
        wps.append(round(p_max, 1))

        if self._scan_dir < 0:
            wps.reverse()

        self._scan_waypoints = wps
        # Pick waypoint closest to current pan angle to avoid unnecessary travel
        self._scan_wp_idx = int(np.argmin([abs(w - current_pan) for w in wps]))
        self._scan_moving = False
        self._scan_cmd_sent = False
        self._scan_dwell_start_t = time.perf_counter()

    def _advance_scan_waypoint(self) -> None:
        self._scan_wp_idx += 1
        if self._scan_wp_idx >= len(self._scan_waypoints):
            # Flip horizontal direction and switch sky elevation layer
            self._scan_dir *= -1
            self._scan_layer = (self._scan_layer + 1) % len(cfg.SCAN_TILT_LAYERS_DEG)
            self._scan_waypoints.reverse()
            # Skip duplicate corner point if more than 1 waypoint exists
            self._scan_wp_idx = 1 if len(self._scan_waypoints) > 1 else 0
        self._scan_moving = False
        self._scan_cmd_sent = False

    # ------------------------------------------------------------------
    # YOLO Detection + Dual-Conf + Spatial Gating (Scenario 8)
    # ------------------------------------------------------------------
    def _detect_drone(
        self, frame: np.ndarray, active_track: bool
    ) -> Tuple[Optional[DetectionBox], float, List[DetectionBox]]:
        t0 = time.perf_counter()
        min_conf = cfg.MODE_A_CONF_TRACK if active_track else cfg.MODE_A_CONF_ACQUIRE
        res = self.model(frame, conf=min_conf, verbose=False)[0]
        yolo_ms = (time.perf_counter() - t0) * 1000.0

        h_img, w_img = frame.shape[:2]
        margin = cfg.EDGE_MARGIN_PX
        boxes: List[DetectionBox] = []

        if res.boxes is not None and len(res.boxes) > 0:
            for b in res.boxes:
                conf = float(b.conf[0])
                x1, y1, x2, y2 = [float(v) for v in b.xyxy[0].cpu().numpy()]
                bw = max(1.0, x2 - x1)
                bh = max(1.0, y2 - y1)
                cx = 0.5 * (x1 + x2)
                cy = 0.5 * (y1 + y2)
                edge_x = (x1 <= margin) or (x2 >= (w_img - margin))
                edge_y = (y1 <= margin) or (y2 >= (h_img - margin))
                boxes.append(
                    DetectionBox(
                        x1=x1, y1=y1, x2=x2, y2=y2,
                        cx=cx, cy=cy, w=bw, h=bh, area=bw * bh,
                        conf=conf, edge_x=edge_x, edge_y=edge_y,
                    )
                )

        if not boxes:
            return None, yolo_ms, boxes

        if active_track and self.tracker.active:
            # Spatial Gating around Kalman prediction (prevents jumping to other objects)
            pred_cx, pred_cy = self.tracker.get_predicted_pixel()
            gate_r = max(cfg.MODE_A_GATE_MIN_PX, cfg.MODE_A_GATE_DIAG_MULT * self._last_box_diag)
            if self.state == "COASTING":
                gate_r *= 1.35

            in_gate = [
                d for d in boxes
                if math.hypot(d.cx - pred_cx, d.cy - pred_cy) <= gate_r
            ]
            if in_gate:
                best = min(in_gate, key=lambda d: math.hypot(d.cx - pred_cx, d.cy - pred_cy))
                self._last_box_diag = math.hypot(best.w, best.h)
                return best, yolo_ms, boxes

            # Outside gate: only accept if above strict acquire threshold
            strict = [d for d in boxes if d.conf >= cfg.MODE_A_CONF_ACQUIRE]
            if strict:
                best = max(strict, key=lambda d: d.area)
                self._last_box_diag = math.hypot(best.w, best.h)
                return best, yolo_ms, boxes
            return None, yolo_ms, boxes

        # Acquisition / Scan: pick largest area box (closest & highest threat)
        strict = [d for d in boxes if d.conf >= cfg.MODE_A_CONF_ACQUIRE]
        if not strict:
            return None, yolo_ms, boxes
        best = max(strict, key=lambda d: d.area)
        self._last_box_diag = math.hypot(best.w, best.h)
        return best, yolo_ms, boxes

    # ------------------------------------------------------------------
    # Alert Decision Helper (Anti-Spam + Accurate Clock Direction)
    # ------------------------------------------------------------------
    def _compute_drone_angles(
        self, tel: TelemetryState, det: Optional[DetectionBox], track_res: Optional[DualTrackResult]
    ) -> Tuple[float, float, int]:
        if track_res is not None:
            ex_px = track_res.pan.e_filt_px
            ey_px = track_res.tilt.e_filt_px
        elif det is not None:
            ex_px = det.cx - (cfg.IMG_W / 2.0)
            ey_px = det.cy - (cfg.IMG_H / 2.0)
        else:
            ex_px = 0.0
            ey_px = 0.0

        drone_pan = tel.pan_deg + (ex_px / cfg.K_X)
        drone_tilt = tel.tilt_deg + (ey_px / cfg.K_Y)
        clock_hr = angle_to_clock_hour(drone_pan)
        return drone_pan, drone_tilt, clock_hr

    def _maybe_build_alert(
        self,
        now: float,
        drone_pan: float,
        drone_tilt: float,
        clock_hr: int,
        conf: float,
        frame: np.ndarray,
        force: bool = False,
        custom_msg: str = "",
    ) -> Optional[AlertEvent]:
        clock_changed = False
        if self._last_alert_clock is not None:
            diff = abs(clock_hr - self._last_alert_clock)
            diff = min(diff, 12 - diff)
            clock_changed = diff >= cfg.ALERT_CLOCK_CHANGE_MIN

        cooldown_done = (now - self._last_alert_t) >= cfg.ALERT_COOLDOWN_S
        if not (force or cooldown_done or clock_changed):
            return None

        self._last_alert_t = now
        self._last_alert_clock = clock_hr
        msg = custom_msg or f"DRONE AT {clock_hr} O'CLOCK"
        return AlertEvent(
            kind="DRONE",
            clock_hour=clock_hr,
            pan_deg=drone_pan,
            tilt_deg=drone_tilt,
            confidence=conf,
            message=msg,
            snapshot_frame=frame.copy(),
        )

    # ------------------------------------------------------------------
    # Main Step Loop (Called every frame by main.py or test_mode_a.py)
    # ------------------------------------------------------------------
    def step(self, ctx: ModeContext) -> ModeOutput:
        tel = ctx.telemetry
        now = ctx.timestamp
        dt = max(1e-4, min(ctx.dt, 0.25))

        if ctx.frame is None:
            return ModeOutput(
                motion=MotionCommand(kind="NONE"),
                camera_active=True,
                lock_exposure=False,
                status_text="MODE A: NO FRAME",
            )

        frame = ctx.frame
        joy = ctx.joystick

        # Scenario 13: Re-zero 12 o'clock reference on demand
        if joy.zero_request:
            self.sector_center_pan = 0.0
            self._rebuild_scan_waypoints(current_pan=0.0)
            return ModeOutput(
                motion=MotionCommand(kind="ZERO"),
                display_frame=frame.copy(),
                camera_active=True,
                lock_exposure=False,
                status_text="MODE A: ZEROED (12 O'CLOCK SET)",
            )

        # Scenario 13: Toggle Sector Scan around current angle
        if joy.lock_toggle:
            self.toggle_sector_scan(tel.pan_deg)

        # 1) Run YOLO detection (dual-conf + spatial gate)
        active_track = self.state in ("TRACKING", "LOCKED", "COASTING")
        det, yolo_ms, all_boxes = self._detect_drone(frame, active_track=active_track)

        motion = MotionCommand(kind="NONE")
        alert: Optional[AlertEvent] = None
        track_res: Optional[DualTrackResult] = None
        lock_exp = False

        # One-shot STOP immediately after disarming
        if self._need_disarm_stop:
            self._need_disarm_stop = False
            motion = MotionCommand(kind="STOP")

        # Scenario 13: Manual Joystick override when not actively tracking
        joy_driving = (
            joy.active
            and (abs(joy.pan_norm) > 0.05 or abs(joy.tilt_norm) > 0.05)
            and self.state not in ("TRACKING", "LOCKED")
        )
        if joy_driving:
            if not self._was_joy_active:
                self._manual_tilt_deg = tel.tilt_deg
                self._was_joy_active = True
            pan_spd = float(joy.pan_norm) * cfg.JOY_MAX_PAN_DEG_S
            self._manual_tilt_deg = float(
                np.clip(
                    self._manual_tilt_deg + float(joy.tilt_norm) * cfg.JOY_TILT_STEP_DEG_S * dt,
                    cfg.TILT_MIN_DEG,
                    cfg.TILT_MAX_DEG,
                )
            )
            if self.armed:
                motion = MotionCommand(kind="VEL", pan=pan_spd, tilt=self._manual_tilt_deg)
            if self.sector_enabled:
                self.sector_center_pan = tel.pan_deg
            self._scan_cmd_sent = False
            vis = self._draw_hud(frame, det, all_boxes, None, tel, yolo_ms, "MANUAL AIM")
            return ModeOutput(
                motion=motion,
                alert=None,
                display_frame=vis,
                camera_active=True,
                lock_exposure=False,
                status_text="MODE A: MANUAL AIM",
            )
        elif self._was_joy_active:
            self._was_joy_active = False
            self._rebuild_scan_waypoints(current_pan=tel.pan_deg)
            if self.armed:
                motion = MotionCommand(kind="STOP")

        # 2) Finite State Machine
        if self.state == "SCANNING":
            if det is not None:
                self.state = "CONFIRMING"
                self._confirm_buf.clear()
                self._confirm_buf.append(True)
                self._confirm_start_t = now
                self._last_det = det
                if self.armed:
                    motion = MotionCommand(kind="STOP")
            elif self.armed and self.scan_enabled:
                motion = self._step_scanning(now, tel)

        elif self.state == "CUED":
            if det is not None:
                self.state = "CONFIRMING"
                self._confirm_buf.clear()
                self._confirm_buf.append(True)
                self._confirm_start_t = now
                self._last_det = det
                if self.armed:
                    motion = MotionCommand(kind="STOP")
            else:
                motion = self._step_cued(now, tel)

        elif self.state == "CONFIRMING":
            self._confirm_buf.append(det is not None)
            if det is not None:
                self._last_det = det

            hits = sum(1 for h in self._confirm_buf if h)
            window_full = len(self._confirm_buf) >= cfg.CONFIRM_WINDOW_FRAMES
            timed_out = (now - self._confirm_start_t) >= cfg.CONFIRM_TIMEOUT_S

            if hits >= cfg.CONFIRM_MIN_HITS and self._last_det is not None:
                # Confirmed real drone -> initialize Kalman & fire first alert
                self.tracker.reset(self._last_det.cx, self._last_det.cy, tel.tilt_deg)
                self.state = "TRACKING"
                lock_exp = True
                drone_pan, drone_tilt, clock_hr = self._compute_drone_angles(tel, self._last_det, None)
                alert = self._maybe_build_alert(
                    now, drone_pan, drone_tilt, clock_hr, self._last_det.conf, frame, force=True
                )
                # Run immediate first tracking step so there is zero frame lag
                track_res = self.tracker.step(
                    dt=dt,
                    now=now,
                    cx_meas=self._last_det.cx,
                    cy_meas=self._last_det.cy,
                    edge_x=self._last_det.edge_x,
                    edge_y=self._last_det.edge_y,
                    armed=self.armed,
                    ff_enabled=self.ff_enabled,
                    dz_enabled=self.dz_enabled,
                    pan_limit_flag=tel.limit_flag,
                )
                if self.armed:
                    motion = MotionCommand(
                        kind="VEL", pan=track_res.pan_speed_cmd, tilt=track_res.tilt_angle_cmd
                    )
            elif window_full or timed_out:
                # False positive rejected cleanly
                self._confirm_buf.clear()
                self.state = "SCANNING"
                self._scan_cmd_sent = False

        elif self.state in ("TRACKING", "LOCKED"):
            lock_exp = True
            if det is not None:
                self._last_det = det
                track_res = self.tracker.step(
                    dt=dt,
                    now=now,
                    cx_meas=det.cx,
                    cy_meas=det.cy,
                    edge_x=det.edge_x,
                    edge_y=det.edge_y,
                    armed=self.armed,
                    ff_enabled=self.ff_enabled,
                    dz_enabled=self.dz_enabled,
                    pan_limit_flag=tel.limit_flag,
                )
                self.state = "LOCKED" if track_res.both_locked else "TRACKING"
                if self.armed:
                    motion = MotionCommand(
                        kind="VEL", pan=track_res.pan_speed_cmd, tilt=track_res.tilt_angle_cmd
                    )

                drone_pan, drone_tilt, clock_hr = self._compute_drone_angles(tel, det, track_res)

                # Wire-limit warning if drone crosses behind soldier (+/-170 deg)
                hitting_limit = (
                    (tel.limit_flag > 0 and track_res.pan.e_filt_px > 20.0)
                    or (tel.limit_flag < 0 and track_res.pan.e_filt_px < -20.0)
                )
                if hitting_limit and (now - self._last_limit_alert_t) >= 3.0:
                    self._last_limit_alert_t = now
                    alert = self._maybe_build_alert(
                        now,
                        drone_pan,
                        drone_tilt,
                        6,
                        det.conf,
                        frame,
                        force=True,
                        custom_msg="DRONE BEHIND AT 6 O'CLOCK (WIRE LIMIT)",
                    )
                else:
                    alert = self._maybe_build_alert(
                        now, drone_pan, drone_tilt, clock_hr, det.conf, frame, force=False
                    )
            else:
                # Stage 1 Recovery: Enter COASTING
                self.state = "COASTING"
                self._coast_start_t = now
                track_res = self.tracker.step(
                    dt=dt,
                    now=now,
                    cx_meas=None,
                    cy_meas=None,
                    armed=self.armed,
                    ff_enabled=self.ff_enabled,
                    dz_enabled=self.dz_enabled,
                    pan_limit_flag=tel.limit_flag,
                )
                if self.armed:
                    motion = MotionCommand(
                        kind="VEL", pan=track_res.pan_speed_cmd, tilt=track_res.tilt_angle_cmd
                    )

        elif self.state == "COASTING":
            lock_exp = True
            if det is not None:
                self._last_det = det
                self.state = "TRACKING"
                track_res = self.tracker.step(
                    dt=dt,
                    now=now,
                    cx_meas=det.cx,
                    cy_meas=det.cy,
                    edge_x=det.edge_x,
                    edge_y=det.edge_y,
                    armed=self.armed,
                    ff_enabled=self.ff_enabled,
                    dz_enabled=self.dz_enabled,
                    pan_limit_flag=tel.limit_flag,
                )
                if self.armed:
                    motion = MotionCommand(
                        kind="VEL", pan=track_res.pan_speed_cmd, tilt=track_res.tilt_angle_cmd
                    )
            elif (now - self._coast_start_t) < cfg.COAST_MAX_TIME_S:
                track_res = self.tracker.step(
                    dt=dt,
                    now=now,
                    cx_meas=None,
                    cy_meas=None,
                    armed=self.armed,
                    ff_enabled=self.ff_enabled,
                    dz_enabled=self.dz_enabled,
                    pan_limit_flag=tel.limit_flag,
                )
                if self.armed:
                    motion = MotionCommand(
                        kind="VEL", pan=track_res.pan_speed_cmd, tilt=track_res.tilt_angle_cmd
                    )
            else:
                # Stage 2 Recovery: Enter LOCAL_SEARCH (+/-15 deg around last known angle)
                self._start_local_search(now, tel)
                if self.armed and not self.scan_enabled:
                    motion = MotionCommand(kind="STOP")

        elif self.state == "LOCAL_SEARCH":
            if det is not None:
                # Re-acquired drone immediately during narrow search!
                self._last_det = det
                self.tracker.reset(det.cx, det.cy, tel.tilt_deg)
                self.state = "TRACKING"
                lock_exp = True
                track_res = self.tracker.step(
                    dt=dt,
                    now=now,
                    cx_meas=det.cx,
                    cy_meas=det.cy,
                    edge_x=det.edge_x,
                    edge_y=det.edge_y,
                    armed=self.armed,
                    ff_enabled=self.ff_enabled,
                    dz_enabled=self.dz_enabled,
                    pan_limit_flag=tel.limit_flag,
                )
                if self.armed:
                    motion = MotionCommand(
                        kind="VEL", pan=track_res.pan_speed_cmd, tilt=track_res.tilt_angle_cmd
                    )
            else:
                motion = self._step_local_search(now, tel)

        # 3) Optional CSV telemetry logging (Scenario 15)
        drone_pan, _, clock_hr = self._compute_drone_angles(tel, det, track_res)
        if self.csv_logger.active:
            self._log_csv_row(ctx, yolo_ms, det, track_res, drone_pan, clock_hr)

        # 4) Render HUD overlay
        vis = self._draw_hud(frame, det, all_boxes, track_res, tel, yolo_ms, self.state)

        return ModeOutput(
            motion=motion,
            alert=alert,
            display_frame=vis,
            stream_live=False,
            camera_active=True,
            lock_exposure=lock_exp,
            status_text=f"MODE A: {self.state} | {clock_hr} o'clock",
        )

    # ------------------------------------------------------------------
    # State Helpers (Scanning, Local Search, Radar Cue)
    # ------------------------------------------------------------------
    def _step_scanning(self, now: float, tel: TelemetryState) -> MotionCommand:
        if not self._scan_waypoints:
            self._rebuild_scan_waypoints(tel.pan_deg)

        wp_pan = self._scan_waypoints[self._scan_wp_idx]
        wp_tilt = cfg.SCAN_TILT_LAYERS_DEG[self._scan_layer]

        if not self._scan_cmd_sent:
            self._scan_cmd_sent = True
            self._scan_moving = True
            self._scan_dwell_start_t = now
            return MotionCommand(
                kind="POS", pan=wp_pan, tilt=wp_tilt, speed=cfg.SCAN_PAN_SPEED_DEG_S
            )

        arrived = (not tel.busy) and (abs(tel.pan_deg - wp_pan) <= 2.5)
        if self._scan_moving:
            if arrived or (now - self._scan_dwell_start_t) > 6.0:
                self._scan_moving = False
                self._scan_dwell_start_t = now
            return MotionCommand(kind="NONE")

        # Dwelling statically at waypoint for crisp YOLO frames
        if (now - self._scan_dwell_start_t) >= cfg.SCAN_DWELL_S:
            self._advance_scan_waypoint()
        return MotionCommand(kind="NONE")

    def _start_local_search(self, now: float, tel: TelemetryState) -> None:
        self.tracker.clear()
        self.state = "LOCAL_SEARCH"
        self._local_start_t = now
        self._local_idx = 0
        self._local_cmd_sent = False

        span = cfg.LOCAL_SEARCH_SPAN_DEG
        p0 = tel.pan_deg
        t0 = tel.tilt_deg
        # Bias first swing in the last estimated motion direction
        sign = 1.0 if self.tracker.pan.prev_w_cmd >= 0.0 else -1.0
        p1 = float(np.clip(p0 + sign * span, cfg.SCAN_PAN_MIN_DEG, cfg.SCAN_PAN_MAX_DEG))
        p2 = float(np.clip(p0 - sign * span, cfg.SCAN_PAN_MIN_DEG, cfg.SCAN_PAN_MAX_DEG))
        self._local_targets = [(p1, t0), (p2, t0), (p0, t0)]

    def _step_local_search(self, now: float, tel: TelemetryState) -> MotionCommand:
        # If auto-scan is OFF (pure tracking lab test), return quickly to idle scanning
        if not self.scan_enabled:
            self.state = "SCANNING"
            self._last_alert_clock = None
            return MotionCommand(kind="STOP") if self.armed else MotionCommand(kind="NONE")

        if (now - self._local_start_t) >= cfg.LOCAL_SEARCH_TIME_S or self._local_idx >= len(
            self._local_targets
        ):
            # Target truly gone -> resume wide 2-layer scan
            self.state = "SCANNING"
            self._last_alert_clock = None
            self._rebuild_scan_waypoints(tel.pan_deg)
            return MotionCommand(kind="NONE")

        tgt_pan, tgt_tilt = self._local_targets[self._local_idx]
        if not self._local_cmd_sent:
            self._local_cmd_sent = True
            if self.armed:
                return MotionCommand(
                    kind="POS", pan=tgt_pan, tilt=tgt_tilt, speed=cfg.LOCAL_SEARCH_SPEED_DEG_S
                )
            return MotionCommand(kind="NONE")

        if (not tel.busy) and abs(tel.pan_deg - tgt_pan) <= 2.5:
            self._local_idx += 1
            self._local_cmd_sent = False
        return MotionCommand(kind="NONE")

    def _step_cued(self, now: float, tel: TelemetryState) -> MotionCommand:
        if self._cue_target is None or (now - self._cue_start_t) > 4.0:
            self._cue_target = None
            self.state = "SCANNING"
            self._rebuild_scan_waypoints(tel.pan_deg)
            return MotionCommand(kind="NONE")

        tgt_pan, tgt_tilt = self._cue_target
        if not self._cue_cmd_sent:
            self._cue_cmd_sent = True
            if self.armed:
                return MotionCommand(
                    kind="POS", pan=tgt_pan, tilt=tgt_tilt, speed=cfg.PAN_MAX_SPEED_DEG_S
                )
        return MotionCommand(kind="NONE")

    # ------------------------------------------------------------------
    # CSV & HUD Helpers
    # ------------------------------------------------------------------
    def _log_csv_row(
        self,
        ctx: ModeContext,
        yolo_ms: float,
        det: Optional[DetectionBox],
        tr: Optional[DualTrackResult],
        drone_pan: float,
        clock_hr: int,
    ) -> None:
        tel = ctx.telemetry
        ex_raw = (det.cx - cfg.IMG_W / 2.0) if det else ""
        ey_raw = (det.cy - cfg.IMG_H / 2.0) if det else ""
        row = [
            f"{self.csv_logger.elapsed_s():.4f}",
            f"{ctx.dt * 1000.0:.2f}",
            f"{ctx.cap_ms:.2f}",
            f"{yolo_ms:.2f}",
            self.state,
            1 if det else 0,
            f"{det.conf:.3f}" if det else "",
            f"{det.cx:.2f}" if det else "",
            f"{det.cy:.2f}" if det else "",
            f"{det.w:.1f}" if det else "",
            f"{det.h:.1f}" if det else "",
            int(det.edge_x) if det else 0,
            int(det.edge_y) if det else 0,
            f"{ex_raw:.2f}" if det else "",
            f"{ey_raw:.2f}" if det else "",
            f"{tr.pan.e_filt_px:.2f}" if tr else "",
            f"{tr.tilt.e_filt_px:.2f}" if tr else "",
            f"{tr.pan.v_px_s:.2f}" if tr else "",
            f"{tr.tilt.v_px_s:.2f}" if tr else "",
            f"{tr.pan.w_p:.2f}" if tr else "",
            f"{tr.pan.w_d:.2f}" if tr else "",
            f"{tr.pan.w_ff:.2f}" if tr else "",
            f"{tr.pan_speed_cmd:.2f}" if tr else "0.00",
            f"{tr.tilt.w_p:.2f}" if tr else "",
            f"{tr.tilt.w_d:.2f}" if tr else "",
            f"{tr.tilt.w_ff:.2f}" if tr else "",
            f"{tr.tilt_angle_cmd:.2f}" if tr else f"{tel.tilt_deg:.2f}",
            f"{tel.pan_deg:.2f}",
            f"{tel.tilt_deg:.2f}",
            f"{drone_pan:.2f}",
            clock_hr,
            int(tr.pan.in_deadzone) if tr else 0,
            int(tr.tilt.in_deadzone) if tr else 0,
            int(tr.pan.ff_cut) if tr else 0,
            int(tr.tilt.ff_cut) if tr else 0,
            int(self.armed),
            int(self.scan_enabled),
            int(self.ff_enabled),
            int(self.dz_enabled),
        ]
        self.csv_logger.log(row)

    def _draw_hud(
        self,
        frame: np.ndarray,
        det: Optional[DetectionBox],
        all_boxes: List[DetectionBox],
        tr: Optional[DualTrackResult],
        tel: TelemetryState,
        yolo_ms: float,
        label_state: str,
    ) -> np.ndarray:
        vis = frame.copy()
        h, w = vis.shape[:2]
        cx0, cy0 = w // 2, h // 2

        # Center crosshair + 3 deg target circle
        cv2.drawMarker(vis, (cx0, cy0), (0, 255, 0), cv2.MARKER_CROSS, 22, 1)
        r_3deg = int(3.0 * cfg.K_X)
        cv2.circle(vis, (cx0, cy0), r_3deg, (80, 140, 80), 1)

        # Secondary detections (gray)
        for b in all_boxes:
            if det is not None and b is det:
                continue
            cv2.rectangle(vis, (int(b.x1), int(b.y1)), (int(b.x2), int(b.y2)), (140, 140, 140), 1)

        # Selected target detection (orange)
        if det is not None:
            color_box = (0, 165, 255) if not (det.edge_x or det.edge_y) else (0, 0, 255)
            cv2.rectangle(vis, (int(det.x1), int(det.y1)), (int(det.x2), int(det.y2)), color_box, 2)
            cv2.circle(vis, (int(det.cx), int(det.cy)), 4, color_box, -1)
            cv2.putText(
                vis,
                f"DRONE {det.conf:.2f} ({int(det.w)}x{int(det.h)})",
                (int(det.x1), max(18, int(det.y1) - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                color_box,
                2,
            )

        # Kalman filtered center (red circle)
        if tr is not None:
            cv2.circle(vis, (int(tr.pred_cx), int(tr.pred_cy)), 9, (0, 0, 255), 2)

        # State colors
        state_colors = {
            "SCANNING": (255, 220, 0),
            "CONFIRMING": (0, 200, 255),
            "TRACKING": (0, 140, 255),
            "LOCKED": (0, 255, 0),
            "COASTING": (0, 80, 255),
            "LOCAL_SEARCH": (255, 100, 255),
            "CUED": (255, 255, 0),
            "MANUAL AIM": (0, 255, 255),
        }
        st_col = state_colors.get(label_state, (255, 255, 255))

        drone_pan, _, clock_hr = self._compute_drone_angles(tel, det, tr)
        scan_tag = "SECTOR" if self.sector_enabled else ("SCAN" if self.scan_enabled else "HOLD")

        cv2.putText(
            vis,
            f"MODE A [{label_state}] | {scan_tag} L{self._scan_layer} | ARM:{int(self.armed)} | FF:{int(self.ff_enabled)} DZ:{int(self.dz_enabled)}",
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            st_col,
            2,
        )
        cv2.putText(
            vis,
            f"ESP pan:{tel.pan_deg:+.1f} tilt:{tel.tilt_deg:+.1f} | DRONE:{drone_pan:+.1f} ({clock_hr} o'clock) | YOLO:{yolo_ms:.1f}ms",
            (10, 48),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (220, 255, 220),
            1,
        )

        if tr is not None:
            cv2.putText(
                vis,
                f"eX:{tr.pan.e_filt_px:+.1f}px ({tr.pan.e_filt_px/cfg.K_X:+.2f}d) wP:{tr.pan_speed_cmd:+.1f} ff:{tr.pan.w_ff:+.1f}{'!' if tr.pan.ff_cut else ''}",
                (10, 72),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (0, 255, 255),
                1,
            )
            cv2.putText(
                vis,
                f"eY:{tr.tilt.e_filt_px:+.1f}px ({tr.tilt.e_filt_px/cfg.K_Y:+.2f}d) tCmd:{tr.tilt_angle_cmd:+.1f} ff:{tr.tilt.w_ff:+.1f}{'!' if tr.tilt.ff_cut else ''}",
                (10, 94),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (0, 255, 255),
                1,
            )

        if tel.limit_flag != 0:
            cv2.putText(
                vis,
                "WIRE LIMIT (+/-170 DEG)",
                (w - 235, 26),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 0, 255),
                2,
            )

        if self.csv_logger.active:
            cv2.circle(vis, (w - 95, h - 22), 7, (0, 0, 255), -1)
            cv2.putText(
                vis,
                f"CSV {self.csv_logger.elapsed_s():.1f}s",
                (w - 82, h - 16),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 0, 255),
                2,
            )

        return vis