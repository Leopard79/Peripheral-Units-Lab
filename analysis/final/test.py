import csv
import os
import time
from collections import deque
from datetime import datetime

import cv2
import numpy as np
import serial
from filterpy.kalman import KalmanFilter
from ultralytics import YOLO


# ==============================================================================
# 1. Configuration & Calibrated Parameters (Falcon Eye - COM10)
# ==============================================================================
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUTPUT_DIR = os.path.join(SCRIPT_DIR, "test_logs")
os.makedirs(OUTPUT_DIR, exist_ok=True)

MODEL_PATH = r"C:\Users\Rami\Desktop\YOLO\runs\detect\FalconEye_Models\drone_v7\weights\best.pt"
CAMERA_INDEX = 1
IMG_W, IMG_H = 640, 480
AIM_X, AIM_Y = IMG_W / 2.0, IMG_H / 2.0
RECORD_FPS = 30.0

# Camera Exposure & Night Gamma (Self-contained)
START_EXPOSURE = -6
MIN_EXPOSURE, MAX_EXPOSURE = -12, -2
GAMMA_NIGHT = 0.60
DUP_FRAME_DIFF_THRESH = 0.25  # Mean abs diff threshold on downsampled frame

# Serial (ESP32)
ENABLE_SERIAL = True
SERIAL_PORT = "COM10"
BAUD_RATE = 115200
PAN_DIR = 1                   # Flip to -1 if Pan moves away from drone
TILT_DIR = 1                  # Flip to -1 if Tilt moves away from drone

# Dual-Confidence & Spatial Gating (Adapted from tracking_v3)
CONF_ACQUIRE = 0.50           # High confidence for initial acquisition
CONF_TRACK = 0.30             # Lower confidence allowed inside Kalman gate
GATE_RADIUS_PX = 140.0        # Spatial gate radius around predicted center
EDGE_MARGIN_PX = 6            # Edge clipping detection margin
EDGE_R_MULT = 5.0             # Inflate measurement noise R when box hits edge

# Pan Axis (28BYJ-48 Stepper — Simulink PDF + FF)
K_X = 18.73                   # px/deg
PAN_DELAY = 0.145             # s (start conservative after removing duplicates; tune 0.125-0.180)
R_PAN = 2.5                   # px^2 (raised slightly from 0.68 to calm bbox jitter)
Q_POS_PAN = 0.5
Q_VEL_PAN = 5.0
PAN_KP = 0.22064
PAN_KD = 0.013795
PAN_N = 6.8303
PAN_K_FF = 0.80
PAN_MAX_SPEED = 80.0          # deg/s
PAN_MAX_ACCEL = 120.0         # deg/s^2
PAN_MAX_VEL_EST = 40.0        # deg/s clamp for Kalman velocity (prevents runaway)
PAN_DZ_ENTER_DEG = 0.30       # ~5.6 px
PAN_DZ_EXIT_DEG = 0.65        # ~12.2 px

# Tilt Axis (MG90S Servo — Simulink PDF + FF + 1/s)
K_Y = 16.65                   # px/deg
TILT_DELAY = 0.111            # s
R_TILT = 1.5                  # px^2
Q_POS_TILT = 0.5
Q_VEL_TILT = 5.0
TILT_KP = 0.2054
TILT_KD = 0.0076601
TILT_N = 4.2084
TILT_K_FF = 0.80
TILT_MAX_SPEED = 80.0         # deg/s
TILT_MIN_ANGLE = -80.0        # deg offset around center (must match ESP32)
TILT_MAX_ANGLE = 80.0         # deg offset around center (must match ESP32)
TILT_MAX_VEL_EST = 35.0       # deg/s clamp for Kalman velocity
TILT_DZ_ENTER_DEG = 0.45      # ~7.5 px (stops MG90S micro-hunting)
TILT_DZ_EXIT_DEG = 0.95       # ~15.8 px (above MG90S deadband/stiction)

# Velocity Filtering, Wake-up & Coasting (Adapted from tracking_v3)
V_LPF_ALPHA = 0.45            # Low-pass filter on Kalman velocity
V_DEADZONE_DEG_S = 2.0        # Soft velocity deadzone before feedforward
WAKE_VEL_DEG_S = 2.0          # Effective velocity to wake axis from HOLD
MAX_COAST_SEC = 0.80          # Time-based coasting limit (FPS-independent)
COAST_VEL_DECAY = 0.82        # Per-frame velocity damping during coasting
LOCK_RADIUS_PX = 28.0         # Visual lock circle radius (~1.5 deg)


# ==============================================================================
# 2. Helpers: Gamma LUT, Video Recorder & Detailed CSV Logger
# ==============================================================================
def make_timestamp():
    return datetime.now().strftime("%Y%m%d_%H%M%S")


def fmt(val, digits=3):
    return "" if val is None else f"{val:.{digits}f}"


def build_gamma_lut(gamma):
    inv_g = 1.0 / max(gamma, 1e-3)
    table = np.array([((i / 255.0) ** inv_g) * 255.0 for i in range(256)], dtype=np.uint8)
    return table


def soft_deadzone(val, thresh):
    if abs(val) < thresh:
        return 0.0
    return float(np.sign(val) * (abs(val) - thresh))


class VideoRecorder:
    def __init__(self, fps=RECORD_FPS, prefix="dual_track"):
        self.fps = fps
        self.prefix = prefix
        self.writer = None
        self.is_recording = False
        self.filename = ""

    def start(self, tag=None):
        if self.is_recording:
            return
        tag = tag or make_timestamp()
        self.filename = os.path.join(OUTPUT_DIR, f"{self.prefix}_{tag}.mp4")
        self.is_recording = True
        print(f"[VIDEO] Recording started -> {self.filename}")

    def toggle(self, tag=None):
        if not self.is_recording:
            self.start(tag)
        else:
            self.stop()

    def write(self, frame):
        if not self.is_recording:
            return
        if self.writer is None:
            h, w = frame.shape[:2]
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            self.writer = cv2.VideoWriter(self.filename, fourcc, self.fps, (w, h))
        self.writer.write(frame)

    def stop(self):
        if self.writer is not None:
            self.writer.release()
            self.writer = None
            print(f"[VIDEO] Saved -> {self.filename}")
        self.is_recording = False


class DualCSVLogger:
    HEADERS = [
        "frame_idx", "t_s", "dt_ms", "fps", "cap_ms", "yolo_ms", "yolo_infer_ms",
        "dup_frame", "scenario", "mode", "event",
        "armed", "pan_en", "tilt_en", "ff_en", "dz_en",
        "detected", "conf", "box_w_px", "box_h_px", "cx_px", "cy_px", "edge_x", "edge_y",
        "kf_active", "lost_frames",
        "ex_meas_px", "ex_pred_px", "innov_x_px", "ex_filt_px",
        "vx_raw_deg_s", "vx_eff_deg_s", "w_pan_delayed", "w_pan_p", "w_pan_d",
        "v_ff_pan", "w_pan_raw", "w_pan_cmd", "hold_pan", "hit_pan_sat", "hit_pan_rate",
        "ey_meas_px", "ey_pred_px", "innov_y_px", "ey_filt_px",
        "vy_raw_deg_s", "vy_eff_deg_s", "w_tilt_delayed", "w_tilt_p", "w_tilt_d",
        "v_ff_tilt", "w_tilt_raw", "w_tilt_cmd", "w_tilt_actual", "theta_tilt_deg",
        "hold_tilt", "hit_tilt_spd_sat", "hit_tilt_ang_sat",
        "exposure", "gamma_on", "serial_ok",
    ]

    def __init__(self, prefix="dual_track"):
        self.prefix = prefix
        self.is_logging = False
        self.scenario = ""
        self.file = None
        self.writer = None
        self.filename = ""
        self._reset_stats()

    def _reset_stats(self):
        self.t_start = None
        self.last_t = 0.0
        self.rows = 0
        self.dup_rows = 0
        self.det_rows = 0
        self.lost_resets = 0
        self.pan_sat = 0
        self.pan_rate = 0
        self.pan_hold = 0
        self.tilt_spd_sat = 0
        self.tilt_ang_sat = 0
        self.tilt_hold = 0
        self.fps_vals = []
        self.cap_vals = []
        self.yolo_vals = []
        self.ex_vals = []
        self.ey_vals = []

    def start(self, scenario="manual", tag=None):
        if self.is_logging:
            self.stop()
        tag = tag or make_timestamp()
        self.scenario = scenario
        self.filename = os.path.join(OUTPUT_DIR, f"{self.prefix}_{scenario}_{tag}.csv")
        self.file = open(self.filename, mode="w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.writer.writerow(self.HEADERS)
        self.file.flush()
        self._reset_stats()
        self.is_logging = True
        print(f"[CSV] Recording [{scenario.upper()}] -> {self.filename}")

    def toggle(self, scenario="manual", tag=None):
        if self.is_logging and self.scenario == scenario:
            self.stop()
        else:
            self.start(scenario=scenario, tag=tag)

    def log(self, row_dict):
        if not self.is_logging or self.writer is None:
            return
        now = row_dict["now"]
        if self.t_start is None:
            self.t_start = now
        t_rel = now - self.t_start
        self.last_t = t_rel
        self.rows += 1

        if row_dict["dup_frame"]:
            self.dup_rows += 1
        else:
            self.fps_vals.append(row_dict["fps"])
            self.cap_vals.append(row_dict["cap_ms"])
            self.yolo_vals.append(row_dict["yolo_ms"])
            if row_dict["detected"]:
                self.det_rows += 1
                if row_dict["ex_meas_px"] is not None:
                    self.ex_vals.append(row_dict["ex_meas_px"])
                if row_dict["ey_meas_px"] is not None:
                    self.ey_vals.append(row_dict["ey_meas_px"])
            self.pan_sat += row_dict["hit_pan_sat"]
            self.pan_rate += row_dict["hit_pan_rate"]
            self.pan_hold += row_dict["hold_pan"]
            self.tilt_spd_sat += row_dict["hit_tilt_spd_sat"]
            self.tilt_ang_sat += row_dict["hit_tilt_ang_sat"]
            self.tilt_hold += row_dict["hold_tilt"]
            if row_dict["event"] == "LOST_RESET":
                self.lost_resets += 1

        self.writer.writerow([
            self.rows,
            f"{t_rel:.4f}",
            f"{row_dict['dt_ms']:.2f}",
            f"{row_dict['fps']:.2f}",
            f"{row_dict['cap_ms']:.2f}",
            fmt(row_dict["yolo_ms"], 2),
            fmt(row_dict["yolo_infer_ms"], 2),
            row_dict["dup_frame"],
            self.scenario,
            row_dict["mode"],
            row_dict["event"],
            row_dict["armed"],
            row_dict["pan_en"],
            row_dict["tilt_en"],
            row_dict["ff_en"],
            row_dict["dz_en"],
            row_dict["detected"],
            fmt(row_dict["conf"], 3),
            fmt(row_dict["box_w_px"], 1),
            fmt(row_dict["box_h_px"], 1),
            fmt(row_dict["cx_px"], 2),
            fmt(row_dict["cy_px"], 2),
            row_dict["edge_x"],
            row_dict["edge_y"],
            row_dict["kf_active"],
            row_dict["lost_frames"],
            fmt(row_dict["ex_meas_px"], 2),
            fmt(row_dict["ex_pred_px"], 2),
            fmt(row_dict["innov_x_px"], 2),
            fmt(row_dict["ex_filt_px"], 2),
            fmt(row_dict["vx_raw_deg_s"], 2),
            fmt(row_dict["vx_eff_deg_s"], 2),
            f"{row_dict['w_pan_delayed']:.2f}",
            f"{row_dict['w_pan_p']:.2f}",
            f"{row_dict['w_pan_d']:.2f}",
            f"{row_dict['v_ff_pan']:.2f}",
            f"{row_dict['w_pan_raw']:.2f}",
            f"{row_dict['w_pan_cmd']:.2f}",
            row_dict["hold_pan"],
            row_dict["hit_pan_sat"],
            row_dict["hit_pan_rate"],
            fmt(row_dict["ey_meas_px"], 2),
            fmt(row_dict["ey_pred_px"], 2),
            fmt(row_dict["innov_y_px"], 2),
            fmt(row_dict["ey_filt_px"], 2),
            fmt(row_dict["vy_raw_deg_s"], 2),
            fmt(row_dict["vy_eff_deg_s"], 2),
            f"{row_dict['w_tilt_delayed']:.2f}",
            f"{row_dict['w_tilt_p']:.2f}",
            f"{row_dict['w_tilt_d']:.2f}",
            f"{row_dict['v_ff_tilt']:.2f}",
            f"{row_dict['w_tilt_raw']:.2f}",
            f"{row_dict['w_tilt_cmd']:.2f}",
            f"{row_dict['w_tilt_actual']:.2f}",
            f"{row_dict['theta_tilt_deg']:.2f}",
            row_dict["hold_tilt"],
            row_dict["hit_tilt_spd_sat"],
            row_dict["hit_tilt_ang_sat"],
            row_dict["exposure"],
            row_dict["gamma_on"],
            row_dict["serial_ok"],
        ])

        if self.rows % 15 == 0:
            self.file.flush()

    def stop(self):
        if not self.is_logging:
            return
        if self.file is not None:
            self.file.flush()
            self.file.close()
            self.file = None
        self.writer = None
        self.is_logging = False

        print(f"\n[CSV] Saved [{self.scenario.upper()}] -> {self.filename}")
        fresh = self.rows - self.dup_rows
        if self.rows == 0 or fresh == 0:
            print("[CSV] No valid frames recorded.")
            return

        dup_pct = 100.0 * self.dup_rows / self.rows
        det_pct = 100.0 * self.det_rows / fresh
        avg_fps = sum(self.fps_vals) / len(self.fps_vals)
        min_fps = min(self.fps_vals)
        avg_cap = sum(self.cap_vals) / len(self.cap_vals)
        avg_yolo = sum(self.yolo_vals) / len(self.yolo_vals)

        print(f"  Duration: {self.last_t:.2f}s | Rows: {self.rows} (Dup: {self.dup_rows}, {dup_pct:.1f}%) | Det: {det_pct:.1f}%")
        print(f"  FPS avg/min: {avg_fps:.1f}/{min_fps:.1f} | cap: {avg_cap:.1f}ms | yolo: {avg_yolo:.1f}ms")
        if self.ex_vals:
            rmse_x = (sum(e * e for e in self.ex_vals) / len(self.ex_vals)) ** 0.5
            max_x = max(abs(e) for e in self.ex_vals)
            print(f"  PAN  |eX| RMSE: {rmse_x:.1f}px ({rmse_x/K_X:.2f}deg) | Max: {max_x:.1f}px | Sat: {self.pan_sat} | RateLim: {self.pan_rate} | Hold: {self.pan_hold}")
        if self.ey_vals:
            rmse_y = (sum(e * e for e in self.ey_vals) / len(self.ey_vals)) ** 0.5
            max_y = max(abs(e) for e in self.ey_vals)
            print(f"  TILT |eY| RMSE: {rmse_y:.1f}px ({rmse_y/K_Y:.2f}deg) | Max: {max_y:.1f}px | SpdSat: {self.tilt_spd_sat} | AngSat: {self.tilt_ang_sat} | Hold: {self.tilt_hold}")
        print(f"  LOST_RESET count: {self.lost_resets}\n")


# ==============================================================================
# 3. Core Tracking Modules (1D Kalman + Hysteresis PDF Controller + Gate)
# ==============================================================================
class AxisKalman1D:
    """Eye-in-Hand 1D Kalman Filter [err_px, vel_px_s] with LPF, soft deadzone, clamp, and delay buffer."""

    def __init__(self, gain_px_deg, delay_s, r_var, q_pos, q_vel, max_vel_deg_s):
        self.k_gain = gain_px_deg
        self.delay_s = delay_s
        self.r_base = r_var
        self.q_pos = q_pos
        self.q_vel = q_vel
        self.max_vel_px_s = max_vel_deg_s * gain_px_deg

        self.kf = None
        self.v_deg_lpf = 0.0
        self.cmd_history = deque(maxlen=100)
        self.last_delayed_w = 0.0

    def init_state(self, err_meas_px):
        kf = KalmanFilter(dim_x=2, dim_z=1)
        kf.x = np.array([[float(err_meas_px)], [0.0]], dtype=float)
        kf.H = np.array([[1.0, 0.0]], dtype=float)
        kf.P = np.diag([100.0, 100.0])
        kf.Q = np.diag([self.q_pos, self.q_vel])
        kf.R = np.array([[self.r_base]], dtype=float)
        self.kf = kf
        self.v_deg_lpf = 0.0
        self.cmd_history.clear()
        self.last_delayed_w = 0.0

    def reset(self):
        self.kf = None
        self.v_deg_lpf = 0.0
        self.cmd_history.clear()
        self.last_delayed_w = 0.0

    def push_cmd(self, t_sent, w_actual_deg_s):
        self.cmd_history.append((t_sent, float(w_actual_deg_s)))

    def get_delayed_cmd(self, t_frame):
        while self.cmd_history and (t_frame - self.cmd_history[0][0]) >= self.delay_s:
            _, self.last_delayed_w = self.cmd_history.popleft()
        return self.last_delayed_w

    def predict(self, t_frame, dt):
        w_del = self.get_delayed_cmd(t_frame)
        self.kf.F = np.array([[1.0, dt], [0.0, 1.0]], dtype=float)
        self.kf.B = np.array([[-self.k_gain * dt], [0.0]], dtype=float)
        self.kf.predict(u=np.array([[w_del]], dtype=float))
        return float(self.kf.x[0, 0]), w_del

    def update(self, err_meas_px, edge_clipped=False):
        r_use = self.r_base * (EDGE_R_MULT if edge_clipped else 1.0)
        self.kf.update(np.array([[float(err_meas_px)]], dtype=float),
                       R=np.array([[r_use]], dtype=float))
        # Clamp velocity estimate to physically realistic bounds
        self.kf.x[1, 0] = float(np.clip(self.kf.x[1, 0], -self.max_vel_px_s, self.max_vel_px_s))
        v_raw_deg = float(self.kf.x[1, 0]) / self.k_gain
        self.v_deg_lpf = (1.0 - V_LPF_ALPHA) * self.v_deg_lpf + V_LPF_ALPHA * v_raw_deg

    def decay_velocity(self, factor=COAST_VEL_DECAY):
        if self.kf is not None:
            self.kf.x[1, 0] *= factor
        self.v_deg_lpf *= factor

    def get_state(self):
        err_filt = float(self.kf.x[0, 0])
        v_raw_deg = float(self.kf.x[1, 0]) / self.k_gain
        v_eff_deg = soft_deadzone(self.v_deg_lpf, V_DEADZONE_DEG_S)
        return err_filt, v_raw_deg, v_eff_deg


class AxisPDFController:
    """Simulink Parallel PDF + Feedforward + Hysteresis Deadzone (Smart Hold)."""

    def __init__(self, kp, kd, n_filt, k_ff, k_gain, dz_enter_deg, dz_exit_deg, wake_vel_deg_s):
        self.kp = kp
        self.kd = kd
        self.n_filt = n_filt
        self.k_ff = k_ff
        self.k_gain = k_gain
        self.dz_enter_deg = dz_enter_deg
        self.dz_exit_deg = dz_exit_deg
        self.wake_vel_deg_s = wake_vel_deg_s

        self.err_filt = 0.0
        self.holding = False

    def reset(self, init_err_px=0.0):
        self.err_filt = float(init_err_px)
        self.holding = False

    def compute(self, err_px, v_eff_deg_s, dt, ff_enabled=True, dz_enabled=True):
        err_deg = err_px / self.k_gain
        v_ff_in = v_eff_deg_s if ff_enabled else 0.0

        # Hysteresis Deadzone logic
        if dz_enabled:
            if self.holding:
                if abs(err_deg) > self.dz_exit_deg or abs(v_ff_in) > self.wake_vel_deg_s:
                    self.holding = False
            else:
                if abs(err_deg) < self.dz_enter_deg and abs(v_ff_in) < 1e-3:
                    self.holding = True
        else:
            self.holding = False

        if self.holding:
            # Keep derivative filter synced to avoid D-kick on wake-up
            self.err_filt = err_px
            return 0.0, 0.0, 0.0, 0.0

        denom = 1.0 + self.n_filt * dt
        w_p = self.kp * err_px
        w_d = self.kd * self.n_filt * (err_px - self.err_filt) / denom
        alpha = (self.n_filt * dt) / denom
        self.err_filt = self.err_filt + alpha * (err_px - self.err_filt)

        v_ff = self.k_ff * v_ff_in
        w_raw = w_p + w_d + v_ff
        return w_p, w_d, v_ff, w_raw


def apply_pan_limits(w_raw, w_prev, dt):
    hit_sat = 1 if abs(w_raw) > PAN_MAX_SPEED else 0
    w_sat = max(-PAN_MAX_SPEED, min(PAN_MAX_SPEED, w_raw))
    max_delta = PAN_MAX_ACCEL * dt
    delta_raw = w_sat - w_prev
    hit_rate = 1 if abs(delta_raw) > max_delta + 1e-6 else 0
    delta = max(-max_delta, min(max_delta, delta_raw))
    return w_prev + delta, hit_sat, hit_rate


def apply_tilt_limits(theta_prev, w_raw, dt):
    hit_spd = 1 if abs(w_raw) > TILT_MAX_SPEED else 0
    w_cmd = max(-TILT_MAX_SPEED, min(TILT_MAX_SPEED, w_raw))
    theta_raw = theta_prev + w_cmd * dt
    hit_ang = 1 if (theta_raw < TILT_MIN_ANGLE or theta_raw > TILT_MAX_ANGLE) else 0
    theta_new = max(TILT_MIN_ANGLE, min(TILT_MAX_ANGLE, theta_raw))
    w_actual = (theta_new - theta_prev) / max(dt, 1e-4)
    return w_cmd, theta_new, w_actual, hit_spd, hit_ang


def select_best_detection(results, active, exp_cx, exp_cy):
    boxes = results.boxes
    if boxes is None or len(boxes) == 0:
        return None

    gated = []
    high_conf = []
    for b in boxes:
        conf = float(b.conf[0])
        x1, y1, x2, y2 = b.xyxy[0].tolist()
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        item = (x1, y1, x2, y2, cx, cy, conf)

        if not active:
            if conf >= CONF_ACQUIRE:
                high_conf.append(item)
        else:
            dist = float(np.hypot(cx - exp_cx, cy - exp_cy))
            if dist <= GATE_RADIUS_PX and conf >= CONF_TRACK:
                gated.append(item)
            elif conf >= CONF_ACQUIRE:
                high_conf.append(item)

    if gated:
        return max(gated, key=lambda it: it[6])
    if high_conf:
        return max(high_conf, key=lambda it: it[6])
    return None


# ==============================================================================
# 4. Serial Communication (ESP32)
# ==============================================================================
def open_serial():
    if not ENABLE_SERIAL:
        return None
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.02)
        time.sleep(2.0)
        ser.reset_input_buffer()
        print(f"[SERIAL] Connected to {SERIAL_PORT} at {BAUD_RATE} baud")
        return ser
    except Exception as e:
        print(f"[SERIAL] Failed to open {SERIAL_PORT} (HUD preview only): {e}")
        return None


def send_dual_cmd(ser, w_pan_deg_s, theta_tilt_deg):
    if ser is None:
        return
    try:
        msg = f"{w_pan_deg_s * PAN_DIR:.2f},{theta_tilt_deg * TILT_DIR:.2f}\n"
        ser.write(msg.encode("ascii"))
    except Exception as e:
        print(f"[SERIAL] Write error: {e}")


def send_center_cmd(ser):
    if ser is None:
        return
    try:
        ser.write(b"C\n")
    except Exception as e:
        print(f"[SERIAL] Center command error: {e}")


# ==============================================================================
# 5. Tactical HUD Drawing
# ==============================================================================
def draw_corner_box(img, x1, y1, x2, y2, color, thickness=2, length=14):
    x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)
    cv2.line(img, (x1, y1), (x1 + length, y1), color, thickness)
    cv2.line(img, (x1, y1), (x1, y1 + length), color, thickness)
    cv2.line(img, (x2, y1), (x2 - length, y1), color, thickness)
    cv2.line(img, (x2, y1), (x2, y1 + length), color, thickness)
    cv2.line(img, (x1, y2), (x1 + length, y2), color, thickness)
    cv2.line(img, (x1, y2), (x1, y2 - length), color, thickness)
    cv2.line(img, (x2, y2), (x2 - length, y2), color, thickness)
    cv2.line(img, (x2, y2), (x2, y2 - length), color, thickness)


def draw_hud(frame, hud):
    h, w = frame.shape[:2]
    mode = hud["mode"]
    palette = {
        "STANDBY":   (200, 200, 200),
        "SEARCHING": (0, 200, 255),
        "TRACKING":  (0, 255, 120),
        "LOCKED":    (0, 80, 255),
        "COASTING":  (0, 165, 255),
    }
    accent = palette.get(mode, (0, 255, 120))

    # Top and bottom translucent bars
    overlay = frame.copy()
    cv2.rectangle(overlay, (0, 0), (w, 34), (15, 18, 22), -1)
    cv2.rectangle(overlay, (0, h - 78), (w, h), (15, 18, 22), -1)
    cv2.addWeighted(overlay, 0.62, frame, 0.38, 0, frame)
    cv2.line(frame, (0, 34), (w, 34), accent, 1)

    # Top bar: Title + Mode + Axis Status + FPS
    cv2.putText(frame, "FALCON EYE DUAL-TEST", (10, 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (235, 240, 245), 1, cv2.LINE_AA)
    cv2.rectangle(frame, (195, 6), (295, 27), accent, -1)
    cv2.putText(frame, mode, (203, 21),
                cv2.FONT_HERSHEY_SIMPLEX, 0.44, (10, 10, 10), 2, cv2.LINE_AA)

    pan_col = (0, 255, 120) if hud["pan_en"] else (110, 110, 110)
    tilt_col = (0, 255, 120) if hud["tilt_en"] else (110, 110, 110)
    cv2.putText(frame, f"PAN:{'ON' if hud['pan_en'] else 'OFF'}", (308, 21),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, pan_col, 1, cv2.LINE_AA)
    cv2.putText(frame, f"TLT:{'ON' if hud['tilt_en'] else 'OFF'}", (378, 21),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, tilt_col, 1, cv2.LINE_AA)
    cv2.putText(frame, f"FF:{'1' if hud['ff_en'] else '0'} DZ:{'1' if hud['dz_en'] else '0'}",
                (448, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 230, 255), 1, cv2.LINE_AA)
    cv2.putText(frame, f"{hud['fps']:4.1f}FPS", (555, 21),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 235, 240), 1, cv2.LINE_AA)

    # Center crosshair & lock reticle
    cx0, cy0 = int(AIM_X), int(AIM_Y)
    cv2.line(frame, (cx0, 35), (cx0, h - 79), (45, 95, 45), 1)
    cv2.line(frame, (0, cy0), (w, cy0), (45, 95, 45), 1)
    ret_col = (0, 80, 255) if hud["locked"] else (0, 255, 140)
    cv2.circle(frame, (cx0, cy0), int(LOCK_RADIUS_PX), ret_col, 1, cv2.LINE_AA)

    # Detection box & Kalman point
    if hud["box"] is not None:
        x1, y1, x2, y2, conf = hud["box"]
        draw_corner_box(frame, x1, y1, x2, y2, accent)
        cv2.putText(frame, f"UAV {conf*100:.0f}%", (int(x1), max(48, int(y1) - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, accent, 1, cv2.LINE_AA)

    if hud["kf_pt"] is not None:
        kx, ky = hud["kf_pt"]
        cv2.circle(frame, (kx, ky), 8, (0, 255, 255), 2, cv2.LINE_AA)
        # Draw Kalman spatial gate circle faintly
        cv2.circle(frame, (kx, ky), int(GATE_RADIUS_PX), (60, 60, 90), 1)

    # Recording badges
    y_badge = 52
    if hud["csv_on"]:
        cv2.circle(frame, (w - 135, y_badge - 4), 5, (0, 220, 0), -1)
        cv2.putText(frame, f"CSV:{hud['csv_scen']} ({hud['csv_rows']})", (w - 125, y_badge),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 220, 0), 1, cv2.LINE_AA)
        y_badge += 18
    if hud["vid_on"]:
        cv2.circle(frame, (w - 135, y_badge - 4), 5, (0, 0, 255), -1)
        cv2.putText(frame, "REC MP4", (w - 125, y_badge),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 255), 2, cv2.LINE_AA)

    # Bottom telemetry
    hold_str = f"H:[{'P' if hud['hold_pan'] else '-'}{'T' if hud['hold_tilt'] else '-'}]"
    line1 = (f"PAN w:{hud['w_pan']:+5.1f}deg/s eX:{hud['ex']:+5.1f}px vX:{hud['vx']:+5.1f} | "
             f"TILT th:{hud['th_tilt']:+5.1f}deg eY:{hud['ey']:+5.1f}px vY:{hud['vy']:+5.1f}")
    line2 = (f"{hold_str} | EXP:{hud['exp']} GAMMA:{'ON' if hud['gamma_on'] else 'OFF'} | "
             f"cap:{hud['cap_ms']:.0f}ms yolo:{hud['yolo_ms']:.0f}ms dup:{hud['dup_cnt']}")
    line3 = "[SPC]Arm [X]Pan [Y]Tilt [0]Ctr [D]DZ [F]FF [E]Gam [[/]]Exp [C/1-4]CSV [R]Vid [B]Both [Q]Quit"

    cv2.putText(frame, line1, (8, h - 56), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(frame, line2, (8, h - 34), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (220, 225, 230), 1, cv2.LINE_AA)
    cv2.putText(frame, line3, (8, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (165, 175, 185), 1, cv2.LINE_AA)

    if mode == "STANDBY":
        cv2.putText(frame, "STANDBY - PRESS [SPACE] TO ARM", (165, h - 92),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 220, 255), 2, cv2.LINE_AA)


# ==============================================================================
# 6. Main Loop
# ==============================================================================
def main():
    print("[INIT] Loading YOLO model...")
    model = YOLO(MODEL_PATH)

    cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, IMG_W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, IMG_H)
    cap.set(cv2.CAP_PROP_FPS, 30)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
    exposure = START_EXPOSURE
    cap.set(cv2.CAP_PROP_EXPOSURE, exposure)

    ser = open_serial()
    recorder = VideoRecorder()
    csv_logger = DualCSVLogger()
    gamma_lut = build_gamma_lut(GAMMA_NIGHT)

    kf_pan = AxisKalman1D(K_X, PAN_DELAY, R_PAN, Q_POS_PAN, Q_VEL_PAN, PAN_MAX_VEL_EST)
    kf_tilt = AxisKalman1D(K_Y, TILT_DELAY, R_TILT, Q_POS_TILT, Q_VEL_TILT, TILT_MAX_VEL_EST)

    ctrl_pan = AxisPDFController(
        PAN_KP, PAN_KD, PAN_N, PAN_K_FF, K_X,
        PAN_DZ_ENTER_DEG, PAN_DZ_EXIT_DEG, WAKE_VEL_DEG_S
    )
    ctrl_tilt = AxisPDFController(
        TILT_KP, TILT_KD, TILT_N, TILT_K_FF, K_Y,
        TILT_DZ_ENTER_DEG, TILT_DZ_EXIT_DEG, WAKE_VEL_DEG_S
    )

    # Control Flags
    armed = False            # Safe standby at startup
    pan_enabled = True
    tilt_enabled = True
    ff_enabled = True
    dz_enabled = True
    gamma_enabled = False

    # Dynamic States
    target_active = False
    lost_frames = 0
    lost_start_t = None
    prev_w_pan = 0.0
    theta_tilt_deg = 0.0

    prev_small = None
    dup_count_total = 0
    prev_fresh_time = time.perf_counter()

    # Keep last display values for duplicate frames
    last_hud_frame = None
    send_center_cmd(ser)

    print("=========================================================================")
    print("Falcon Eye - Dual-Axis Tracking & CSV Test Suite (COM10)")
    print("  [SPACE] Arm / Standby      [X] Toggle Pan        [Y] Toggle Tilt")
    print("  [0]     Center Tilt & Stop [D] Toggle Deadzone   [F] Toggle Feedforward")
    print("  [E]     Toggle Night Gamma [ [ / ] ] Exposure    [Q] Safe Quit")
    print("  [C]     CSV (manual)       [1] static  [2] slow  [3] fast  [4] coast")
    print("  [R]     Record MP4         [B] CSV + MP4 together")
    print(f"Logs folder: {OUTPUT_DIR}")
    print("=========================================================================")

    try:
        while True:
            t_cap0 = time.perf_counter()
            ret, raw_frame = cap.read()
            t_cap1 = time.perf_counter()
            if not ret:
                print("[ERROR] Failed to read frame from camera.")
                break

            cap_ms = (t_cap1 - t_cap0) * 1000.0

            # 1) Duplicate frame guard (prevents Kalman velocity explosion)
            small = raw_frame[::16, ::16]
            is_dup = False
            if prev_small is not None:
                diff = float(np.mean(np.abs(small.astype(np.int16) - prev_small.astype(np.int16))))
                if diff < DUP_FRAME_DIFF_THRESH:
                    is_dup = True
            prev_small = small

            if is_dup:
                dup_count_total += 1
                # Keep serial alive with current safe command without updating Kalman
                send_dual_cmd(ser, prev_w_pan if (armed and pan_enabled) else 0.0, theta_tilt_deg)
                if csv_logger.is_logging:
                    csv_logger.log({
                        "now": t_cap1, "dt_ms": 0.0, "fps": 0.0, "cap_ms": cap_ms,
                        "yolo_ms": None, "yolo_infer_ms": None, "dup_frame": 1,
                        "mode": "DUP_SKIP", "event": "DUP_SKIP",
                        "armed": int(armed), "pan_en": int(pan_enabled), "tilt_en": int(tilt_enabled),
                        "ff_en": int(ff_enabled), "dz_en": int(dz_enabled),
                        "detected": 0, "conf": None, "box_w_px": None, "box_h_px": None,
                        "cx_px": None, "cy_px": None, "edge_x": 0, "edge_y": 0,
                        "kf_active": int(target_active), "lost_frames": lost_frames,
                        "ex_meas_px": None, "ex_pred_px": None, "innov_x_px": None, "ex_filt_px": None,
                        "vx_raw_deg_s": None, "vx_eff_deg_s": None,
                        "w_pan_delayed": kf_pan.last_delayed_w, "w_pan_p": 0.0, "w_pan_d": 0.0,
                        "v_ff_pan": 0.0, "w_pan_raw": 0.0, "w_pan_cmd": prev_w_pan,
                        "hold_pan": int(ctrl_pan.holding), "hit_pan_sat": 0, "hit_pan_rate": 0,
                        "ey_meas_px": None, "ey_pred_px": None, "innov_y_px": None, "ey_filt_px": None,
                        "vy_raw_deg_s": None, "vy_eff_deg_s": None,
                        "w_tilt_delayed": kf_tilt.last_delayed_w, "w_tilt_p": 0.0, "w_tilt_d": 0.0,
                        "v_ff_tilt": 0.0, "w_tilt_raw": 0.0, "w_tilt_cmd": 0.0, "w_tilt_actual": 0.0,
                        "theta_tilt_deg": theta_tilt_deg, "hold_tilt": int(ctrl_tilt.holding),
                        "hit_tilt_spd_sat": 0, "hit_tilt_ang_sat": 0,
                        "exposure": exposure, "gamma_on": int(gamma_enabled),
                        "serial_ok": int(ser is not None),
                    })
                if last_hud_frame is not None:
                    cv2.imshow("Falcon Eye - Dual Axis Tracker", last_hud_frame)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), ord("Q")):
                    break
                continue

            # Fresh frame timing
            dt_raw = t_cap1 - prev_fresh_time
            prev_fresh_time = t_cap1
            dt_ms = dt_raw * 1000.0
            dt = float(np.clip(dt_raw, 0.005, 0.25))
            fps = 1.0 / max(dt_raw, 1e-4)

            # Optional night gamma enhancement
            frame = cv2.LUT(raw_frame, gamma_lut) if gamma_enabled else raw_frame

            # 2) Predict Kalman BEFORE detection so spatial gate uses latest predicted center
            ex_pred = ey_pred = None
            w_pan_del = kf_pan.last_delayed_w
            w_tilt_del = kf_tilt.last_delayed_w
            exp_cx, exp_cy = AIM_X, AIM_Y

            if target_active:
                ex_pred, w_pan_del = kf_pan.predict(t_cap1, dt)
                ey_pred, w_tilt_del = kf_tilt.predict(t_cap1, dt)
                exp_cx = AIM_X + ex_pred
                exp_cy = AIM_Y + ey_pred

            # 3) YOLO detection with Dual-Confidence & Spatial Gating
            t_y0 = time.perf_counter()
            yolo_conf = CONF_TRACK if target_active else CONF_ACQUIRE
            results = model(frame, conf=yolo_conf, verbose=False)[0]
            yolo_ms = (time.perf_counter() - t_y0) * 1000.0
            yolo_infer_ms = results.speed.get("inference") if isinstance(results.speed, dict) else None

            best = select_best_detection(results, target_active, exp_cx, exp_cy)

            detected = 0
            conf = box_w = box_h = cx = cy = None
            ex_meas = ey_meas = None
            edge_x = edge_y = 0
            box_data = None

            if best is not None:
                x1, y1, x2, y2, cx, cy, conf = best
                detected = 1
                box_w = x2 - x1
                box_h = y2 - y1
                ex_meas = cx - AIM_X
                ey_meas = cy - AIM_Y
                edge_x = 1 if (x1 <= EDGE_MARGIN_PX or x2 >= IMG_W - EDGE_MARGIN_PX) else 0
                edge_y = 1 if (y1 <= EDGE_MARGIN_PX or y2 >= IMG_H - EDGE_MARGIN_PX) else 0
                box_data = (x1, y1, x2, y2, conf)

            # 4) Kalman Update / Coasting / Reset
            innov_x = innov_y = None
            ex_filt = ey_filt = None
            vx_raw = vx_eff = None
            vy_raw = vy_eff = None

            w_pan_p = w_pan_d = v_ff_pan = w_pan_raw = 0.0
            w_pan_cmd = 0.0
            hit_pan_sat = hit_pan_rate = 0

            w_tilt_p = w_tilt_d = v_ff_tilt = w_tilt_raw = 0.0
            w_tilt_cmd = w_tilt_actual = 0.0
            hit_tilt_spd = hit_tilt_ang = 0

            event = "IDLE"
            locked = False
            kf_pt = None

            if not target_active:
                if detected:
                    kf_pan.init_state(ex_meas)
                    kf_tilt.init_state(ey_meas)
                    ctrl_pan.reset(ex_meas)
                    ctrl_tilt.reset(ey_meas)
                    target_active = True
                    lost_frames = 0
                    lost_start_t = None
                    ex_filt, vx_raw, vx_eff = ex_meas, 0.0, 0.0
                    ey_filt, vy_raw, vy_eff = ey_meas, 0.0, 0.0
                    event = "INIT"
                else:
                    # Smoothly bring Pan to 0 if it was moving
                    w_pan_cmd, hit_pan_sat, hit_pan_rate = apply_pan_limits(0.0, prev_w_pan, dt)
                    prev_w_pan = w_pan_cmd
            else:
                if detected:
                    innov_x = ex_meas - ex_pred
                    innov_y = ey_meas - ey_pred
                    kf_pan.update(ex_meas, edge_clipped=bool(edge_x))
                    kf_tilt.update(ey_meas, edge_clipped=bool(edge_y))
                    lost_frames = 0
                    lost_start_t = None
                else:
                    lost_frames += 1
                    if lost_start_t is None:
                        lost_start_t = t_cap1
                    # Decay velocity on every missed frame to prevent runaway
                    kf_pan.decay_velocity(COAST_VEL_DECAY)
                    kf_tilt.decay_velocity(COAST_VEL_DECAY)

                coast_elapsed = (t_cap1 - lost_start_t) if lost_start_t is not None else 0.0
                if lost_frames == 0 or coast_elapsed <= MAX_COAST_SEC:
                    ex_filt, vx_raw, vx_eff = kf_pan.get_state()
                    ey_filt, vy_raw, vy_eff = kf_tilt.get_state()

                    kf_pt = (
                        int(np.clip(AIM_X + ex_filt, 0, IMG_W - 1)),
                        int(np.clip(AIM_Y + ey_filt, 0, IMG_H - 1)),
                    )
                    err_mag = float(np.hypot(ex_filt, ey_filt))
                    locked = bool(detected and err_mag <= LOCK_RADIUS_PX)

                    if armed:
                        # --- Pan Control ---
                        if pan_enabled:
                            w_pan_p, w_pan_d, v_ff_pan, w_pan_raw = ctrl_pan.compute(
                                ex_filt, vx_eff, dt, ff_enabled=ff_enabled, dz_enabled=dz_enabled
                            )
                            w_pan_cmd, hit_pan_sat, hit_pan_rate = apply_pan_limits(
                                w_pan_raw, prev_w_pan, dt
                            )
                            prev_w_pan = w_pan_cmd
                        else:
                            ctrl_pan.reset(ex_filt)
                            w_pan_cmd, hit_pan_sat, hit_pan_rate = apply_pan_limits(0.0, prev_w_pan, dt)
                            prev_w_pan = w_pan_cmd

                        # --- Tilt Control ---
                        if tilt_enabled:
                            w_tilt_p, w_tilt_d, v_ff_tilt, w_tilt_raw = ctrl_tilt.compute(
                                ey_filt, vy_eff, dt, ff_enabled=ff_enabled, dz_enabled=dz_enabled
                            )
                            w_tilt_cmd, theta_tilt_deg, w_tilt_actual, hit_tilt_spd, hit_tilt_ang = apply_tilt_limits(
                                theta_tilt_deg, w_tilt_raw, dt
                            )
                        else:
                            ctrl_tilt.reset(ey_filt)
                            w_tilt_cmd = 0.0
                            w_tilt_actual = 0.0

                        event = "TRACK" if detected else "COAST"
                    else:
                        ctrl_pan.reset(ex_filt)
                        ctrl_tilt.reset(ey_filt)
                        w_pan_cmd, hit_pan_sat, hit_pan_rate = apply_pan_limits(0.0, prev_w_pan, dt)
                        prev_w_pan = w_pan_cmd
                        w_tilt_cmd = 0.0
                        w_tilt_actual = 0.0
                        event = "STANDBY"
                else:
                    # Target lost beyond MAX_COAST_SEC
                    kf_pan.reset()
                    kf_tilt.reset()
                    ctrl_pan.reset(0.0)
                    ctrl_tilt.reset(0.0)
                    target_active = False
                    lost_frames = 0
                    lost_start_t = None
                    w_pan_cmd, hit_pan_sat, hit_pan_rate = apply_pan_limits(0.0, prev_w_pan, dt)
                    prev_w_pan = w_pan_cmd
                    event = "LOST_RESET"

            # 5) Send to ESP32 & timestamp commands AFTER YOLO + Serial send
            send_dual_cmd(ser, w_pan_cmd, theta_tilt_deg)
            t_sent = time.perf_counter()
            if target_active:
                kf_pan.push_cmd(t_sent, w_pan_cmd)
                kf_tilt.push_cmd(t_sent, w_tilt_actual)

            # Determine HUD mode
            if not armed:
                mode = "STANDBY"
            elif not target_active:
                mode = "SEARCHING"
            elif lost_frames > 0:
                mode = "COASTING"
            elif locked:
                mode = "LOCKED"
            else:
                mode = "TRACKING"

            # 6) Log CSV row (if active)
            csv_logger.log({
                "now": t_cap1, "dt_ms": dt_ms, "fps": fps, "cap_ms": cap_ms,
                "yolo_ms": yolo_ms, "yolo_infer_ms": yolo_infer_ms, "dup_frame": 0,
                "mode": mode, "event": event,
                "armed": int(armed), "pan_en": int(pan_enabled), "tilt_en": int(tilt_enabled),
                "ff_en": int(ff_enabled), "dz_en": int(dz_enabled),
                "detected": detected, "conf": conf, "box_w_px": box_w, "box_h_px": box_h,
                "cx_px": cx, "cy_px": cy, "edge_x": edge_x, "edge_y": edge_y,
                "kf_active": int(target_active), "lost_frames": lost_frames,
                "ex_meas_px": ex_meas, "ex_pred_px": ex_pred, "innov_x_px": innov_x, "ex_filt_px": ex_filt,
                "vx_raw_deg_s": vx_raw, "vx_eff_deg_s": vx_eff,
                "w_pan_delayed": w_pan_del, "w_pan_p": w_pan_p, "w_pan_d": w_pan_d,
                "v_ff_pan": v_ff_pan, "w_pan_raw": w_pan_raw, "w_pan_cmd": w_pan_cmd,
                "hold_pan": int(ctrl_pan.holding), "hit_pan_sat": hit_pan_sat, "hit_pan_rate": hit_pan_rate,
                "ey_meas_px": ey_meas, "ey_pred_px": ey_pred, "innov_y_px": innov_y, "ey_filt_px": ey_filt,
                "vy_raw_deg_s": vy_raw, "vy_eff_deg_s": vy_eff,
                "w_tilt_delayed": w_tilt_del, "w_tilt_p": w_tilt_p, "w_tilt_d": w_tilt_d,
                "v_ff_tilt": v_ff_tilt, "w_tilt_raw": w_tilt_raw, "w_tilt_cmd": w_tilt_cmd,
                "w_tilt_actual": w_tilt_actual, "theta_tilt_deg": theta_tilt_deg,
                "hold_tilt": int(ctrl_tilt.holding),
                "hit_tilt_spd_sat": hit_tilt_spd, "hit_tilt_ang_sat": hit_tilt_ang,
                "exposure": exposure, "gamma_on": int(gamma_enabled),
                "serial_ok": int(ser is not None),
            })

            # 7) Draw HUD & Record Video
            draw_hud(frame, {
                "mode": mode, "locked": locked, "box": box_data, "kf_pt": kf_pt,
                "pan_en": pan_enabled, "tilt_en": tilt_enabled,
                "ff_en": ff_enabled, "dz_en": dz_enabled,
                "fps": fps, "cap_ms": cap_ms, "yolo_ms": yolo_ms,
                "dup_cnt": dup_count_total, "exp": exposure, "gamma_on": gamma_enabled,
                "w_pan": w_pan_cmd, "th_tilt": theta_tilt_deg,
                "ex": ex_filt if ex_filt is not None else 0.0,
                "ey": ey_filt if ey_filt is not None else 0.0,
                "vx": vx_eff if vx_eff is not None else 0.0,
                "vy": vy_eff if vy_eff is not None else 0.0,
                "hold_pan": ctrl_pan.holding, "hold_tilt": ctrl_tilt.holding,
                "csv_on": csv_logger.is_logging, "csv_scen": csv_logger.scenario, "csv_rows": csv_logger.rows,
                "vid_on": recorder.is_recording,
            })

            last_hud_frame = frame
            recorder.write(frame)
            cv2.imshow("Falcon Eye - Dual Axis Tracker", frame)

            # 8) Keyboard Controls
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), ord("Q")):
                break
            elif key == ord(" "):
                armed = not armed
                if not armed:
                    prev_w_pan = 0.0
                    send_dual_cmd(ser, 0.0, theta_tilt_deg)
                print(f"[CTRL] System {'ARMED' if armed else 'STANDBY'}")
            elif key in (ord("x"), ord("X")):
                pan_enabled = not pan_enabled
                print(f"[AXIS] Pan {'ENABLED' if pan_enabled else 'DISABLED'}")
            elif key in (ord("y"), ord("Y")):
                tilt_enabled = not tilt_enabled
                print(f"[AXIS] Tilt {'ENABLED' if tilt_enabled else 'DISABLED'}")
            elif key == ord("0"):
                armed = False
                prev_w_pan = 0.0
                theta_tilt_deg = 0.0
                target_active = False
                lost_frames = 0
                lost_start_t = None
                kf_pan.reset()
                kf_tilt.reset()
                ctrl_pan.reset(0.0)
                ctrl_tilt.reset(0.0)
                send_center_cmd(ser)
                print("[CTRL] Pan stopped and Tilt recentered to 0.0 deg (STANDBY)")
            elif key in (ord("d"), ord("D")):
                dz_enabled = not dz_enabled
                print(f"[CTRL] Hysteresis Deadzone: {'ON' if dz_enabled else 'OFF'}")
            elif key in (ord("f"), ord("F")):
                ff_enabled = not ff_enabled
                print(f"[CTRL] Velocity Feedforward: {'ON' if ff_enabled else 'OFF'}")
            elif key in (ord("e"), ord("E")):
                gamma_enabled = not gamma_enabled
                print(f"[CAM] Night Gamma Enhancer: {'ON' if gamma_enabled else 'OFF'}")
            elif key == ord("["):
                exposure = max(MIN_EXPOSURE, exposure - 1)
                cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
                print(f"[CAM] Exposure set to {exposure}")
            elif key == ord("]"):
                exposure = min(MAX_EXPOSURE, exposure + 1)
                cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
                print(f"[CAM] Exposure set to {exposure}")
            elif key in (ord("c"), ord("C")):
                csv_logger.toggle(scenario="manual")
            elif key == ord("1"):
                csv_logger.toggle(scenario="static")
            elif key == ord("2"):
                csv_logger.toggle(scenario="slow")
            elif key == ord("3"):
                csv_logger.toggle(scenario="fast")
            elif key == ord("4"):
                csv_logger.toggle(scenario="coast")
            elif key in (ord("r"), ord("R")):
                recorder.toggle()
            elif key in (ord("b"), ord("B")):
                if csv_logger.is_logging and recorder.is_recording:
                    csv_logger.stop()
                    recorder.stop()
                else:
                    tag = make_timestamp()
                    if not csv_logger.is_logging:
                        csv_logger.start(scenario="both", tag=tag)
                    if not recorder.is_recording:
                        recorder.start(tag=tag)
    finally:
        send_dual_cmd(ser, 0.0, theta_tilt_deg)
        if ser is not None:
            ser.close()
        cap.release()
        csv_logger.stop()
        recorder.stop()
        cv2.destroyAllWindows()
        print("[EXIT] Clean shutdown complete.")


if __name__ == "__main__":
    main()