from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple
import numpy as np

from core import config as cfg


def angle_to_clock_hour(pan_deg: float) -> int:
    """Convert a pan angle (deg, 0=front, +=right) to tactical clock hour (1..12)."""
    deg_360 = pan_deg % 360.0
    hour = int((deg_360 + 15.0) // 30.0) % 12
    return 12 if hour == 0 else hour


@dataclass
class AxisStepResult:
    e_filt_px: float
    v_px_s: float
    v_lpf_px_s: float
    w_p: float
    w_d: float
    w_ff: float
    w_cmd: float
    in_deadzone: bool
    ff_cut: bool
    innov_px: float


@dataclass
class DualTrackResult:
    pan: AxisStepResult
    tilt: AxisStepResult
    pan_speed_cmd: float
    tilt_angle_cmd: float
    pred_cx: float
    pred_cy: float
    both_locked: bool


class AxisKalman1D:
    """
    1D Constant-Velocity Kalman Filter for image error & target velocity:
      State x = [e_px, v_px_s]^T
      Predict: e_k = e_{k-1} + v_{k-1}*dt - K * w_cam_delayed * dt
    Uses Joseph-form covariance update for numerical stability.
    """

    def __init__(
        self,
        gain_px_per_deg: float,
        r_var: float,
        q_pos: float,
        q_vel: float,
        v_max_px_s: float,
    ):
        self.K = float(gain_px_per_deg)
        self.R = float(r_var)
        self.q_pos = float(q_pos)
        self.q_vel = float(q_vel)
        self.v_max_px_s = float(v_max_px_s)

        self.x = np.zeros(2, dtype=np.float64)
        self.P = np.diag([100.0, 100.0]).astype(np.float64)
        self.initialized = False

    def reset(self, e_init: float = 0.0, v_init: float = 0.0) -> None:
        self.x = np.array([float(e_init), float(v_init)], dtype=np.float64)
        self.P = np.diag([25.0, 250.0]).astype(np.float64)
        self.initialized = True

    def clear(self) -> None:
        self.x = np.zeros(2, dtype=np.float64)
        self.P = np.diag([100.0, 100.0]).astype(np.float64)
        self.initialized = False

    def predict(self, dt: float, w_cam_delayed: float) -> Tuple[float, float]:
        dt = max(1e-4, min(float(dt), 0.25))
        F = np.array([[1.0, dt], [0.0, 1.0]], dtype=np.float64)
        scale = dt / 0.033333
        Q = np.diag([self.q_pos * scale, self.q_vel * scale])

        self.x[0] = self.x[0] + self.x[1] * dt - self.K * float(w_cam_delayed) * dt
        self.P = F @ self.P @ F.T + Q
        return float(self.x[0]), float(self.x[1])

    def update(self, e_meas: float, edge_clipped: bool = False) -> float:
        r_eff = self.R * cfg.EDGE_R_MULT if edge_clipped else self.R
        innov = float(e_meas) - float(self.x[0])
        S = float(self.P[0, 0]) + r_eff
        k0 = float(self.P[0, 0]) / S
        k1 = float(self.P[1, 0]) / S

        self.x[0] += k0 * innov
        self.x[1] = float(
            np.clip(self.x[1] + k1 * innov, -self.v_max_px_s, self.v_max_px_s)
        )

        # Joseph form covariance update: P = (I - K H) P (I - K H)^T + K R K^T
        ikh = np.array([[1.0 - k0, 0.0], [-k1, 1.0]], dtype=np.float64)
        k_vec = np.array([[k0], [k1]], dtype=np.float64)
        self.P = ikh @ self.P @ ikh.T + (k_vec @ k_vec.T) * r_eff
        return innov

    def damp_velocity(self, dt: float, decay_per_frame: float = cfg.COAST_VEL_DECAY) -> None:
        """Exponentially brake estimated velocity during COASTING."""
        factor = float(decay_per_frame) ** (max(1e-4, dt) / 0.033333)
        self.x[1] *= factor


class AxisController:
    """Single-axis tracker: Kalman + Delayed B*u + PDF + Anti-Overshoot FF + Hysteresis DZ."""

    def __init__(
        self,
        gain_px_per_deg: float,
        delay_s: float,
        r_var: float,
        q_pos: float,
        q_vel: float,
        kp: float,
        kd: float,
        n_filter: float,
        k_ff: float,
        ff_max_deg_s: float,
        max_speed_deg_s: float,
        max_accel_deg_s2: Optional[float],
        dz_enter_deg: float,
        dz_exit_deg: float,
        direction: int = 1,
    ):
        self.K = float(gain_px_per_deg)
        self.delay_s = float(delay_s)
        self.kp = float(kp)
        self.kd = float(kd)
        self.n_filter = float(n_filter)
        self.k_ff = float(k_ff)
        self.ff_max_deg_s = float(ff_max_deg_s)
        self.max_speed_deg_s = float(max_speed_deg_s)
        self.max_accel_deg_s2 = max_accel_deg_s2
        self.dz_enter_deg = float(dz_enter_deg)
        self.dz_exit_deg = float(dz_exit_deg)
        self.direction = int(direction)

        self.kf = AxisKalman1D(
            gain_px_per_deg=self.K,
            r_var=r_var,
            q_pos=q_pos,
            q_vel=q_vel,
            v_max_px_s=self.ff_max_deg_s * self.K * 1.25,
        )

        self.err_filt: float = 0.0
        self.v_lpf_px_s: float = 0.0
        self.prev_w_cmd: float = 0.0
        self.in_deadzone: bool = False
        self.cmd_history: Deque[Tuple[float, float]] = deque()
        self.last_delayed_w: float = 0.0

    def reset(self, e_init: float) -> None:
        self.kf.reset(e_init=e_init, v_init=0.0)
        self.err_filt = float(e_init)
        self.v_lpf_px_s = 0.0
        self.prev_w_cmd = 0.0
        self.in_deadzone = False
        self.cmd_history.clear()
        self.last_delayed_w = 0.0

    def clear(self) -> None:
        self.kf.clear()
        self.err_filt = 0.0
        self.v_lpf_px_s = 0.0
        self.prev_w_cmd = 0.0
        self.in_deadzone = False
        self.cmd_history.clear()
        self.last_delayed_w = 0.0

    def _pop_delayed_w(self, now: float) -> float:
        while self.cmd_history and (now - self.cmd_history[0][0]) >= self.delay_s:
            _, self.last_delayed_w = self.cmd_history.popleft()
        return self.last_delayed_w

    def record_actual_velocity(self, timestamp: float, w_actual_deg_s: float) -> None:
        """Record actual physical velocity sent to actuator for future B*u compensation."""
        self.cmd_history.append((float(timestamp), float(w_actual_deg_s) * self.direction))

    def predict_error_px(self) -> float:
        return float(self.kf.x[0])

    def step(
        self,
        dt: float,
        now: float,
        e_meas: Optional[float],
        edge_clipped: bool = False,
        ff_enabled: bool = True,
        dz_enabled: bool = True,
    ) -> AxisStepResult:
        dt = max(1e-4, min(float(dt), 0.25))
        w_del = self._pop_delayed_w(now)

        # 1) Kalman Predict with delayed camera motion compensation
        self.kf.predict(dt, w_del)

        # 2) Kalman Update or damped COAST
        innov = 0.0
        if e_meas is not None:
            innov = self.kf.update(e_meas, edge_clipped=edge_clipped)
        else:
            self.kf.damp_velocity(dt, cfg.COAST_VEL_DECAY)

        e_filt = float(self.kf.x[0])
        v_raw = float(self.kf.x[1])
        e_cmd = e_filt + v_raw * cfg.LEAD_TIME

        # 3) Fast Velocity LPF + Soft Velocity Deadzone
        alpha_v = cfg.VEL_LPF_ALPHA
        self.v_lpf_px_s = alpha_v * v_raw + (1.0 - alpha_v) * self.v_lpf_px_s
        v_deg = self.v_lpf_px_s / self.K

        if abs(v_deg) <= cfg.VEL_SOFT_DZ_DEG_S:
            v_deg_eff = 0.0
        else:
            v_deg_eff = np.sign(v_deg) * (abs(v_deg) - cfg.VEL_SOFT_DZ_DEG_S)

        # 4) Parallel PDF Controller (dt-invariant first-order derivative filter)
        denom = 1.0 + self.n_filter * dt
        w_d = self.kd * self.n_filter * (e_cmd - self.err_filt) / denom
        self.err_filt = self.err_filt + ((self.n_filter * dt) / denom) * (e_cmd - self.err_filt)
        w_p = self.kp * e_cmd

        # 5) Feedforward + Anti-Overshoot Reversal Gate (Improvement #2)
        w_ff = 0.0
        ff_cut = False
        if ff_enabled:
            w_ff_cand = float(
                np.clip(self.k_ff * v_deg_eff, -self.ff_max_deg_s, self.ff_max_deg_s)
            )
            if abs(e_filt) > cfg.FF_OPPOSE_ERR_PX and (e_filt * w_ff_cand < 0.0):
                w_ff = 0.0
                ff_cut = True
                # Help LPF shed stale velocity direction immediately on reversal
                self.v_lpf_px_s *= 0.5
            else:
                w_ff = w_ff_cand

        # 6) Hysteresis Deadzone
        abs_err_deg = abs(e_filt) / self.K
        if dz_enabled:
            if not self.in_deadzone:
                if abs_err_deg <= self.dz_enter_deg and abs(v_deg_eff) <= cfg.VEL_SOFT_DZ_DEG_S:
                    self.in_deadzone = True
            else:
                if abs_err_deg >= self.dz_exit_deg:
                    self.in_deadzone = False
        else:
            self.in_deadzone = False

        if self.in_deadzone:
            w_raw = 0.0
            w_p = 0.0
            w_d = 0.0
            w_ff = 0.0
            self.err_filt = e_cmd  # Prevent derivative kick upon exiting deadzone
        else:
            w_raw = (w_p + w_d + w_ff) * self.direction

        # 7) Saturation & optional Rate Limiter (Pan stepper accel protection)
        w_sat = float(np.clip(w_raw, -self.max_speed_deg_s, self.max_speed_deg_s))
        if self.max_accel_deg_s2 is not None:
            max_delta = self.max_accel_deg_s2 * dt
            delta = float(np.clip(w_sat - self.prev_w_cmd, -max_delta, max_delta))
            w_cmd = self.prev_w_cmd + delta
        else:
            w_cmd = w_sat

        self.prev_w_cmd = w_cmd

        return AxisStepResult(
            e_filt_px=e_filt,
            v_px_s=v_raw,
            v_lpf_px_s=self.v_lpf_px_s,
            w_p=float(w_p),
            w_d=float(w_d),
            w_ff=float(w_ff),
            w_cmd=float(w_cmd),
            in_deadzone=self.in_deadzone,
            ff_cut=ff_cut,
            innov_px=float(innov),
        )


class DualAxisTracker:
    """Coordinated Pan (velocity stepper) + Tilt (integrated angle servo) tracking math."""

    def __init__(self, img_w: int = cfg.IMG_W, img_h: int = cfg.IMG_H):
        self.img_w = int(img_w)
        self.img_h = int(img_h)
        self.cx_center = self.img_w / 2.0
        self.cy_center = self.img_h / 2.0

        self.pan = AxisController(
            gain_px_per_deg=cfg.K_X,
            delay_s=cfg.CAMERA_DELAY_PAN,
            r_var=cfg.R_PAN,
            q_pos=cfg.Q_POS_PAN,
            q_vel=cfg.Q_VEL_PAN,
            kp=cfg.PAN_KP,
            kd=cfg.PAN_KD,
            n_filter=cfg.PAN_N,
            k_ff=cfg.PAN_K_FF,
            ff_max_deg_s=cfg.PAN_FF_MAX_DEG_S,
            max_speed_deg_s=cfg.PAN_MAX_SPEED_DEG_S,
            max_accel_deg_s2=cfg.PAN_MAX_ACCEL_DEG_S2,
            dz_enter_deg=cfg.PAN_DZ_ENTER_DEG,
            dz_exit_deg=cfg.PAN_DZ_EXIT_DEG,
            direction=cfg.PAN_DIR,
        )

        self.tilt = AxisController(
            gain_px_per_deg=cfg.K_Y,
            delay_s=cfg.CAMERA_DELAY_TILT,
            r_var=cfg.R_TILT,
            q_pos=cfg.Q_POS_TILT,
            q_vel=cfg.Q_VEL_TILT,
            kp=cfg.TILT_KP,
            kd=cfg.TILT_KD,
            n_filter=cfg.TILT_N,
            k_ff=cfg.TILT_K_FF,
            ff_max_deg_s=cfg.TILT_FF_MAX_DEG_S,
            max_speed_deg_s=cfg.TILT_MAX_SPEED_DEG_S,
            max_accel_deg_s2=None,  # Servo has fast internal response; clamp angle below
            dz_enter_deg=cfg.TILT_DZ_ENTER_DEG,
            dz_exit_deg=cfg.TILT_DZ_EXIT_DEG,
            direction=cfg.TILT_DIR,
        )

        self.tilt_angle_cmd: float = 0.0
        self.active: bool = False

    def reset(self, cx: float, cy: float, current_tilt_deg: float) -> None:
        ex_init = float(cx) - self.cx_center
        ey_init = float(cy) - self.cy_center  # Negative = UP, Positive = DOWN
        self.pan.reset(ex_init)
        self.tilt.reset(ey_init)
        self.tilt_angle_cmd = float(
            np.clip(current_tilt_deg, cfg.TILT_MIN_DEG, cfg.TILT_MAX_DEG)
        )
        self.active = True

    def clear(self) -> None:
        self.pan.clear()
        self.tilt.clear()
        self.active = False

    def get_predicted_pixel(self) -> Tuple[float, float]:
        return (
            self.cx_center + self.pan.predict_error_px(),
            self.cy_center + self.tilt.predict_error_px(),
        )

    def step(
        self,
        dt: float,
        now: float,
        cx_meas: Optional[float],
        cy_meas: Optional[float],
        edge_x: bool = False,
        edge_y: bool = False,
        armed: bool = True,
        ff_enabled: bool = True,
        dz_enabled: bool = True,
        pan_limit_flag: int = 0,
    ) -> DualTrackResult:
        dt = max(1e-4, min(float(dt), 0.25))
        ex_meas = (float(cx_meas) - self.cx_center) if cx_meas is not None else None
        ey_meas = (float(cy_meas) - self.cy_center) if cy_meas is not None else None

        pan_res = self.pan.step(
            dt=dt,
            now=now,
            e_meas=ex_meas,
            edge_clipped=edge_x,
            ff_enabled=ff_enabled,
            dz_enabled=dz_enabled,
        )
        tilt_res = self.tilt.step(
            dt=dt,
            now=now,
            e_meas=ey_meas,
            edge_clipped=edge_y,
            ff_enabled=ff_enabled,
            dz_enabled=dz_enabled,
        )

        # Compute actual actuator commands (respecting armed flag & wire limit)
        if armed:
            pan_speed = pan_res.w_cmd
            if (pan_limit_flag > 0 and pan_speed > 0.0) or (
                pan_limit_flag < 0 and pan_speed < 0.0
            ):
                pan_speed = 0.0

            new_tilt = float(
                np.clip(
                    self.tilt_angle_cmd + tilt_res.w_cmd * dt,
                    cfg.TILT_MIN_DEG,
                    cfg.TILT_MAX_DEG,
                )
            )
            w_tilt_actual = (new_tilt - self.tilt_angle_cmd) / dt
            self.tilt_angle_cmd = new_tilt
        else:
            pan_speed = 0.0
            w_tilt_actual = 0.0

        # Record true velocity sent to actuators for delayed B*u alignment
        self.pan.record_actual_velocity(now, pan_speed)
        self.tilt.record_actual_velocity(now, w_tilt_actual)

        pred_cx = self.cx_center + pan_res.e_filt_px
        pred_cy = self.cy_center + tilt_res.e_filt_px

        return DualTrackResult(
            pan=pan_res,
            tilt=tilt_res,
            pan_speed_cmd=float(pan_speed),
            tilt_angle_cmd=float(self.tilt_angle_cmd),
            pred_cx=float(pred_cx),
            pred_cy=float(pred_cy),
            both_locked=bool(pan_res.in_deadzone and tilt_res.in_deadzone),
        )