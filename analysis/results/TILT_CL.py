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
# مجلد حفظ نتائج الاختبار (بجانب ملف السكربت مباشرة)
# ==============================================================================
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUTPUT_DIR = os.path.join(SCRIPT_DIR, "test_logs")
os.makedirs(OUTPUT_DIR, exist_ok=True)


def make_timestamp():
    return datetime.now().strftime("%Y%m%d_%H%M%S")


def fmt(val, digits=3):
    return "" if val is None else f"{val:.{digits}f}"


# ==============================================================================
# [قسم معزول 1] مسجّل الفيديو (يدوي فقط عبر 'r' أو 'b')
# ==============================================================================
class VideoRecorder:
    def __init__(self, fps=25.0, prefix="tilt_test"):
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
        print(f"[Video] بدأ التسجيل في: {self.filename}")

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
            print(f"[Video] تم الحفظ: {self.filename}")
        self.is_recording = False


# ==============================================================================
# [قسم معزول 2] مسجّل بيانات الاختبار CSV (يدوي حصراً عبر 'c' أو 'b')
# ==============================================================================
class CSVLogger:
    HEADERS = [
        "frame_idx",
        "t_s",
        "dt_ms",
        "fps",
        "cap_ms",
        "yolo_ms",
        "yolo_infer_ms",
        "detected",
        "conf",
        "box_w_px",
        "box_h_px",
        "cy_px",
        "ey_meas_px",
        "kf_active",
        "lost_frames",
        "ey_pred_px",
        "innov_px",
        "ey_filt_px",
        "vy_px_s",
        "w_delayed_u_deg_s",
        "w_p_deg_s",
        "w_d_deg_s",
        "v_ff_deg_s",
        "w_raw_deg_s",
        "w_tilt_cmd_deg_s",
        "w_actual_deg_s",
        "theta_deg",
        "theta_sent_esp_deg",
        "hit_speed_sat",
        "hit_angle_sat",
        "motor_enabled",
        "serial_connected",
        "event",
    ]

    def __init__(self, prefix="tilt_test"):
        self.prefix = prefix
        self.is_logging = False
        self.file = None
        self.writer = None
        self.filename = ""
        self._reset_stats()

    def _reset_stats(self):
        self.t_start = None
        self.last_t = 0.0
        self.row_count = 0
        self.det_count = 0
        self.speed_sat_count = 0
        self.angle_sat_count = 0
        self.lost_reset_count = 0
        self.fps_list = []
        self.cap_ms_list = []
        self.yolo_ms_list = []
        self.ey_meas_list = []
        self.max_abs_vy = 0.0
        self.max_abs_w_raw = 0.0

    def start(self, tag=None):
        if self.is_logging:
            return
        tag = tag or make_timestamp()
        self.filename = os.path.join(OUTPUT_DIR, f"{self.prefix}_{tag}.csv")
        self.file = open(self.filename, mode="w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.writer.writerow(self.HEADERS)
        self.file.flush()
        self._reset_stats()
        self.is_logging = True
        print(f"[CSV] بدأ التسجيل في: {self.filename}")

    def toggle(self, tag=None):
        if not self.is_logging:
            self.start(tag)
        else:
            self.stop()

    def log(
        self,
        now,
        dt_ms,
        fps,
        cap_ms,
        yolo_ms,
        yolo_infer_ms,
        detected,
        conf,
        box_w_px,
        box_h_px,
        cy_px,
        ey_meas_px,
        kf_active,
        lost_frames,
        ey_pred_px,
        innov_px,
        ey_filt_px,
        vy_px_s,
        w_delayed_u_deg_s,
        w_p_deg_s,
        w_d_deg_s,
        v_ff_deg_s,
        w_raw_deg_s,
        w_tilt_cmd_deg_s,
        w_actual_deg_s,
        theta_deg,
        theta_sent_esp_deg,
        hit_speed_sat,
        hit_angle_sat,
        motor_enabled,
        serial_connected,
        event,
    ):
        if not self.is_logging or self.writer is None:
            return

        if self.t_start is None:
            self.t_start = now
        t_rel = now - self.t_start
        self.last_t = t_rel
        self.row_count += 1

        self.fps_list.append(fps)
        self.cap_ms_list.append(cap_ms)
        self.yolo_ms_list.append(yolo_ms)
        if detected:
            self.det_count += 1
            if ey_meas_px is not None:
                self.ey_meas_list.append(ey_meas_px)
        if vy_px_s is not None and abs(vy_px_s) > self.max_abs_vy:
            self.max_abs_vy = abs(vy_px_s)
        if abs(w_raw_deg_s) > self.max_abs_w_raw:
            self.max_abs_w_raw = abs(w_raw_deg_s)
        self.speed_sat_count += hit_speed_sat
        self.angle_sat_count += hit_angle_sat
        if event == "LOST_RESET":
            self.lost_reset_count += 1

        self.writer.writerow([
            self.row_count,
            f"{t_rel:.4f}",
            f"{dt_ms:.2f}",
            f"{fps:.2f}",
            f"{cap_ms:.2f}",
            f"{yolo_ms:.2f}",
            fmt(yolo_infer_ms, 2),
            detected,
            fmt(conf, 3),
            fmt(box_w_px, 1),
            fmt(box_h_px, 1),
            fmt(cy_px, 2),
            fmt(ey_meas_px, 2),
            kf_active,
            lost_frames,
            fmt(ey_pred_px, 2),
            fmt(innov_px, 2),
            fmt(ey_filt_px, 2),
            fmt(vy_px_s, 2),
            f"{w_delayed_u_deg_s:.2f}",
            f"{w_p_deg_s:.2f}",
            f"{w_d_deg_s:.2f}",
            f"{v_ff_deg_s:.2f}",
            f"{w_raw_deg_s:.2f}",
            f"{w_tilt_cmd_deg_s:.2f}",
            f"{w_actual_deg_s:.2f}",
            f"{theta_deg:.2f}",
            f"{theta_sent_esp_deg:.2f}",
            hit_speed_sat,
            hit_angle_sat,
            motor_enabled,
            serial_connected,
            event,
        ])

        if self.row_count % 10 == 0:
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

        print(f"\n[CSV] تم إيقاف وحفظ الملف: {self.filename}")
        n = self.row_count
        if n == 0:
            print("[CSV] لم تُسجَّل أي صفوف.")
            return

        avg_fps = sum(self.fps_list) / n
        min_fps = min(self.fps_list)
        avg_cap = sum(self.cap_ms_list) / n
        avg_yolo = sum(self.yolo_ms_list) / n
        det_pct = 100.0 * self.det_count / n

        print(f"  المدة: {self.last_t:.2f} s | الصفوف: {n} | نسبة الكشف: {det_pct:.1f}%")
        print(f"  FPS: متوسط {avg_fps:.1f} (أدنى {min_fps:.1f}) | cap: {avg_cap:.1f} ms | yolo: {avg_yolo:.1f} ms")
        if self.ey_meas_list:
            rmse_meas = (sum(e * e for e in self.ey_meas_list) / len(self.ey_meas_list)) ** 0.5
            max_meas = max(abs(e) for e in self.ey_meas_list)
            print(f"  الخطأ المقاس |eY|: أقصى {max_meas:.1f} px | RMSE {rmse_meas:.1f} px")
        print(f"  أقصى |vY|: {self.max_abs_vy:.1f} px/s | أقصى |w_raw|: {self.max_abs_w_raw:.1f} deg/s")
        print(f"  تشبّع سرعة: {self.speed_sat_count} | حد زاوية: {self.angle_sat_count} | LOST_RESET: {self.lost_reset_count}\n")


# ==============================================================================
# 1. الإعدادات الأساسية (الكاميرا، النموذج، السيريال)
# ==============================================================================
MODEL_PATH = r"C:\Users\Rami\Desktop\YOLO\runs\detect\FalconEye_Models\drone_v6\weights\best.pt"
CAMERA_INDEX = 1
IMG_W, IMG_H = 640, 480
CONF_THRESHOLD = 0.4
RECORD_FPS = 25.0

ENABLE_SERIAL = True
SERIAL_PORT = "COM10"         # عدّل رقم المنفذ حسب جهازك
BAUD_RATE = 115200

# اتجاه السيرفو: غيّره إلى -1 إذا تحركت الكاميرا بعكس اتجاه الدرون
TILT_DIR = 1


# ==============================================================================
# 2. معاملات محور Tilt المعتمدة من المحاكاة و PID Tuner (MG90S)
# ==============================================================================
K_Y = 16.65                   # الكسب العمودي المقاس (px/deg)
CAMERA_DELAY = 0.111          # التأخير الصافي المقاس (s)

# كالمان فلتر لمحور Y فقط: [ey_px; vy_drone_px_s]
LEAD_TIME = 0.0               # مُصفّر لمنع التعويض المزدوج مع التغذية الأمامية
R_TILT = 0.35                 # تباين ضجيج السكون العمودي المقاس
Q_POS_TILT = 0.5
Q_VEL_TILT = 5.0
MAX_LOST_FRAMES = 10

# متحكم PDF + تغذية أمامية (من PID Tuner: PM = 64.8°, OS = 1.05%)
TILT_KP = 0.2054
TILT_KD = 0.0076601
TILT_N = 4.2084
TILT_K_FF = 0.8

# حدود السرعة والزاوية الميكانيكية (Saturation & Clamped 1/s)
MAX_SPEED_DEG_S = 80.0
MIN_ANGLE_DEG = -80.0         # يعادل 10° على السيرفو حول المنتصف 90°
MAX_ANGLE_DEG = 80.0          # يعادل 170° على السيرفو حول المنتصف 90°


# ==============================================================================
# 3. الدوال المساعدة
# ==============================================================================
def open_serial():
    if not ENABLE_SERIAL:
        return None
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.05)
        time.sleep(2.0)       # انتظار إقلاع ESP32 بعد فتح المنفذ
        print(f"[Serial] تم الاتصال بـ {SERIAL_PORT} بسرعة {BAUD_RATE}")
        return ser
    except Exception as e:
        print(f"[Serial] تعذّر فتح المنفذ {SERIAL_PORT} (سيعمل العرض فقط): {e}")
        return None


def send_tilt_angle(ser, theta_sent_deg):
    if ser is None:
        return
    try:
        ser.write(f"{theta_sent_deg:.2f}\n".encode("ascii"))
    except Exception as e:
        print(f"[Serial] خطأ في الإرسال: {e}")


def clamp_speed(w_raw):
    hit_speed_sat = 1 if abs(w_raw) > MAX_SPEED_DEG_S else 0
    w_cmd = max(-MAX_SPEED_DEG_S, min(MAX_SPEED_DEG_S, w_raw))
    return w_cmd, hit_speed_sat


def integrate_angle(theta_prev, w_cmd, dt):
    """المكامل البرمجي (1/s) مع تقييد الزاوية ±80° وإرجاع السرعة الفعلية لكالمان"""
    theta_raw = theta_prev + w_cmd * dt
    hit_angle_sat = 1 if (theta_raw < MIN_ANGLE_DEG or theta_raw > MAX_ANGLE_DEG) else 0
    theta_new = max(MIN_ANGLE_DEG, min(MAX_ANGLE_DEG, theta_raw))
    w_actual = (theta_new - theta_prev) / dt
    return theta_new, w_actual, hit_angle_sat


def pdf_step(err, err_filt_prev, dt):
    """متحكم PD مع مرشّح مشتقة (Parallel PDF) — يرجع حدّي P و D منفصلَين"""
    denom = 1.0 + TILT_N * dt
    p_out = TILT_KP * err
    d_out = TILT_KD * TILT_N * (err - err_filt_prev) / denom
    alpha = (TILT_N * dt) / denom
    err_filt_new = err_filt_prev + alpha * (err - err_filt_prev)
    return p_out, d_out, err_filt_new


def init_kalman_tilt(ey_meas):
    kf = KalmanFilter(dim_x=2, dim_z=1)
    kf.x = np.array([[ey_meas],
                     [0.0]])
    kf.H = np.array([[1.0, 0.0]])
    kf.P = np.diag([100.0, 100.0])
    kf.Q = np.diag([Q_POS_TILT, Q_VEL_TILT])
    kf.R = np.array([[R_TILT]])
    return kf


def get_delayed_cmd(cmd_history, now, last_delayed_w):
    """إرجاع سرعة السيرفو الفعلية قبل CAMERA_DELAY لمطابقة توقيت الصورة"""
    while cmd_history and (now - cmd_history[0][0]) >= CAMERA_DELAY:
        _, last_delayed_w = cmd_history.popleft()
    return last_delayed_w


# ==============================================================================
# 4. الحلقة الرئيسية (اختبار محور Y مع تسجيل CSV يدوي)
# ==============================================================================
model = YOLO(MODEL_PATH)
cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, IMG_W)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, IMG_H)
cap.set(cv2.CAP_PROP_FPS, 30)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

ser = open_serial()
recorder = VideoRecorder(fps=RECORD_FPS)
csv_logger = CSVLogger()

print("=================================================================")
print("اختبار محور Tilt (MG90S) فقط | التسجيل CSV مطفأ افتراضياً")
print("  'c' : بدء/إيقاف تسجيل CSV فقط")
print("  'r' : بدء/إيقاف تسجيل الفيديو فقط")
print("  'b' : بدء/إيقاف CSV + الفيديو معاً بنفس الطابع الزمني")
print("  's' : إيقاف/تفعيل حركة السيرفو")
print("  '0' : إعادة توسيط السيرفو إلى 0° (المنتصف 90°)")
print("  'q' : خروج آمن")
print(f"مسار حفظ الملفات: {OUTPUT_DIR}")
print("=================================================================")

kf = None
lost_frames = 0
motor_enabled = True

tilt_err_filt = 0.0
theta_deg = 0.0

cmd_history = deque()
last_delayed_w = 0.0
prev_time = time.perf_counter()

send_tilt_angle(ser, 0.0)

try:
    while True:
        # 1. التقاط الإطار وقياس زمن الكاميرا
        t_before_cap = time.perf_counter()
        ret, frame = cap.read()
        t_after_cap = time.perf_counter()
        if not ret:
            break

        cap_ms = (t_after_cap - t_before_cap) * 1000.0
        dt_raw = t_after_cap - prev_time
        dt_ms = dt_raw * 1000.0
        dt = min(max(dt_raw, 1e-4), 0.5)
        prev_time = t_after_cap
        fps = 1.0 / dt_raw if dt_raw > 1e-4 else 0.0

        # 2. كشف YOLO
        t_y0 = time.perf_counter()
        results = model(frame, conf=CONF_THRESHOLD, verbose=False)[0]
        yolo_ms = (time.perf_counter() - t_y0) * 1000.0
        yolo_infer_ms = results.speed.get("inference") if isinstance(results.speed, dict) else None

        detected = 0
        conf = None
        box_w = None
        box_h = None
        cx = cy = None
        ey_meas = None

        if len(results.boxes) > 0:
            best_box = max(results.boxes, key=lambda b: float(b.conf[0]))
            x1, y1, x2, y2 = best_box.xyxy[0].tolist()
            conf = float(best_box.conf[0])
            box_w = x2 - x1
            box_h = y2 - y1
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0
            ey_meas = cy - (IMG_H / 2.0)
            detected = 1
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), (255, 140, 0), 2)

        # خط منتصف محور Y
        cv2.line(frame, (0, IMG_H // 2), (IMG_W, IMG_H // 2), (0, 255, 0), 1)

        # تهيئة متغيرات الإطار للتسجيل
        kf_active = 0
        ey_pred_before = None
        innov_px = None
        ey_filt = None
        vy_px = None
        w_delayed_u = 0.0
        w_p = 0.0
        w_d = 0.0
        v_ff = 0.0
        w_raw = 0.0
        w_tilt_cmd = 0.0
        w_actual = 0.0
        hit_speed_sat = 0
        hit_angle_sat = 0
        event = "IDLE"

        # 3. منطق كالمان والمتحكم والمكامل البرمجي (1/s)
        if kf is None:
            if ey_meas is not None:
                kf = init_kalman_tilt(ey_meas)
                tilt_err_filt = ey_meas
                lost_frames = 0
                kf_active = 1
                ey_filt = ey_meas
                vy_px = 0.0
                event = "INIT"
        else:
            last_delayed_w = get_delayed_cmd(cmd_history, t_after_cap, last_delayed_w)
            w_delayed_u = last_delayed_w

            kf.F = np.array([[1.0, dt],
                             [0.0, 1.0]])
            kf.B = np.array([[-K_Y * dt],
                             [0.0]])
            kf.predict(u=np.array([[w_delayed_u]]))
            ey_pred_before = float(kf.x[0, 0])

            if ey_meas is not None:
                innov_px = ey_meas - ey_pred_before
                kf.update(np.array([[ey_meas]]))
                lost_frames = 0
            else:
                lost_frames += 1

            if lost_frames <= MAX_LOST_FRAMES:
                kf_active = 1
                ey_filt = float(kf.x[0, 0])
                vy_px = float(kf.x[1, 0])
                ey_cmd = ey_filt + vy_px * LEAD_TIME

                if motor_enabled:
                    w_p, w_d, tilt_err_filt = pdf_step(ey_cmd, tilt_err_filt, dt)
                    v_ff = TILT_K_FF * (vy_px / K_Y)
                    w_raw = w_p + w_d + v_ff
                    w_tilt_cmd, hit_speed_sat = clamp_speed(w_raw)
                    theta_deg, w_actual, hit_angle_sat = integrate_angle(theta_deg, w_tilt_cmd, dt)
                    event = "TRACK" if ey_meas is not None else "COAST"
                else:
                    # منع قفزة المشتقة (D-kick) عند إعادة التفعيل بزر 's'
                    tilt_err_filt = ey_cmd
                    event = "PAUSED"
            else:
                kf = None
                cmd_history.clear()
                last_delayed_w = 0.0
                tilt_err_filt = 0.0
                event = "LOST_RESET"

        # 4. حفظ السرعة الفعلية في سجل التأخير وإرسال الزاوية للـ ESP32
        if kf is not None:
            cmd_history.append((t_after_cap, w_actual))

        theta_sent_esp = theta_deg * TILT_DIR
        send_tilt_angle(ser, theta_sent_esp)

        # 5. تسجيل الصف في ملف CSV (فقط إذا ضغطت 'c' أو 'b')
        csv_logger.log(
            now=t_after_cap,
            dt_ms=dt_ms,
            fps=fps,
            cap_ms=cap_ms,
            yolo_ms=yolo_ms,
            yolo_infer_ms=yolo_infer_ms,
            detected=detected,
            conf=conf,
            box_w_px=box_w,
            box_h_px=box_h,
            cy_px=cy,
            ey_meas_px=ey_meas,
            kf_active=kf_active,
            lost_frames=lost_frames,
            ey_pred_px=ey_pred_before,
            innov_px=innov_px,
            ey_filt_px=ey_filt,
            vy_px_s=vy_px,
            w_delayed_u_deg_s=w_delayed_u,
            w_p_deg_s=w_p,
            w_d_deg_s=w_d,
            v_ff_deg_s=v_ff,
            w_raw_deg_s=w_raw,
            w_tilt_cmd_deg_s=w_tilt_cmd,
            w_actual_deg_s=w_actual,
            theta_deg=theta_deg,
            theta_sent_esp_deg=theta_sent_esp,
            hit_speed_sat=hit_speed_sat,
            hit_angle_sat=hit_angle_sat,
            motor_enabled=1 if motor_enabled else 0,
            serial_connected=1 if ser is not None else 0,
            event=event,
        )

        # 6. الرسم على الشاشة
        if kf_active and ey_filt is not None and vy_px is not None:
            x_draw = int(cx) if cx is not None else IMG_W // 2
            if cy is not None:
                cv2.circle(frame, (x_draw, int(cy)), 5, (255, 140, 0), -1)
            est_y = int(ey_filt + IMG_H / 2.0)
            cv2.circle(frame, (x_draw, est_y), 10, (0, 0, 255), 2)

            info = f"eY:{ey_filt:+.1f}px vY:{vy_px:+.0f}px/s th:{theta_deg:+.1f}deg"
            if hit_angle_sat:
                info += " [ANG]"
            elif hit_speed_sat:
                info += " [SPD]"
            cv2.putText(frame, info, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 255, 255), 2)
        elif event == "LOST_RESET":
            cv2.putText(frame, "TARGET LOST", (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)

        # شارات الحالة أعلى اليمين
        if csv_logger.is_logging:
            cv2.circle(frame, (IMG_W - 115, 22), 6, (0, 200, 0), -1)
            cv2.putText(frame, f"CSV {csv_logger.row_count}", (IMG_W - 102, 27),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 200, 0), 2)
        if recorder.is_recording:
            cv2.circle(frame, (IMG_W - 115, 48), 6, (0, 0, 255), -1)
            cv2.putText(frame, "REC", (IMG_W - 102, 53),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 0, 255), 2)

        # شريط القياس والمفاتيح بالأسفل
        motor_txt = "SERVO:ON" if motor_enabled else "SERVO:OFF"
        stats_line = f"{motor_txt} | th:{theta_deg:+.1f}deg | FPS:{fps:.1f} | cap:{cap_ms:.0f}ms yolo:{yolo_ms:.0f}ms"
        cv2.putText(frame, stats_line, (10, IMG_H - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (230, 230, 230), 1)
        cv2.putText(frame, "[c]CSV [r]VID [b]BOTH [s]SERVO [0]CENTER [q]QUIT",
                    (10, IMG_H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (180, 180, 180), 1)

        recorder.write(frame)
        cv2.imshow("Falcon Eye - Tilt Test & CSV Logger", frame)

        # 7. قراءة مفاتيح التحكم
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("c"), ord("C")):
            csv_logger.toggle()
        elif key in (ord("r"), ord("R")):
            recorder.toggle()
        elif key in (ord("b"), ord("B")):
            if csv_logger.is_logging and recorder.is_recording:
                csv_logger.stop()
                recorder.stop()
            else:
                tag = make_timestamp()
                if not csv_logger.is_logging:
                    csv_logger.start(tag)
                if not recorder.is_recording:
                    recorder.start(tag)
        elif key in (ord("s"), ord("S")):
            motor_enabled = not motor_enabled
            print(f"[تحكم] السيرفو: {'مفعّل' if motor_enabled else 'متوقف'}")
        elif key == ord("0"):
            theta_deg = 0.0
            kf = None
            cmd_history.clear()
            last_delayed_w = 0.0
            tilt_err_filt = 0.0
            send_tilt_angle(ser, 0.0)
            print("[تحكم] إعادة التوسيط إلى 0° (المنتصف 90°)")
        elif key in (ord("q"), ord("Q")):
            break
finally:
    if ser is not None:
        ser.close()
    cap.release()
    csv_logger.stop()
    recorder.stop()
    cv2.destroyAllWindows()