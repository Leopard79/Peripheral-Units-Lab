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
    """تنسيق رقمي نظيف: القيم المفقودة تكتب كخلية فارغة (NaN عند التحليل)"""
    return "" if val is None else f"{val:.{digits}f}"


# ==============================================================================
# [قسم معزول 1] مسجّل الفيديو (يدوي فقط عبر 'r' أو 'b')
# ==============================================================================
class VideoRecorder:
    def __init__(self, fps=25.0, prefix="pan_test"):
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
        "cx_px",
        "ex_meas_px",
        "kf_active",
        "lost_frames",
        "ex_pred_px",
        "innov_px",
        "ex_filt_px",
        "vx_px_s",
        "w_delayed_u_deg_s",
        "w_p_deg_s",
        "w_d_deg_s",
        "v_ff_deg_s",
        "w_raw_deg_s",
        "w_pan_cmd_deg_s",
        "w_sent_esp_deg_s",
        "hit_sat",
        "hit_rate_lim",
        "motor_enabled",
        "serial_connected",
        "event",
    ]

    def __init__(self, prefix="pan_test"):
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
        self.sat_count = 0
        self.rate_lim_count = 0
        self.lost_reset_count = 0
        self.fps_list = []
        self.cap_ms_list = []
        self.yolo_ms_list = []
        self.ex_meas_list = []
        self.ex_filt_list = []
        self.max_abs_vx = 0.0
        self.max_abs_w_raw = 0.0
        self.max_box_w = 0.0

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
        cx_px,
        ex_meas_px,
        kf_active,
        lost_frames,
        ex_pred_px,
        innov_px,
        ex_filt_px,
        vx_px_s,
        w_delayed_u_deg_s,
        w_p_deg_s,
        w_d_deg_s,
        v_ff_deg_s,
        w_raw_deg_s,
        w_pan_cmd_deg_s,
        w_sent_esp_deg_s,
        hit_sat,
        hit_rate_lim,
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

        # تحديث الإحصائيات الفورية للطباعة عند الإيقاف
        self.fps_list.append(fps)
        self.cap_ms_list.append(cap_ms)
        self.yolo_ms_list.append(yolo_ms)
        if detected:
            self.det_count += 1
            if ex_meas_px is not None:
                self.ex_meas_list.append(ex_meas_px)
            if box_w_px is not None and box_w_px > self.max_box_w:
                self.max_box_w = box_w_px
        if ex_filt_px is not None:
            self.ex_filt_list.append(ex_filt_px)
        if vx_px_s is not None and abs(vx_px_s) > self.max_abs_vx:
            self.max_abs_vx = abs(vx_px_s)
        if abs(w_raw_deg_s) > self.max_abs_w_raw:
            self.max_abs_w_raw = abs(w_raw_deg_s)
        self.sat_count += hit_sat
        self.rate_lim_count += hit_rate_lim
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
            fmt(cx_px, 2),
            fmt(ex_meas_px, 2),
            kf_active,
            lost_frames,
            fmt(ex_pred_px, 2),
            fmt(innov_px, 2),
            fmt(ex_filt_px, 2),
            fmt(vx_px_s, 2),
            f"{w_delayed_u_deg_s:.2f}",
            f"{w_p_deg_s:.2f}",
            f"{w_d_deg_s:.2f}",
            f"{v_ff_deg_s:.2f}",
            f"{w_raw_deg_s:.2f}",
            f"{w_pan_cmd_deg_s:.2f}",
            f"{w_sent_esp_deg_s:.2f}",
            hit_sat,
            hit_rate_lim,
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
        if self.ex_meas_list:
            rmse_meas = (sum(e * e for e in self.ex_meas_list) / len(self.ex_meas_list)) ** 0.5
            max_meas = max(abs(e) for e in self.ex_meas_list)
            print(f"  الخطأ المقاس |eX|: أقصى {max_meas:.1f} px | RMSE {rmse_meas:.1f} px | أقصى عرض صندوق: {self.max_box_w:.0f} px")
        print(f"  أقصى |vX|: {self.max_abs_vx:.1f} px/s | أقصى |w_raw|: {self.max_abs_w_raw:.1f} deg/s")
        print(f"  تشبّع سرعة: {self.sat_count} إطار | حد تسارع: {self.rate_lim_count} إطار | حالات LOST_RESET: {self.lost_reset_count}\n")


# ==============================================================================
# 1. الإعدادات الأساسية (الكاميرا، النموذج، السيريال)
# ==============================================================================
MODEL_PATH = r"C:\Users\Rami\Desktop\YOLO\runs\detect\FalconEye_Models\drone_v6\weights\best.pt"
CAMERA_INDEX = 1
IMG_W, IMG_H = 640, 480
CONF_THRESHOLD = 0.4
RECORD_FPS = 25.0

ENABLE_SERIAL = True
SERIAL_PORT = "COM10"          # عدّل رقم المنفذ حسب جهازك
BAUD_RATE = 115200

# اتجاه المحرك: غيّره إلى -1 إذا دارت الكاميرا بعكس اتجاه الدرون
PAN_DIR = 1


# ==============================================================================
# 2. معاملات محور Pan المعتمدة من المحاكاة
# ==============================================================================
K_X = 18.73                   # الكسب الأفقي المقاس (px/deg)
CAMERA_DELAY = 0.125          # التأخير الكلي المقاس (s)

# كالمان فلتر لمحور X فقط: [ex_px; vx_drone_px_s]
LEAD_TIME = 0.0               # مُصفّر لمنع التعويض المزدوج مع التغذية الأمامية
R_PAN = 0.68                  # تباين ضجيج السكون المقاس
Q_POS_PAN = 0.5
Q_VEL_PAN = 5.0
MAX_LOST_FRAMES = 10

# متحكم PDF + تغذية أمامية
PAN_KP = 0.22064
PAN_KD = 0.013795
PAN_N = 6.8303
PAN_K_FF = 0.8

# حدود السرعة والتسارع للمحرك (Saturation & Rate Limiter)
MAX_SPEED_DEG_S = 80.0
MAX_ACCEL_DEG_S2 = 120.0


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


def send_pan_speed(ser, w_sent_deg_s):
    if ser is None:
        return
    try:
        ser.write(f"{w_sent_deg_s:.2f}\n".encode("ascii"))
    except Exception as e:
        print(f"[Serial] خطأ في الإرسال: {e}")


def apply_limits(w_raw, w_prev, dt):
    """Saturation ثم Rate Limiter مع إرجاع أعلام التقييد للتحليل"""
    hit_sat = 1 if abs(w_raw) > MAX_SPEED_DEG_S else 0
    w_sat = max(-MAX_SPEED_DEG_S, min(MAX_SPEED_DEG_S, w_raw))

    max_delta = MAX_ACCEL_DEG_S2 * dt
    raw_delta = w_sat - w_prev
    hit_rate_lim = 1 if abs(raw_delta) > max_delta else 0
    delta = max(-max_delta, min(max_delta, raw_delta))

    return w_prev + delta, hit_sat, hit_rate_lim


def pdf_step(err, err_filt_prev, dt):
    """متحكم PD مع مرشّح مشتقة (Parallel PDF) — يرجع حدّي P و D منفصلَين"""
    denom = 1.0 + PAN_N * dt
    p_out = PAN_KP * err
    d_out = PAN_KD * PAN_N * (err - err_filt_prev) / denom
    alpha = (PAN_N * dt) / denom
    err_filt_new = err_filt_prev + alpha * (err - err_filt_prev)
    return p_out, d_out, err_filt_new


def init_kalman_pan(ex_meas):
    kf = KalmanFilter(dim_x=2, dim_z=1)
    kf.x = np.array([[ex_meas],
                     [0.0]])
    kf.H = np.array([[1.0, 0.0]])
    kf.P = np.diag([100.0, 100.0])
    kf.Q = np.diag([Q_POS_PAN, Q_VEL_PAN])
    kf.R = np.array([[R_PAN]])
    return kf


def get_delayed_cmd(cmd_history, now, last_delayed_w):
    """إرجاع سرعة الكاميرا المرسلة قبل CAMERA_DELAY لمطابقة توقيت الصورة"""
    while cmd_history and (now - cmd_history[0][0]) >= CAMERA_DELAY:
        _, last_delayed_w = cmd_history.popleft()
    return last_delayed_w


# ==============================================================================
# 4. الحلقة الرئيسية (اختبار محور X مع تسجيل CSV يدوي)
# ==============================================================================
model = YOLO(MODEL_PATH)
cap = cv2.VideoCapture(CAMERA_INDEX)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, IMG_W)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, IMG_H)

ser = open_serial()
recorder = VideoRecorder(fps=RECORD_FPS)
csv_logger = CSVLogger()

print("=================================================================")
print("اختبار محور Pan فقط | التسجيل CSV مطفأ افتراضياً")
print("  'c' : بدء/إيقاف تسجيل CSV فقط")
print("  'r' : بدء/إيقاف تسجيل الفيديو فقط")
print("  'b' : بدء/إيقاف CSV + الفيديو معاً بنفس الطابع الزمني")
print("  's' : إيقاف/تفعيل محرك الستيبر")
print("  'q' : خروج آمن")
print(f"مسار حفظ الملفات: {OUTPUT_DIR}")
print("=================================================================")

kf = None
lost_frames = 0
motor_enabled = True

pan_err_filt = 0.0
prev_w_pan = 0.0

cmd_history = deque()
last_delayed_w = 0.0
prev_time = time.perf_counter()

try:
    while True:
        # 1. التقاط الإطار وقياس زمن الكاميرا منفرداً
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

        # 2. كشف YOLO وقياس زمنه بدقة
        t_y0 = time.perf_counter()
        results = model(frame, conf=CONF_THRESHOLD, verbose=False)[0]
        yolo_ms = (time.perf_counter() - t_y0) * 1000.0
        yolo_infer_ms = results.speed.get("inference") if isinstance(results.speed, dict) else None

        detected = 0
        conf = None
        box_w = None
        box_h = None
        cx = cy = None
        ex_meas = None

        if len(results.boxes) > 0:
            best_box = max(results.boxes, key=lambda b: float(b.conf[0]))
            x1, y1, x2, y2 = best_box.xyxy[0].tolist()
            conf = float(best_box.conf[0])
            box_w = x2 - x1
            box_h = y2 - y1
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0
            ex_meas = cx - (IMG_W / 2.0)
            detected = 1
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), (255, 140, 0), 2)

        # خط منتصف محور X
        cv2.line(frame, (IMG_W // 2, 0), (IMG_W // 2, IMG_H), (0, 255, 0), 1)

        # تهيئة متغيرات الإطار للتسجيل
        kf_active = 0
        ex_pred_before = None
        innov_px = None
        ex_filt = None
        vx_px = None
        w_delayed_u = 0.0
        w_p = 0.0
        w_d = 0.0
        v_ff = 0.0
        w_raw = 0.0
        w_pan_cmd = 0.0
        hit_sat = 0
        hit_rate_lim = 0
        event = "IDLE"

        # 3. منطق كالمان والمتحكم
        if kf is None:
            if ex_meas is not None:
                kf = init_kalman_pan(ex_meas)
                pan_err_filt = ex_meas
                prev_w_pan = 0.0
                lost_frames = 0
                kf_active = 1
                ex_filt = ex_meas
                vx_px = 0.0
                event = "INIT"
        else:
            last_delayed_w = get_delayed_cmd(cmd_history, t_after_cap, last_delayed_w)
            w_delayed_u = last_delayed_w

            kf.F = np.array([[1.0, dt],
                             [0.0, 1.0]])
            kf.B = np.array([[-K_X * dt],
                             [0.0]])
            kf.predict(u=np.array([[w_delayed_u]]))
            ex_pred_before = float(kf.x[0, 0])

            if ex_meas is not None:
                innov_px = ex_meas - ex_pred_before
                kf.update(np.array([[ex_meas]]))
                lost_frames = 0
            else:
                lost_frames += 1

            if lost_frames <= MAX_LOST_FRAMES:
                kf_active = 1
                ex_filt = float(kf.x[0, 0])
                vx_px = float(kf.x[1, 0])
                ex_cmd = ex_filt + vx_px * LEAD_TIME

                if motor_enabled:
                    w_p, w_d, pan_err_filt = pdf_step(ex_cmd, pan_err_filt, dt)
                    v_ff = PAN_K_FF * (vx_px / K_X)
                    w_raw = w_p + w_d + v_ff
                    w_pan_cmd, hit_sat, hit_rate_lim = apply_limits(w_raw, prev_w_pan, dt)
                    prev_w_pan = w_pan_cmd
                    event = "TRACK" if ex_meas is not None else "COAST"
                else:
                    # منع قفزة المشتقة (D-kick) عند إعادة التفعيل بزر 's'
                    pan_err_filt = ex_cmd
                    prev_w_pan = 0.0
                    event = "PAUSED"
            else:
                kf = None
                cmd_history.clear()
                last_delayed_w = 0.0
                prev_w_pan = 0.0
                pan_err_filt = 0.0
                event = "LOST_RESET"

        # 4. حفظ السرعة الفعلية في سجل التأخير وإرسالها للـ ESP32
        if kf is not None:
            cmd_history.append((t_after_cap, w_pan_cmd))

        w_sent_esp = w_pan_cmd * PAN_DIR
        send_pan_speed(ser, w_sent_esp)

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
            cx_px=cx,
            ex_meas_px=ex_meas,
            kf_active=kf_active,
            lost_frames=lost_frames,
            ex_pred_px=ex_pred_before,
            innov_px=innov_px,
            ex_filt_px=ex_filt,
            vx_px_s=vx_px,
            w_delayed_u_deg_s=w_delayed_u,
            w_p_deg_s=w_p,
            w_d_deg_s=w_d,
            v_ff_deg_s=v_ff,
            w_raw_deg_s=w_raw,
            w_pan_cmd_deg_s=w_pan_cmd,
            w_sent_esp_deg_s=w_sent_esp,
            hit_sat=hit_sat,
            hit_rate_lim=hit_rate_lim,
            motor_enabled=1 if motor_enabled else 0,
            serial_connected=1 if ser is not None else 0,
            event=event,
        )

        # 6. الرسم على الشاشة (مع مؤشرات التسجيل والزمن)
        if kf_active and ex_filt is not None and vx_px is not None:
            y_draw = int(cy) if cy is not None else IMG_H // 2
            if cx is not None:
                cv2.circle(frame, (int(cx), y_draw), 5, (255, 140, 0), -1)
            est_x = int(ex_filt + IMG_W / 2.0)
            cv2.circle(frame, (est_x, y_draw), 10, (0, 0, 255), 2)

            info = f"eX:{ex_filt:+.1f}px vX:{vx_px:+.0f}px/s w:{w_pan_cmd:+.1f}deg/s"
            if hit_sat:
                info += " [SAT]"
            elif hit_rate_lim:
                info += " [ACC]"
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
        motor_txt = "MOTOR:ON" if motor_enabled else "MOTOR:OFF"
        stats_line = f"{motor_txt} | FPS:{fps:.1f} | cap:{cap_ms:.0f}ms yolo:{yolo_ms:.0f}ms"
        cv2.putText(frame, stats_line, (10, IMG_H - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1)
        cv2.putText(frame, "[c]CSV  [r]VID  [b]BOTH  [s]MOTOR  [q]QUIT",
                    (10, IMG_H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180, 180, 180), 1)

        recorder.write(frame)
        cv2.imshow("Falcon Eye - Pan Test & CSV Logger", frame)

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
            print(f"[تحكم] المحرك: {'مفعّل' if motor_enabled else 'متوقف'}")
        elif key in (ord("q"), ord("Q")):
            break
finally:
    send_pan_speed(ser, 0.0)
    if ser is not None:
        ser.close()
    cap.release()
    csv_logger.stop()
    recorder.stop()
    cv2.destroyAllWindows()