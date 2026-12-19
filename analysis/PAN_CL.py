import time
from collections import deque
from datetime import datetime
import cv2
import numpy as np
import serial
from filterpy.kalman import KalmanFilter
from ultralytics import YOLO


# ==============================================================================
# [قسم معزول] أداة تسجيل الفيديو
# ==============================================================================
class VideoRecorder:
    def __init__(self, fps=25.0, prefix="falconeye_pan_test"):
        self.fps = fps
        self.prefix = prefix
        self.writer = None
        self.is_recording = False
        self.filename = ""

    def toggle(self):
        if not self.is_recording:
            self.filename = f"{self.prefix}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.mp4"
            self.is_recording = True
            print(f"[تسجيل] بدأ الحفظ في: {self.filename}")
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
        cv2.circle(frame, (frame.shape[1] - 75, 25), 7, (0, 0, 255), -1)
        cv2.putText(frame, "REC", (frame.shape[1] - 60, 32),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

    def stop(self):
        if self.writer is not None:
            self.writer.release()
            self.writer = None
            print(f"[تسجيل] تم إيقاف وحفظ الملف: {self.filename}")
        self.is_recording = False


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
PAN_K_FF = 0.8                # يمكنك تجربتها بين 0.7 و 1.0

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


def send_pan_speed(ser, w_pan_deg_s):
    if ser is None:
        return
    try:
        ser.write(f"{w_pan_deg_s * PAN_DIR:.2f}\n".encode("ascii"))
    except Exception as e:
        print(f"[Serial] خطأ في الإرسال: {e}")


def apply_limits(w_raw, w_prev, dt):
    """Saturation ثم Rate Limiter مطابق لمخطط Simulink"""
    w_sat = max(-MAX_SPEED_DEG_S, min(MAX_SPEED_DEG_S, w_raw))
    max_delta = MAX_ACCEL_DEG_S2 * dt
    delta = max(-max_delta, min(max_delta, w_sat - w_prev))
    return w_prev + delta


def pdf_step(err, err_filt_prev, dt):
    """متحكم PD مع مرشّح مشتقة (Parallel PDF) ثابت مع dt المتغيّر"""
    denom = 1.0 + PAN_N * dt
    d_out = PAN_KD * PAN_N * (err - err_filt_prev) / denom
    alpha = (PAN_N * dt) / denom
    err_filt_new = err_filt_prev + alpha * (err - err_filt_prev)
    return PAN_KP * err + d_out, err_filt_new


def init_kalman_pan(ex_meas):
    """تهيئة كالمان أحادي المحور بأبعاد مصفوفات صريحة (2x1)"""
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
# 4. الحلقة الرئيسية (اختبار محور X فقط)
# ==============================================================================
model = YOLO(MODEL_PATH)
cap = cv2.VideoCapture(CAMERA_INDEX)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, IMG_W)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, IMG_H)

ser = open_serial()
recorder = VideoRecorder(fps=RECORD_FPS)
print("اختبار محور Pan فقط | 's' إيقاف/تفعيل المحرك | 'r' تسجيل | 'q' خروج")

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
        ret, frame = cap.read()
        if not ret:
            break

        now = time.perf_counter()
        dt = min(max(now - prev_time, 1e-4), 0.2)
        prev_time = now
        fps = 1.0 / dt

        # 1. كشف YOLO وحساب الخطأ الأفقي ex فقط (يمين = +، يسار = -)
        results = model(frame, conf=CONF_THRESHOLD, verbose=False)[0]
        ex_meas = None
        cx = cy = None
        if len(results.boxes) > 0:
            best_box = max(results.boxes, key=lambda b: float(b.conf[0]))
            x1, y1, x2, y2 = map(int, best_box.xyxy[0])
            cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            ex_meas = cx - (IMG_W / 2.0)
            cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 140, 0), 2)

        # رسم خط منتصف محور X
        cv2.line(frame, (IMG_W // 2, 0), (IMG_W // 2, IMG_H), (0, 255, 0), 1)

        w_pan_cmd = 0.0

        # 2. تهيئة كالمان عند أول كشف
        if kf is None:
            if ex_meas is not None:
                kf = init_kalman_pan(ex_meas)
                pan_err_filt = ex_meas
                prev_w_pan = 0.0
                lost_frames = 0
        else:
            # 3. Predict مع طرح حركة الكاميرا المؤخرة عبر B * u
            last_delayed_w = get_delayed_cmd(cmd_history, now, last_delayed_w)

            kf.F = np.array([[1.0, dt],
                             [0.0, 1.0]])
            kf.B = np.array([[-K_X * dt],
                             [0.0]])
            u = np.array([[last_delayed_w]])
            kf.predict(u=u)

            # 4. Update بالقياس الأفقي
            if ex_meas is not None:
                kf.update(np.array([[ex_meas]]))
                lost_frames = 0
            else:
                lost_frames += 1

            # 5. حساب أمر السرعة (PD + Feedforward)
            if lost_frames <= MAX_LOST_FRAMES:
                ex_filt = float(kf.x[0, 0])
                vx_px = float(kf.x[1, 0])
                ex_cmd = ex_filt + vx_px * LEAD_TIME

                if motor_enabled:
                    w_pd, pan_err_filt = pdf_step(ex_cmd, pan_err_filt, dt)
                    v_ff = PAN_K_FF * (vx_px / K_X)
                    w_pan_cmd = apply_limits(w_pd + v_ff, prev_w_pan, dt)
                    prev_w_pan = w_pan_cmd
                else:
                    w_pan_cmd = 0.0
                    prev_w_pan = 0.0

                # رسم الموقع الخام (برتقالي) والمفلتر على محور X (أحمر)
                y_draw = int(cy) if cy is not None else IMG_H // 2
                if cx is not None:
                    cv2.circle(frame, (int(cx), y_draw), 5, (255, 140, 0), -1)
                est_x = int(ex_filt + IMG_W / 2.0)
                cv2.circle(frame, (est_x, y_draw), 10, (0, 0, 255), 2)

                info = f"eX: {ex_filt:+.1f}px | vX: {vx_px:+.1f}px/s | w_pan: {w_pan_cmd:+.1f} deg/s"
                cv2.putText(frame, info, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 255, 255), 2)
            else:
                kf = None
                cmd_history.clear()
                last_delayed_w = 0.0
                prev_w_pan = 0.0
                cv2.putText(frame, "TARGET LOST", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        # حفظ السرعة المطبّقة للمستقبل وإرسالها للـ ESP32
        if kf is not None:
            cmd_history.append((now, w_pan_cmd))
        send_pan_speed(ser, w_pan_cmd)

        status_txt = "MOTOR: ON" if motor_enabled else "MOTOR: PAUSED"
        cv2.putText(frame, f"{status_txt} | FPS: {fps:.1f} | dt: {dt*1000:.0f}ms",
                    (10, IMG_H - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)

        recorder.write(frame)
        cv2.imshow("Falcon Eye - Pan (X-Axis Only)", frame)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord('r'), ord('R')):
            recorder.toggle()
        elif key in (ord('s'), ord('S')):
            motor_enabled = not motor_enabled
            print(f"[تحكم] المحرك: {'مفعّل' if motor_enabled else 'متوقف'}")
        elif key in (ord('q'), ord('Q')):
            break
finally:
    send_pan_speed(ser, 0.0)
    if ser is not None:
        ser.close()
    cap.release()
    recorder.stop()
    cv2.destroyAllWindows()