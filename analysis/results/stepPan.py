import time
import csv
from collections import deque
import cv2
import serial
import numpy as np
import matplotlib.pyplot as plt
from ultralytics import YOLO

# ================= الإعدادات =================
SERIAL_PORT    = "COM10"           # عدّل رقم المنفذ الخاص بالـ ESP32
BAUD_RATE      = 115200
MODEL_PATH     = r"C:\Users\Rami\Desktop\YOLO\runs\detect\FalconEye_Models\drone_v6\weights\best.pt"    # مسار ملف وزن YOLO الخاص بكم
CAM_INDEX      = 1                # 0 للكاميرا المدمجة، 1 لكاميرا الـ USB
STEP_DEG       = 10.0             # يجب أن يطابق STEP_DEG في كود الـ ESP32
RECORD_SEC     = 2.2              # مدة التسجيل بعد ضغط 'm'
MOVE_THRESH_PX = 4.0              # أقل إزاحة لاعتبار الحركة بدأت (لتجاهل ضجيج YOLO)
# =============================================

# فتح الكاميرا عبر DirectShow للتحكم اليدوي الحقيقي بالـ Exposure على ويندوز
cap = cv2.VideoCapture(CAM_INDEX, cv2.CAP_DSHOW)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 30)

# إيقاف التعريض التلقائي (0.25 هو رمز الوضع اليدوي في DirectShow)
cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
exposure_val = -5  # قيمة ابتدائية مسائية؛ القيم السالبة الأصغر (-7, -8) أسرع فريمات وأغمق
cap.set(cv2.CAP_PROP_EXPOSURE, exposure_val)

ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.01)
time.sleep(1.5)  # انتظار استقرار الـ ESP32 بعد فتح السيريال

model = YOLO(MODEL_PATH)

# متغيرات التتبع والتسجيل
fps_times = deque(maxlen=20)
baseline_buf = deque(maxlen=15)

recording = False
t0 = 0.0
baseline_x = None
records = []  # (t_sec, cx, cy)
test_label = ""


def analyze_and_plot(records_list, x_base, label):
    if len(records_list) < 10:
        print("[ERR] عدد الإطارات المسجلة قليل جداً للتحليل.")
        return

    times = np.array([r[0] for r in records_list])
    xs    = np.array([r[1] for r in records_list])
    dx    = np.abs(xs - x_base)

    # 1. حساب زمن التأخير الميت Td: أول إطار من إطارين متتاليين يتجاوزان العتبة
    td_sec = None
    td_idx = None
    for i in range(len(dx) - 1):
        if dx[i] >= MOVE_THRESH_PX and dx[i + 1] >= MOVE_THRESH_PX:
            td_sec = times[i]
            td_idx = i
            break

    # 2. حساب الموقع النهائي المستقر (متوسط آخر 8 إطارات) والكسب
    x_final = float(np.mean(xs[-8:]))
    total_shift_px = abs(x_final - x_base)
    gain_px_per_deg = total_shift_px / STEP_DEG

    # 3. حساب زمن الصعود التقريبي (من 10% إلى 90% من الحركة)
    t_10, t_90 = None, None
    if total_shift_px > 20:
        for i in range(len(dx)):
            if t_10 is None and dx[i] >= 0.10 * total_shift_px:
                t_10 = times[i]
            if t_90 is None and dx[i] >= 0.90 * total_shift_px:
                t_90 = times[i]
    rise_time_ms = (t_90 - t_10) * 1000.0 if (t_10 is not None and t_90 is not None) else None

    # حفظ البيانات في CSV لاستخدامها في MATLAB لاحقاً
    csv_name = f"step_response_{label}.csv"
    with open(csv_name, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["time_sec", "cx_px", "cy_px", "delta_x_px"])
        for t_s, cx_v, cy_v in records_list:
            writer.writerow([f"{t_s:.5f}", f"{cx_v:.2f}", f"{cy_v:.2f}", f"{cx_v - x_base:.2f}"])

    print("\n" + "=" * 50)
    print(f"نتائج تجربة الخطوة ({label}) لزاوية {STEP_DEG}°:")
    print(f"  الموقع الابتدائي (x_base) : {x_base:.1f} px")
    print(f"  الموقع النهائي  (x_final) : {x_final:.1f} px")
    print(f"  الإزاحة الكلية            : {total_shift_px:.1f} px")
    print(f"  الكسب الحقيقي (Gain)      : {gain_px_per_deg:.2f} px/deg")
    if td_sec is not None:
        print(f"  التأخير الكلي (Td)        : {td_sec * 1000:.1f} ms")
    else:
        print("  التأخير الكلي (Td)        : لم تُرصد حركة واضحة!")
    if rise_time_ms is not None:
        print(f"  زمن الصعود (10%-90% Tr)   : {rise_time_ms:.1f} ms")
    print(f"  ملف MATLAB المحفوظ        : {csv_name}")
    print("=" * 50 + "\n")

    # رسم استجابة الخطوة
    plt.figure(figsize=(9, 4.5))
    plt.plot(times * 1000, xs, "b-o", markersize=4, label="Drone Center X (px)")
    plt.axhline(x_base, color="gray", linestyle="--", label=f"Baseline ({x_base:.1f} px)")
    plt.axhline(x_final, color="green", linestyle="--", label=f"Final ({x_final:.1f} px)")
    if td_sec is not None:
        plt.axvline(td_sec * 1000, color="red", linestyle=":", linewidth=2,
                    label=f"Dead Time Td = {td_sec*1000:.1f} ms")
    plt.title(f"Step Response ({label}) | Gain = {gain_px_per_deg:.2f} px/deg")
    plt.xlabel("Time since 'M' sent (ms)")
    plt.ylabel("Target X Position (pixels)")
    plt.grid(True, alpha=0.4)
    plt.legend()
    plt.tight_layout()
    plt.show()


print("\n--- مفاتيح التحكم داخل نافذة الكاميرا ---")
print("  [ / ]  : تقليل / زيادة التعريض (Exposure) حتى يصل الـ FPS إلى ~30")
print("  m      : إرسال 'M' للتحرك +10° وبدء قياس Td والكسب")
print("  b      : إرسال 'B' للعودة إلى 0° (يمكنك قياس رحلة العودة أيضاً)")
print("  q      : خروج")
print("-----------------------------------------\n")

while True:
    ret, frame = cap.read()
    if not ret:
        print("[ERR] فشل قراءة الكاميرا.")
        break

    # استدلال YOLO (إيقاف الطباعة المستمرة حتى لا تبطئ الحلقة)
    results = model(frame, verbose=False)
    t_now = time.perf_counter()

    # حساب الـ FPS الفعلي مع YOLO
    fps_times.append(t_now)
    fps = (len(fps_times) - 1) / (fps_times[-1] - fps_times[0]) if len(fps_times) > 1 else 0.0

    # استخراج أعلى كشف ثقة (الدرون)
    cx, cy = None, None
    best_conf = 0.0
    for box in results[0].boxes:
        conf = float(box.conf[0])
        if conf > best_conf:
            best_conf = conf
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0

    if cx is not None:
        cv2.circle(frame, (int(cx), int(cy)), 6, (0, 255, 0), -1)
        if not recording:
            baseline_buf.append(cx)
        else:
            records.append((t_now - t0, cx, cy))

    # التحقق من انتهاء مدة التسجيل
    if recording and (t_now - t0 >= RECORD_SEC):
        recording = False
        analyze_and_plot(records, baseline_x, test_label)

    # عرض المعلومات على الشاشة
    status_txt = "RECORDING..." if recording else "READY (Press 'm' to Step)"
    color = (0, 0, 255) if recording else (0, 255, 0)
    cv2.putText(frame, f"FPS: {fps:.1f} | Exp: {exposure_val}", (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
    cv2.putText(frame, f"Drone X: {cx:.1f}" if cx is not None else "Drone: NOT FOUND",
                (10, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    cv2.putText(frame, status_txt, (10, 88),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

    cv2.imshow("Falcon Eye - Step Test", frame)
    key = cv2.waitKey(1) & 0xFF

    if key == ord("q"):
        break
    elif key == ord("["):  # تعريض أقل = شتر أسرع = FPS أعلى
        exposure_val = max(-13, exposure_val - 1)
        cap.set(cv2.CAP_PROP_EXPOSURE, exposure_val)
    elif key == ord("]"):  # تعريض أكثر = إضاءة أعلى
        exposure_val = min(-1, exposure_val + 1)
        cap.set(cv2.CAP_PROP_EXPOSURE, exposure_val)
    elif key in (ord("m"), ord("b")) and not recording:
        if len(baseline_buf) < 5:
            print("[WARN] انتظر حتى يرصد YOLO الدرون بشكل مستقر أولاً.")
            continue
        baseline_x = float(np.mean(baseline_buf))
        records = []
        cmd_byte = b"M" if key == ord("m") else b"B"
        test_label = "plus10" if key == ord("m") else "return0"

        # تسجيل اللحظة t0 مباشرة قبل الإرسال الفعلي
        t0 = time.perf_counter()
        ser.write(cmd_byte)
        ser.flush()
        recording = True
        print(f"[SENT] أُرسل الأمر '{cmd_byte.decode()}' عند x_base={baseline_x:.1f} px...")

cap.release()
ser.close()
cv2.destroyAllWindows()