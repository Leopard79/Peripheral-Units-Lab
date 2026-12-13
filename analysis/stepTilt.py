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
RECORD_SEC     = 1.2              # مدة التسجيل (السيرفو سريع، 1.2 ثانية كافية)
MOVE_THRESH_PX = 3.5              # أقل إزاحة عمودية لاعتبار الحركة بدأت
# =============================================

cap = cv2.VideoCapture(CAM_INDEX, cv2.CAP_DSHOW)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 30)

cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
exposure_val = -6
cap.set(cv2.CAP_PROP_EXPOSURE, exposure_val)

ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.01)
time.sleep(1.5)

model = YOLO(MODEL_PATH)

fps_times = deque(maxlen=20)
baseline_y_buf = deque(maxlen=15)

recording = False
t0 = 0.0
baseline_y = None
current_step_deg = 0.0
test_label = ""
records = []  # (t_sec, cx, cy)


def analyze_and_plot(records_list, y_base, step_deg, label):
    if len(records_list) < 8:
        print("[ERR] عدد الإطارات المسجلة قليل جداً.")
        return

    times = np.array([r[0] for r in records_list])
    ys    = np.array([r[2] for r in records_list])
    dy    = np.abs(ys - y_base)

    # 1. زمن التأخير الصافي Td
    td_sec = None
    for i in range(len(dy) - 1):
        if dy[i] >= MOVE_THRESH_PX and dy[i + 1] >= MOVE_THRESH_PX:
            td_sec = times[i]
            break

    # 2. الإزاحة النهائية المستقرة (متوسط آخر 10 إطارات) والكسب العمودي
    y_final = float(np.mean(ys[-10:]))
    total_shift_px = abs(y_final - y_base)
    step_mag = abs(step_deg)
    gain_y = (total_shift_px / step_mag) if step_mag > 0 else 0.0

    # 3. الثابت الزمني tau (63.2% من الإزاحة بعد Td) وزمن الصعود (10%-90%)
    tau_ms, rise_ms = None, None
    if total_shift_px >= 5.0:
        t_63 = np.interp(0.632 * total_shift_px, dy, times)
        t_10 = np.interp(0.100 * total_shift_px, dy, times)
        t_90 = np.interp(0.900 * total_shift_px, dy, times)
        rise_ms = (t_90 - t_10) * 1000.0
        if td_sec is not None and t_63 > td_sec:
            tau_ms = (t_63 - td_sec) * 1000.0

    # 4. تجاوز الحد (Overshoot) والضجيج المستقر
    max_dy = float(np.max(dy))
    overshoot_pct = max(0.0, (max_dy - total_shift_px) / total_shift_px * 100.0) if total_shift_px >= 5.0 else 0.0
    std_y = float(np.std(ys[-10:], ddof=1))

    csv_name = f"tilt_step_{label}.csv"
    with open(csv_name, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["time_sec", "cx_px", "cy_px", "delta_y_px"])
        for t_s, cx_v, cy_v in records_list:
            writer.writerow([f"{t_s:.5f}", f"{cx_v:.2f}", f"{cy_v:.2f}", f"{cy_v - y_base:.2f}"])

    print("\n" + "=" * 52)
    print(f"نتائج تجربة السيرفو ({label}) | الأمر المرسل: S {step_deg}")
    print(f"  الموقع الابتدائي (y_base)  : {y_base:.1f} px")
    print(f"  الموقع النهائي  (y_final)  : {y_final:.1f} px")
    print(f"  الإزاحة العمودية الكلية    : {total_shift_px:.1f} px")
    if total_shift_px < 4.0:
        print("  النتيجة                    : [DEADBAND] لم يستجب السيرفو لهذه الخطوة!")
    else:
        print(f"  الكسب العمودي (Ky)         : {gain_y:.2f} px/deg (VFOV ≈ {480.0/gain_y:.1f}°)")
        if td_sec is not None:
            print(f"  التأخير الصافي (Td_pure)   : {td_sec * 1000:.1f} ms")
        if tau_ms is not None:
            print(f"  الثابت الزمني (tau 63.2%)  : {tau_ms:.1f} ms")
        if rise_ms is not None:
            print(f"  زمن الصعود (10%-90% Tr)    : {rise_ms:.1f} ms")
        print(f"  تجاوز الحد (Overshoot)     : {overshoot_pct:.1f}%")
    print(f"  ضجيج YOLO العمودي (std_y)  : {std_y:.2f} px (Ry = {std_y**2:.2f} px²)")
    print(f"  ملف CSV المحفوظ            : {csv_name}")
    print("=" * 52 + "\n")

    plt.figure(figsize=(8.5, 4.2))
    plt.plot(times * 1000, ys, "b-o", markersize=4, label="Drone Center Y (px)")
    plt.axhline(y_base, color="gray", linestyle="--", label=f"Baseline ({y_base:.1f} px)")
    plt.axhline(y_final, color="green", linestyle="--", label=f"Final ({y_final:.1f} px)")
    if td_sec is not None:
        plt.axvline(td_sec * 1000, color="red", linestyle=":", linewidth=2,
                    label=f"Pure Delay Td = {td_sec*1000:.1f} ms")
    plt.title(f"Tilt Step Response ({label}) | Shift = {total_shift_px:.1f} px")
    plt.xlabel("Time since command sent (ms)")
    plt.ylabel("Target Y Position (pixels)")
    plt.grid(True, alpha=0.4)
    plt.legend()
    plt.tight_layout()
    plt.show()


def trigger_step(target_deg, delta_deg_for_calc, label):
    global recording, t0, baseline_y, current_step_deg, test_label, records
    if len(baseline_y_buf) < 5:
        print("[WARN] انتظر ثانية حتى يستقر رصد YOLO للهدف.")
        return
    baseline_y = float(np.mean(baseline_y_buf))
    current_step_deg = delta_deg_for_calc
    test_label = label
    records = []

    cmd_str = f"S {target_deg}\n".encode()
    t0 = time.perf_counter()
    ser.write(cmd_str)
    ser.flush()
    recording = True
    print(f"[SENT] {cmd_str.decode().strip()} | y_base={baseline_y:.1f} px")


print("\n--- مفاتيح الاختبار داخل نافذة الكاميرا ---")
print("  [ / ] : ضبط التعريض للوصول إلى ~30 FPS")
print("  m     : يرسل 'S 10'  (خطوة +10° لقياس الكسب والتأخير الصافي)")
print("  b     : يرسل 'S 0'   (العودة إلى 0°)")
print("  2     : يرسل 'S 2'   (خطوة 2° لاختبار الاستجابة الصغيرة)")
print("  1     : يرسل 'S 1'   (خطوة 1° لاختبار الـ Deadband)")
print("  5     : يرسل 'S 0.5' (خطوة 0.5° لاختبار الـ Deadband)")
print("  c     : تصفير فوري 'S 0' بدون تسجيل (لإعادة التهيئة بين الخطوات الصغيرة)")
print("  q     : خروج")
print("-------------------------------------------\n")

while True:
    ret, frame = cap.read()
    if not ret:
        break

    results = model(frame, verbose=False)
    t_now = time.perf_counter()

    fps_times.append(t_now)
    fps = (len(fps_times) - 1) / (fps_times[-1] - fps_times[0]) if len(fps_times) > 1 else 0.0

    cx, cy = None, None
    best_conf = 0.0
    for box in results[0].boxes:
        conf = float(box.conf[0])
        if conf > best_conf:
            best_conf = conf
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0

    if cy is not None:
        cv2.circle(frame, (int(cx), int(cy)), 6, (0, 255, 0), -1)
        if not recording:
            baseline_y_buf.append(cy)
        else:
            records.append((t_now - t0, cx, cy))

    if recording and (t_now - t0 >= RECORD_SEC):
        recording = False
        analyze_and_plot(records, baseline_y, current_step_deg, test_label)

    status_txt = "RECORDING..." if recording else "READY (m:+10 | b:0 | 2 | 1 | 5:0.5)"
    cv2.putText(frame, f"FPS: {fps:.1f} | Exp: {exposure_val}", (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 0), 2)
    cv2.putText(frame, f"Drone Y: {cy:.1f}" if cy is not None else "Drone: NOT FOUND",
                (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
    cv2.putText(frame, status_txt, (10, 84),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255) if recording else (0, 255, 0), 2)

    cv2.imshow("Falcon Eye - Tilt Step Test", frame)
    key = cv2.waitKey(1) & 0xFF

    if key == ord("q"):
        break
    elif key == ord("["):
        exposure_val = max(-13, exposure_val - 1)
        cap.set(cv2.CAP_PROP_EXPOSURE, exposure_val)
    elif key == ord("]"):
        exposure_val = min(-1, exposure_val + 1)
        cap.set(cv2.CAP_PROP_EXPOSURE, exposure_val)
    elif key == ord("c") and not recording:
        ser.write(b"S 0\n")
        ser.flush()
        print("[RESET] أُرسل 'S 0' للعودة إلى المنتصف.")
    elif not recording:
        if key == ord("m"):
            trigger_step(10.0, 10.0, "plus10")
        elif key == ord("b"):
            trigger_step(0.0, 10.0, "return0")
        elif key == ord("2"):
            trigger_step(2.0, 2.0, "step2deg")
        elif key == ord("1"):
            trigger_step(1.0, 1.0, "step1deg")
        elif key == ord("5"):
            trigger_step(0.5, 0.5, "step0_5deg")

cap.release()
ser.close()
cv2.destroyAllWindows()