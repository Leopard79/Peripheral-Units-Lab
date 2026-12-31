import os
import sys
import time
from datetime import datetime
import serial
from serial.tools import list_ports


# ==============================================================================
# الإعدادات الأساسية
# ==============================================================================
DEFAULT_PORT = "COM10"      # عدّله لمنفذ ESP32، أو اتركه فاضياً للاختيار التفاعلي
BAUD_RATE    = 115200

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
RUN_TAG    = datetime.now().strftime("%Y%m%d_%H%M%S")
OUT_DIR    = os.path.join(SCRIPT_DIR, "stabilizer_id_results", f"run_{RUN_TAG}")
os.makedirs(OUT_DIR, exist_ok=True)
LOG_PATH   = os.path.join(OUT_DIR, "session_log.txt")


def log_print(msg):
    print(msg)
    with open(LOG_PATH, "a", encoding="utf-8") as f:
        f.write(msg + "\n")


def choose_port():
    ports = list(list_ports.comports())
    if DEFAULT_PORT and any(p.device.upper() == DEFAULT_PORT.upper() for p in ports):
        return DEFAULT_PORT

    print("\nAvailable ports:")
    if not ports:
        print("  No COM ports found! Check that the ESP32 USB cable is connected.")
    else:
        for idx, p in enumerate(ports, 1):
            print(f"  [{idx}] {p.device} - {p.description}")

    choice = input(f"Enter the port number or name (e.g. COM10) [default: {DEFAULT_PORT}]: ").strip()
    if not choice:
        return DEFAULT_PORT
    if choice.isdigit() and 1 <= int(choice) <= len(ports):
        return ports[int(choice) - 1].device
    return choice


def wait_for_ready(ser, timeout_s=12.0):
    log_print("[PC] Waiting for ESP32 readiness and MPU-6050 calibration (keep the platform completely still)...")
    t0 = time.monotonic()
    ping_sent = False

    while time.monotonic() - t0 < timeout_s:
        raw = ser.readline()
        if not raw:
            if not ping_sent and (time.monotonic() - t0) > 3.5:
                ser.write(b"PING\n")
                ser.flush()
                ping_sent = True
            continue

        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            continue

        if line == "@READY" or line.startswith("@PONG"):
            log_print(f"[ESP32] Ready to receive ({line})")
            return True
        elif line.startswith("@LOG "):
            log_print(line[5:])
        elif line.startswith("@ERR "):
            log_print(f"[ESP32 error] {line[5:]}")
            return False
        else:
            log_print(f"[ESP32] {line}")

    log_print("[PC] Timed out waiting for a response from the ESP32! Check the port and close the Serial Monitor.")
    return False


def send_and_capture(ser, cmd, timeout_s=150.0):
    log_print(f"\n>>> إرسال الأمر: {cmd}")
    ser.reset_input_buffer()
    ser.write(f"{cmd}\n".encode("ascii"))
    ser.flush()

    csv_file = None
    csv_path = ""
    csv_rows = 0

    summary_lines = []
    summary_axis = ""
    in_summary = False

    t_last_activity = time.monotonic()

    try:
        while True:
            if time.monotonic() - t_last_activity > timeout_s:
                log_print(f"[PC] Timed out ({timeout_s:.0f} s) before command completed: {cmd}")
                return False

            raw = ser.readline()
            if not raw:
                continue

            t_last_activity = time.monotonic()
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue

            # 1) رسائل الحالة الحية (تُعرض على الشاشة ولا تدخل ملفات CSV)
            if line.startswith("@LOG "):
                log_print(line[5:])
                continue

            # 2) بدء ملف CSV جديد
            if line.startswith("@CSV_START "):
                parts = line.split()
                test_name = parts[1] if len(parts) > 1 else "data"
                axis_name = parts[2] if len(parts) > 2 else "axis"
                csv_path = os.path.join(OUT_DIR, f"{axis_name}_{test_name}.csv")
                csv_file = open(csv_path, "w", newline="", encoding="utf-8")
                csv_rows = 0
                continue

            # 3) نهاية ملف CSV
            if line == "@CSV_END":
                if csv_file is not None:
                    csv_file.close()
                    csv_file = None
                    data_rows = max(0, csv_rows - 1)
                    log_print(f"  [SAVED CSV] {os.path.basename(csv_path)} ({data_rows} data rows)")
                continue

            # 4) ملخّص MATLAB
            if line.startswith("@SUMMARY_START "):
                parts = line.split()
                summary_axis = parts[1] if len(parts) > 1 else "axis"
                summary_lines = []
                in_summary = True
                continue

            if line == "@SUMMARY_END":
                in_summary = False
                sum_path = os.path.join(OUT_DIR, f"{summary_axis}_matlab_summary.txt")
                with open(sum_path, "w", encoding="utf-8") as sf:
                    sf.write("\n".join(summary_lines) + "\n")
                log_print("\n===== MATLAB summary (" + summary_axis + ") =====")
                for sl in summary_lines:
                    log_print(sl)
                log_print(f"===== Saved to: {os.path.basename(sum_path)} =====\n")
                continue

            # 5) انتهاء الأمر أو خطأ
            if line.startswith("@DONE"):
                log_print(f"[OK] اكتمل الأمر: {line[6:].strip()}")
                return True

            if line.startswith("@ERR "):
                log_print(f"[ESP32 error] {line[5:]}")
                return False

            # 6) كتابة المحتوى النشط (CSV أو ملخّص)
            if csv_file is not None:
                csv_file.write(line + "\n")
                csv_rows += 1
            elif in_summary:
                summary_lines.append(line)
            else:
                log_print(line)
    finally:
        if csv_file is not None:
            csv_file.close()


def run_axis_full(ser, axis_idx):
    axis_label = "Pitch (0)" if axis_idx == 0 else "Roll (1)"
    log_print(f"\n============================================================")
    log_print(f"Starting full test for {axis_label} axis")
    log_print(f"============================================================")
    if not send_and_capture(ser, f"A {axis_idx}", timeout_s=20.0):
        return False
    return send_and_capture(ser, "ALL", timeout_s=150.0)


def print_menu():
    print("\n================ Control menu (Python -> ESP32) ================")
    print("  [1] Run full test on both axes (Pitch then Roll) — recommended")
    print("  [2] Run full test on Pitch only (A 0 then ALL)")
    print("  [3] Run full test on Roll only  (A 1 then ALL)")
    print("  [4] Safe manual movement to check wiring (e.g. +10, -10, or 0)")
    print("  [5] Select an axis and calibrate only (A 0 or A 1)")
    print("  [6] Run a single test (G / B / S / V / C / R)")
    print("  [0] Center both servos and exit")
    print("================================================================")


def main():
    port = choose_port()
    log_print(f"[PC] Results folder: {OUT_DIR}")
    log_print(f"[PC] Connecting to port {port} at {BAUD_RATE} baud...")

    try:
        ser = serial.Serial(port, BAUD_RATE, timeout=0.5)
    except Exception as e:
        log_print(f"[PC] Failed to open port {port}: {e}")
        sys.exit(1)

    try:
        if not wait_for_ready(ser):
            return

        while True:
            print_menu()
            ch = input("Select an operation: ").strip()

            if ch == "1":
                input("Make sure the base is secured, the camera is mounted, and your hands are clear; then press Enter to start...")
                if run_axis_full(ser, 0):
                    time.sleep(1.0)
                    run_axis_full(ser, 1)
                send_and_capture(ser, "X", timeout_s=10.0)
                log_print(f"\n[Finished] All files are ready to share in:\n  {OUT_DIR}")

            elif ch == "2":
                run_axis_full(ser, 0)
                send_and_capture(ser, "X", timeout_s=10.0)

            elif ch == "3":
                run_axis_full(ser, 1)
                send_and_capture(ser, "X", timeout_s=10.0)

            elif ch == "4":
                ax = input("Which axis? (0 = Pitch, 1 = Roll) [leave blank to keep current]: ").strip()
                if ax in ("0", "1"):
                    send_and_capture(ser, f"A {ax}", timeout_s=20.0)
                deg = input("Enter the angle offset in degrees from center (e.g. 10, -10, or 0): ").strip()
                if deg:
                    send_and_capture(ser, f"M {deg}", timeout_s=15.0)

            elif ch == "5":
                ax = input("Enter the axis (0 = Pitch, 1 = Roll): ").strip()
                if ax in ("0", "1"):
                    send_and_capture(ser, f"A {ax}", timeout_s=20.0)

            elif ch == "6":
                sub = input("Enter the test code (G / B / S / V / C / R): ").strip().upper()
                if sub in ("G", "B", "S", "V", "C", "R"):
                    send_and_capture(ser, sub, timeout_s=90.0)
                else:
                    print("Unknown command.")

            elif ch == "0":
                send_and_capture(ser, "X", timeout_s=10.0)
                break

            else:
                print("Invalid choice.")
    except KeyboardInterrupt:
        log_print("\n[PC] Stopped by user (Ctrl+C). Centering both servos...")
        try:
            ser.write(b"X\n")
            ser.flush()
        except Exception:
            pass
    finally:
        ser.close()
        log_print("[PC] Serial port closed successfully.")


if __name__ == "__main__":
    main()