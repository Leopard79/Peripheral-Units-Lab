import time
import cv2

from core import config as cfg
from core.base_mode import JoystickInput, ModeContext, MotionCommand
from core.camera_service import CameraService
from core.esp_bridge import ESPBridge
from modes.mode_a_drone import ModeADrone


def print_controls() -> None:
    print("\n================ Phase 3: Mode A Test Controls ================")
    print("  SPACE  : ARM / DISARM motors (starts DISARMED for safety)")
    print("  m      : Toggle Auto-Scan ON / OFF (OFF = pure tracking test)")
    print("  k      : Toggle Sector Scan (+/-60 deg around current angle)")
    print("  h      : Return HOME (0, 0)")
    print("  z      : ZERO here (set current angle as 12 o'clock)")
    print("  w/s/a/d: Manual Joystick nudge (Tilt UP/DOWN, Pan LEFT/RIGHT)")
    print("  c      : Test Radar Cue -> jump to (+45 deg, -25 deg)")
    print("  f / x  : Toggle Feedforward / Hysteresis Deadzone")
    print("  1/2/3  : Start/Stop CSV log tagged 'static' / 'slow' / 'fast'")
    print("  q      : Safe exit (ESP32 -> SLEEP)")
    print("===============================================================\n")


def main() -> None:
    esp = ESPBridge()
    cam = CameraService()

    print("[TEST-A] Loading YOLO model & Mode A...")
    mode_a = ModeADrone(model_path=cfg.MODEL_PATH, armed=False, scan_enabled=False)

    esp.connect()
    if not cam.open():
        print("[TEST-A] ERROR: Cannot open camera.")
        esp.close(sleep_on_exit=False)
        return

    time.sleep(0.2)
    mode_a.on_enter(esp.get_telemetry())
    print_controls()

    win_name = "Falcon Eye - Phase 3 Mode A Test"
    try:
        while True:
            pkt = cam.read()
            if pkt is None:
                continue

            key = cv2.waitKey(1) & 0xFF

            # Build keyboard-simulated JoystickInput
            joy = JoystickInput()
            if key in (ord("a"), ord("A")):
                joy.pan_norm = -0.8
                joy.active = True
            elif key in (ord("d"), ord("D")):
                joy.pan_norm = +0.8
                joy.active = True
            elif key in (ord("w"), ord("W")):
                joy.tilt_norm = -0.8   # Negative = UP
                joy.active = True
            elif key in (ord("s"), ord("S")):
                joy.tilt_norm = +0.8   # Positive = DOWN
                joy.active = True
            elif key in (ord("k"), ord("K")):
                joy.lock_toggle = True
            elif key in (ord("z"), ord("Z")):
                joy.zero_request = True

            # Handle control keys
            if key in (ord("q"), ord("Q")):
                break
            elif key == ord(" "):
                mode_a.set_armed(not mode_a.armed)
            elif key in (ord("m"), ord("M")):
                mode_a.set_scan_enabled(not mode_a.scan_enabled)
            elif key in (ord("h"), ord("H")):
                esp.go_home()
                print("[TEST-A] Sent HOME (0, 0)")
            elif key in (ord("c"), ord("C")):
                mode_a.cue_to_angle(45.0, -25.0)
            elif key in (ord("f"), ord("F")):
                mode_a.ff_enabled = not mode_a.ff_enabled
                print(f"[TEST-A] Feedforward -> {'ON' if mode_a.ff_enabled else 'OFF'}")
            elif key in (ord("x"), ord("X")):
                mode_a.dz_enabled = not mode_a.dz_enabled
                print(f"[TEST-A] Deadzone -> {'ON' if mode_a.dz_enabled else 'OFF'}")
            elif key in (ord("1"), ord("2"), ord("3")):
                tags = {ord("1"): "static", ord("2"): "slow", ord("3"): "fast"}
                if mode_a.csv_logger.active:
                    mode_a.csv_logger.stop()
                else:
                    mode_a.csv_logger.start(tag=tags[key])

            # Step Mode A
            tel = esp.get_telemetry()
            ctx = ModeContext(
                frame=pkt.frame,
                dt=pkt.dt,
                timestamp=pkt.timestamp,
                telemetry=tel,
                joystick=joy,
                cap_ms=pkt.cap_ms,
            )
            out = mode_a.step(ctx)

            # Dispatch decision card (same priority order as future main.py)
            esp.send_command(out.motion)
            cam.set_exposure_lock(out.lock_exposure)

            if out.alert is not None:
                print(
                    f"[ALERT] {out.alert.kind} | {out.alert.message} | "
                    f"pan={out.alert.pan_deg:+.1f} tilt={out.alert.tilt_deg:+.1f} "
                    f"conf={out.alert.confidence:.2f}"
                )

            if out.display_frame is not None:
                fps = 1.0 / pkt.dt if pkt.dt > 0 else 0.0
                cv2.putText(
                    out.display_frame,
                    f"FPS:{fps:.1f} | exp:{pkt.exp} enh:{pkt.enhance_mode} lockAE:{int(out.lock_exposure)}",
                    (10, cfg.IMG_H - 14),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.48,
                    (200, 200, 200),
                    1,
                )
                cv2.imshow(win_name, out.display_frame)
    finally:
        mode_a.on_exit()
        cam.close()
        esp.close(sleep_on_exit=True)
        cv2.destroyAllWindows()
        print("[TEST-A] Phase 3 test finished safely.")


if __name__ == "__main__":
    main()