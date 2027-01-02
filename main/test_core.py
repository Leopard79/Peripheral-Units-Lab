import time
import cv2
import numpy as np

from core.base_mode import MotionCommand
from core.camera_service import CameraService
from core.esp_bridge import ESPBridge


def wait_until_idle(esp: ESPBridge, timeout_s: float = 5.0) -> None:
    t0 = time.perf_counter()
    time.sleep(0.15)
    while time.perf_counter() - t0 < timeout_s:
        tel = esp.get_telemetry()
        if not tel.busy:
            return
        time.sleep(0.05)


def test_esp_bridge(esp: ESPBridge) -> None:
    print("\n=== [1/2] Testing ESPBridge ===")
    if not esp.connect():
        print("[TEST] Skipping hardware motion test (ESP32 not connected)")
        return

    time.sleep(0.2)
    tel = esp.get_telemetry()
    print(
        f"[TEST] Initial telemetry: pan={tel.pan_deg:+.2f}, "
        f"tilt={tel.tilt_deg:+.2f}, clock={tel.clock_hour()}"
    )

    print("[TEST] Moving to POS (+45 deg Pan, -20 deg Tilt UP)...")
    esp.send_command(MotionCommand(kind="POS", pan=45.0, tilt=-20.0, speed=50.0))
    wait_until_idle(esp, timeout_s=4.0)
    tel = esp.get_telemetry()
    print(
        f"[TEST] Reached: pan={tel.pan_deg:+.2f}, "
        f"tilt={tel.tilt_deg:+.2f}, clock={tel.clock_hour()}"
    )

    print("[TEST] Testing Core 0 Comms queue (C,CORE_TEST)...")
    esp.send_comms("CORE_TEST")
    time.sleep(0.2)
    print(f"[TEST] Comms replies: {esp.poll_comms_messages()}")

    print("[TEST] Returning HOME (0, 0)...")
    esp.send_command(MotionCommand(kind="HOME"))
    wait_until_idle(esp, timeout_s=4.0)
    tel = esp.get_telemetry()
    print(
        f"[TEST] After HOME: pan={tel.pan_deg:+.2f}, "
        f"tilt={tel.tilt_deg:+.2f}, clock={tel.clock_hour()}"
    )


def test_camera_service(esp: ESPBridge) -> None:
    print("\n=== [2/2] Testing CameraService + AutoExposure + AdaptiveEnhancer ===")
    print("[KEYS] 'q'=Quit | '[' / ']'=Exposure | 'l'=Toggle AE Lock | 'p'=Pause/Resume")

    cam = CameraService()
    if not cam.open():
        print("[TEST] Camera open failed. Check CAMERA_INDEX in core/config.py")
        return

    win_name = "Phase 2 Core Test"
    paused = False
    try:
        while True:
            if not paused:
                pkt = cam.read()
                if pkt is not None:
                    frame = pkt.frame.copy()
                    fps = 1.0 / pkt.dt if pkt.dt > 0 else 0.0
                    tel = esp.get_telemetry()

                    cv2.putText(
                        frame,
                        f"FPS:{fps:.1f} | exp:{pkt.exp} g:{pkt.gain} | enh:{pkt.enhance_mode} | mean:{pkt.raw_mean:.0f} | lock:{int(cam.exposure_locked)}",
                        (10, 26),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.48,
                        (0, 255, 255),
                        2,
                    )
                    cv2.putText(
                        frame,
                        f"cap:{pkt.cap_ms:.1f}ms | dup_skip:{cam.duplicates_skipped} | fresh:{int(pkt.is_fresh)}",
                        (10, 52),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.48,
                        (255, 220, 0),
                        2,
                    )
                    cv2.putText(
                        frame,
                        f"ESP pan:{tel.pan_deg:+.1f} tilt:{tel.tilt_deg:+.1f} clock:{tel.clock_hour()} coils:{int(tel.coils_on)} lim:{tel.limit_flag}",
                        (10, 78),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.48,
                        (0, 255, 0),
                        2,
                    )
                    cv2.imshow(win_name, frame)
            else:
                blank = np.zeros((240, 520, 3), dtype=np.uint8)
                cv2.putText(
                    blank,
                    "CAMERA PAUSED (Mode D Standby)",
                    (35, 110),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.75,
                    (0, 200, 255),
                    2,
                )
                cv2.putText(
                    blank,
                    "Press 'p' to resume or 'q' to quit",
                    (70, 150),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (200, 200, 200),
                    1,
                )
                cv2.imshow(win_name, blank)

            key = cv2.waitKey(20 if paused else 1) & 0xFF
            if key in (ord("q"), ord("Q")):
                break
            elif key == ord("["):
                cam.adjust_exposure(-1)
            elif key == ord("]"):
                cam.adjust_exposure(+1)
            elif key in (ord("l"), ord("L")):
                cam.set_exposure_lock(not cam.exposure_locked)
                print(f"[TEST] Exposure lock -> {cam.exposure_locked}")
            elif key in (ord("p"), ord("P")):
                if not paused:
                    cam.pause()
                    paused = True
                else:
                    if cam.resume():
                        paused = False
    finally:
        cam.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    esp = ESPBridge()
    try:
        test_esp_bridge(esp)
        test_camera_service(esp)
    finally:
        esp.close(sleep_on_exit=True)
        print("[TEST] Phase 2 core test finished safely.")