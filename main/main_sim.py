import time
import cv2
import numpy as np

import web_app
from web_api import SquadPeer


def build_frame(step: int, mode: str, phase: str | None, az: float | None) -> np.ndarray:
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    img[:, :] = (14, 24, 32)

    cv2.putText(
        img,
        f"ISOLATED MAIN SIM | {mode} | {phase or '-'}",
        (20, 42),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        (0, 230, 118),
        2,
    )
    cv2.putText(
        img,
        f"Step: {step} | Azimuth: {f'{az:.0f} deg' if az is not None else 'N/A'}",
        (20, 76),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (200, 220, 230),
        1,
    )

    angle_rad = np.deg2rad((step * 8) % 360)
    tx = int(320 + 170 * np.cos(angle_rad))
    ty = int(270 + 110 * np.sin(angle_rad))
    cv2.circle(img, (tx, ty), 24, (0, 140, 255), 2)
    cv2.line(img, (tx - 32, ty), (tx + 32, ty), (0, 140, 255), 1)
    cv2.line(img, (tx, ty - 32), (tx, ty + 32), (0, 140, 255), 1)
    return img


def run_isolated_main(port: int = 5000, fps: float = 25.0) -> None:
    if not web_app.start(host="0.0.0.0", port=port):
        print("[main_sim] Failed to start web server.")
        return

    print("\n[main_sim] Isolated main started. Press Ctrl+C to stop.\n")

    scenarios = [
        ("MODE_A", "SCAN", False, None, None),
        ("MODE_A", "TRACK", True, "DRONE", 350.0),
        ("MODE_A", "HOLD", True, "DRONE", 10.0),
        ("MODE_B", "AIMING", False, None, None),
        ("MODE_B", "GUARDING", True, "PERSON", 180.0),
        ("MODE_B", "GUARD_LOST", False, None, None),
        ("MODE_C", None, False, None, None),
        ("STANDBY", None, False, None, None),
    ]

    step = 0
    last_scenario_idx = -1
    max_call_ms = 0.0
    dt_target = 1.0 / max(1.0, fps)

    try:
        while True:
            t_loop = time.perf_counter()

            scenario_idx = (step // 100) % len(scenarios)
            mode, phase, has_alert, kind, base_az = scenarios[scenario_idx]
            az = ((base_az + (step % 20) * 2.0) % 360.0) if base_az is not None else None
            frame = build_frame(step, mode, phase, az)

            def call_timed(fn, *args, **kwargs):
                nonlocal max_call_ms
                t0 = time.perf_counter()
                out = fn(*args, **kwargs)
                elapsed_ms = (time.perf_counter() - t0) * 1000.0
                if elapsed_ms > max_call_ms:
                    max_call_ms = elapsed_ms
                return out

            call_timed(web_app.set_mode, mode)
            call_timed(web_app.set_phase, phase)

            if has_alert and kind is not None:
                call_timed(web_app.set_alert, kind, az)
                if scenario_idx != last_scenario_idx:
                    call_timed(web_app.push_snapshot, frame, f"{kind} in {mode}", az)
            else:
                call_timed(web_app.clear_alert)

            last_scenario_idx = scenario_idx

            peer1_alert = "DRONE" if (step % 200) in range(60, 90) else None
            peers = [
                SquadPeer(id=1, online=True, alert=peer1_alert, mode="MODE_A", rssi=-60),
                SquadPeer(id=2, online=True, alert=None, mode="MODE_C", rssi=-72),
                SquadPeer(id=3, online=False, alert=None, mode=None, rssi=None),
            ]
            call_timed(web_app.set_squad, peers)
            call_timed(web_app.set_status, sim_mode=True, esp_link=True, loop_fps=round(fps, 1))
            call_timed(web_app.push_frame, frame)

            events = call_timed(web_app.poll_events)
            for ev in events:
                print(f"[PHONE EVENT] type={ev.type.value} data={ev.data} ts={ev.timestamp:.2f}")

            if step > 0 and step % 100 == 0:
                print(f"[SIM STATUS] scenario={mode}/{phase or '-'} | max_call={max_call_ms:.3f} ms")
                max_call_ms = 0.0

            step += 1
            sleep_sec = max(0.0, dt_target - (time.perf_counter() - t_loop))
            time.sleep(sleep_sec)
    except KeyboardInterrupt:
        print("\n[main_sim] Stopped by user.")
    finally:
        web_app.stop()


if __name__ == "__main__":
    run_isolated_main(port=5000, fps=25.0)