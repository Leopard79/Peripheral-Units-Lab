import queue
import threading
import time
from typing import List, Optional
import serial
from serial.tools import list_ports

from . import config as cfg
from .base_mode import MotionCommand, TelemetryState


class ESPBridge:
    """Thread-safe UART bridge for ESP32 unified ASCII protocol (T/S/C)."""

    def __init__(
        self,
        port: str = cfg.SERIAL_PORT,
        baud: int = cfg.BAUD_RATE,
        enabled: bool = cfg.ENABLE_SERIAL,
    ):
        self.port = port
        self.baud = baud
        self.enabled = enabled

        self._ser: Optional[serial.Serial] = None
        self._running = False
        self._reader_thread: Optional[threading.Thread] = None

        self._tx_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._telemetry = TelemetryState()

        self._pong_event = threading.Event()
        self._comms_rx: "queue.Queue[str]" = queue.Queue(maxsize=32)
        self._last_ack: str = ""

    @staticmethod
    def list_available_ports() -> List[str]:
        return [f"{p.device} ({p.description})" for p in list_ports.comports()]

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def connect(self) -> bool:
        """Open serial port, start telemetry reader thread, and verify PING."""
        if not self.enabled:
            print("[ESP] Serial disabled in config (offline mode)")
            return False

        try:
            self._ser = serial.Serial(
                self.port,
                self.baud,
                timeout=cfg.SERIAL_READ_TIMEOUT_S,
            )
        except Exception as exc:
            print(f"[ESP] ERROR: Cannot open {self.port}: {exc}")
            ports = self.list_available_ports()
            if ports:
                print(f"[ESP] Available ports: {', '.join(ports)}")
            self._ser = None
            return False

        # Wait for ESP32 reboot after opening serial port
        time.sleep(cfg.SERIAL_BOOT_WAIT_S)
        self._ser.reset_input_buffer()

        self._running = True
        self._reader_thread = threading.Thread(
            target=self._reader_loop,
            name="esp-serial-reader",
            daemon=True,
        )
        self._reader_thread.start()

        # Enable telemetry stream and verify handshake
        self._write_raw("T,TEL,1")
        ok = self.ping(timeout_s=2.0)

        with self._state_lock:
            self._telemetry.connected = ok

        if ok:
            print(f"[ESP] Connected on {self.port} @ {self.baud} bps (PONG OK)")
        else:
            print(f"[ESP] WARNING: Port {self.port} opened, but no PONG received")
        return ok

    def close(self, sleep_on_exit: bool = False, wait_timeout_s: float = 6.0) -> None:
        """Stop motion safely, wait for SLEEP return to complete, then close serial."""
        if self.is_connected:
            if sleep_on_exit:
                print("[ESP] Waiting for safe return to 0 deg & SLEEP...")
                self.sleep()
                t0 = time.perf_counter()
                time.sleep(0.15)
                while (time.perf_counter() - t0) < wait_timeout_s:
                    tel = self.get_telemetry()
                    if tel.sleeping or (not tel.busy and abs(tel.pan_deg) <= 1.0):
                        print(f"[ESP] Sleep reached (pan={tel.pan_deg:+.2f}, tilt={tel.tilt_deg:+.2f})")
                        break
                    time.sleep(0.05)
            else:
                self.stop_motion()
                time.sleep(0.05)

        self._running = False
        if self._reader_thread is not None and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=0.5)
        self._reader_thread = None

        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

        with self._state_lock:
            self._telemetry.connected = False
        print("[ESP] Closed")

    def _write_raw(self, line: str) -> bool:
        if not self.is_connected or self._ser is None:
            return False
        payload = (line.strip() + "\n").encode("ascii")
        try:
            with self._tx_lock:
                self._ser.write(payload)
            return True
        except Exception as exc:
            print(f"[ESP] TX error ({line}): {exc}")
            return False

    def _reader_loop(self) -> None:
        while self._running and self._ser is not None and self._ser.is_open:
            try:
                raw = self._ser.readline()
            except Exception:
                break
            if not raw:
                continue

            line = raw.decode("ascii", errors="ignore").strip()
            if not line:
                continue
            self._handle_line(line)

    def _handle_line(self, line: str) -> None:
        # 1) High-rate Tracking Telemetry: @T,pan,tilt,limit,busy,sleeping,coils
        if line.startswith("@T,"):
            parts = line.split(",")
            if len(parts) >= 7:
                try:
                    pan = float(parts[1])
                    tilt = float(parts[2])
                    limit_flag = int(parts[3])
                    busy = int(parts[4]) != 0
                    sleeping = int(parts[5]) != 0
                    coils_on = int(parts[6]) != 0
                except ValueError:
                    return
                with self._state_lock:
                    self._telemetry.pan_deg = pan
                    self._telemetry.tilt_deg = tilt
                    self._telemetry.limit_flag = limit_flag
                    self._telemetry.busy = busy
                    self._telemetry.sleeping = sleeping
                    self._telemetry.coils_on = coils_on
                    self._telemetry.connected = True
                    self._telemetry.last_update_s = time.perf_counter()
            return

        # 2) Handshake & acknowledgements
        if line.startswith("@PONG"):
            self._pong_event.set()
            return

        if line.startswith("@READY"):
            print(f"[ESP] {line}")
            return

        if line.startswith("@ACK,"):
            self._last_ack = line
            return

        if line.startswith("@ERR,"):
            print(f"[ESP] Firmware error: {line}")
            return

        # 3) Core 0 Comms messages (ESP-NOW alerts/acks)
        if line.startswith("@C,"):
            try:
                self._comms_rx.put_nowait(line)
            except queue.Full:
                pass

    # ------------------------------------------------------------------
    # Public Commands (Tracking, Stabilizer, Comms)
    # ------------------------------------------------------------------
    def ping(self, timeout_s: float = 2.0) -> bool:
        self._pong_event.clear()
        if not self._write_raw("PING"):
            return False
        return self._pong_event.wait(timeout=timeout_s)

    def send_velocity(self, pan_deg_s: float, tilt_deg: float) -> bool:
        pan_clamped = max(-cfg.PAN_MAX_SPEED_DEG_S, min(cfg.PAN_MAX_SPEED_DEG_S, float(pan_deg_s)))
        tilt_clamped = max(cfg.TILT_MIN_DEG, min(cfg.TILT_MAX_DEG, float(tilt_deg)))
        return self._write_raw(f"T,VEL,{pan_clamped:.2f},{tilt_clamped:.2f}")

    def send_position(
        self,
        pan_deg: float,
        tilt_deg: float,
        speed_deg_s: Optional[float] = None,
    ) -> bool:
        pan_clamped = max(-cfg.PAN_LIMIT_DEG, min(cfg.PAN_LIMIT_DEG, float(pan_deg)))
        tilt_clamped = max(cfg.TILT_MIN_DEG, min(cfg.TILT_MAX_DEG, float(tilt_deg)))
        if speed_deg_s is not None:
            spd = max(5.0, min(cfg.PAN_MAX_SPEED_DEG_S, float(speed_deg_s)))
            return self._write_raw(f"T,POS,{pan_clamped:.2f},{tilt_clamped:.2f},{spd:.1f}")
        return self._write_raw(f"T,POS,{pan_clamped:.2f},{tilt_clamped:.2f}")

    def go_home(self) -> bool:
        return self._write_raw("T,HOME")

    def zero_here(self) -> bool:
        return self._write_raw("T,ZERO")

    def stop_motion(self) -> bool:
        return self._write_raw("T,STOP")

    def sleep(self) -> bool:
        return self._write_raw("T,SLEEP")

    def send_stabilizer(self, sub_cmd: str) -> bool:
        return self._write_raw(f"S,{sub_cmd}")

    def send_comms(self, payload: str) -> bool:
        return self._write_raw(f"C,{payload}")

    def send_command(self, cmd: MotionCommand) -> bool:
        """Dispatch a unified MotionCommand returned inside ModeOutput."""
        kind = cmd.kind.upper()
        if kind == "NONE":
            return True
        if kind == "VEL":
            return self.send_velocity(cmd.pan, cmd.tilt)
        if kind == "POS":
            return self.send_position(cmd.pan, cmd.tilt, cmd.speed)
        if kind == "HOME":
            return self.go_home()
        if kind == "ZERO":
            return self.zero_here()
        if kind == "STOP":
            return self.stop_motion()
        if kind == "SLEEP":
            return self.sleep()
        print(f"[ESP] WARNING: Unknown MotionCommand kind '{kind}'")
        return False

    def get_telemetry(self) -> TelemetryState:
        """Return a thread-safe snapshot of latest ESP32 telemetry."""
        with self._state_lock:
            t = self._telemetry
            return TelemetryState(
                pan_deg=t.pan_deg,
                tilt_deg=t.tilt_deg,
                limit_flag=t.limit_flag,
                busy=t.busy,
                sleeping=t.sleeping,
                coils_on=t.coils_on,
                connected=t.connected,
                last_update_s=t.last_update_s,
            )

    def poll_comms_messages(self) -> List[str]:
        """Drain any @C,... messages received from ESP32 Core 0."""
        msgs: List[str] = []
        while True:
            try:
                msgs.append(self._comms_rx.get_nowait())
            except queue.Empty:
                break
        return msgs