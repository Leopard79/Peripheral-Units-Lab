import json
import logging
import socket
import subprocess
import threading
import time
from collections import deque
from typing import Any

import cv2
import numpy as np
from flask import Flask, Response, jsonify, render_template, request

try:
    from common import az_to_clock  # type: ignore
except ImportError:
    def az_to_clock(az_deg: float) -> int:
        h = ((int(round(az_deg)) % 360 + 15) // 30) % 12
        return 12 if h == 0 else h

from web_api import API_VERSION, PhoneEvent, PhoneEventType, SquadPeer

# ───────── ثوابت البث واللقطات ─────────
STREAM_FPS = 12
STREAM_MAX_WIDTH = 640
STREAM_JPEG_QUALITY = 60
STREAM_STALE_SEC = 1.5

SNAPSHOT_MAX_WIDTH = 480
SNAPSHOT_JPEG_QUALITY = 70

MAX_QUEUED_EVENTS = 32
VALID_EVENT_TYPES = {e.value for e in PhoneEventType}

logging.getLogger("werkzeug").setLevel(logging.ERROR)

app = Flask(__name__, template_folder="templates")
app.logger.setLevel(logging.ERROR)

_lock = threading.RLock()
_stop_event = threading.Event()

# حالة السيرفر
_server_thread: threading.Thread | None = None
_http_server: Any = None
_bound_host: str = "0.0.0.0"
_bound_port: int = 5000
_running: bool = False
_urls_cache: list[str] = []

# طابور الأحداث القادمة من الجوال
_events_queue: deque[PhoneEvent] = deque(maxlen=MAX_QUEUED_EVENTS)
_latest_joystick: PhoneEvent | None = None

# حالة النظام القادمة من main
_last_main_update_ts: float = time.monotonic()
_mode: str = "STANDBY"
_phase: str | None = None
_alert: dict[str, Any] = {
    "active": False,
    "kind": None,
    "azimuth_deg": None,
    "clock": None,
}
_squad: list[dict[str, Any]] = []
_status_fields: dict[str, Any] = {}

# اللقطة (Snapshot) — خيط ترميز مستقل (طابور بحجم 1)
_snap_pending_lock = threading.Lock()
_snap_pending_cond = threading.Condition(_snap_pending_lock)
_snap_pending_item: tuple[np.ndarray, str, str] | None = None
_snap_latest: dict[str, Any] = {
    "seq": 0,
    "url": None,
    "caption": "",
    "time": None,
    "jpeg_bytes": None,
}

# البث الحي (MJPEG) — يرمّز فقط إذا كان هناك عميل متصل
_stream_clients_lock = threading.Lock()
_active_stream_clients: int = 0

_raw_frame_lock = threading.Lock()
_raw_frame_cond = threading.Condition(_raw_frame_lock)
_latest_raw_frame: tuple[np.ndarray, float] | None = None

_encoded_frame_lock = threading.Lock()
_latest_encoded_jpeg: tuple[bytes, float] | None = None

_worker_threads_started: bool = False


def _resize_max_width(frame: np.ndarray, max_w: int) -> np.ndarray:
    h, w = frame.shape[:2]
    if w <= max_w or w == 0:
        return frame
    new_h = max(1, int(round(h * (max_w / float(w)))))
    return cv2.resize(frame, (max_w, new_h), interpolation=cv2.INTER_AREA)


def _encode_jpeg(frame: np.ndarray, max_w: int, quality: int) -> bytes | None:
    if frame is None or not isinstance(frame, np.ndarray) or frame.size == 0:
        return None
    resized = _resize_max_width(frame, max_w)
    ok, buf = cv2.imencode(".jpg", resized, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        return None
    return buf.tobytes()


def _snapshot_worker() -> None:
    global _snap_pending_item, _snap_latest
    while not _stop_event.is_set():
        item = None
        with _snap_pending_cond:
            while _snap_pending_item is None and not _stop_event.is_set():
                _snap_pending_cond.wait(timeout=0.25)
            if _stop_event.is_set():
                break
            item = _snap_pending_item
            _snap_pending_item = None

        if item is None:
            continue

        frame_copy, caption, time_str = item
        try:
            jpeg_bytes = _encode_jpeg(frame_copy, SNAPSHOT_MAX_WIDTH, SNAPSHOT_JPEG_QUALITY)
            if jpeg_bytes is not None:
                with _lock:
                    new_seq = int(_snap_latest["seq"]) + 1
                    _snap_latest = {
                        "seq": new_seq,
                        "url": f"/api/snapshot/{new_seq}.jpg",
                        "caption": caption,
                        "time": time_str,
                        "jpeg_bytes": jpeg_bytes,
                    }
        except Exception:
            pass


def _stream_encoder_worker() -> None:
    global _latest_encoded_jpeg
    min_interval = 1.0 / max(1, STREAM_FPS)
    last_encode_ts = 0.0

    while not _stop_event.is_set():
        with _stream_clients_lock:
            has_clients = _active_stream_clients > 0

        if not has_clients:
            time.sleep(0.05)
            continue

        frame_item = None
        with _raw_frame_cond:
            if _latest_raw_frame is None:
                _raw_frame_cond.wait(timeout=0.1)
            if _latest_raw_frame is not None:
                frame_item = _latest_raw_frame

        if frame_item is None or _stop_event.is_set():
            continue

        frame_copy, frame_ts = frame_item
        if (time.monotonic() - frame_ts) > STREAM_STALE_SEC:
            time.sleep(0.03)
            continue

        now = time.monotonic()
        elapsed = now - last_encode_ts
        if elapsed < min_interval:
            time.sleep(min_interval - elapsed)

        try:
            jpeg_bytes = _encode_jpeg(frame_copy, STREAM_MAX_WIDTH, STREAM_JPEG_QUALITY)
            if jpeg_bytes is not None:
                last_encode_ts = time.monotonic()
                with _encoded_frame_lock:
                    _latest_encoded_jpeg = (jpeg_bytes, frame_ts)
        except Exception:
            pass


def _ensure_workers_started() -> None:
    global _worker_threads_started
    with _lock:
        if _worker_threads_started:
            return
        _stop_event.clear()
        t_snap = threading.Thread(target=_snapshot_worker, name="falcon-snap-enc", daemon=True)
        t_stream = threading.Thread(target=_stream_encoder_worker, name="falcon-stream-enc", daemon=True)
        t_snap.start()
        t_stream.start()
        _worker_threads_started = True


def _discover_local_ipv4() -> list[str]:
    ips: set[str] = set()

    try:
        hostname = socket.gethostname()
        for info in socket.getaddrinfo(hostname, None, socket.AF_INET, socket.SOCK_STREAM):
            ip = info[4][0]
            if ip and not ip.startswith("127."):
                ips.add(ip)
    except Exception:
        pass

    try:
        out = subprocess.check_output(["ipconfig"], text=True, encoding="oem", errors="ignore")
        for line in out.splitlines():
            if "IPv4" in line and ":" in line:
                ip = line.split(":", 1)[1].strip().strip("()")
                if ip and not ip.startswith("127.") and len(ip.split(".")) == 4:
                    ips.add(ip)
    except Exception:
        pass

    if not ips:
        ips.add("127.0.0.1")

    return sorted(ips, key=lambda x: (0 if x == "192.168.137.1" else 1, x))


def _can_bind_port(host: str, port: int) -> bool:
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind((host, port))
        return True
    except OSError:
        return False
    finally:
        try:
            sock.close()
        except Exception:
            pass


def _wait_for_port_open(host: str, port: int, timeout_sec: float = 1.0) -> bool:
    probe_host = "127.0.0.1" if host in ("0.0.0.0", "") else host
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        try:
            with socket.create_connection((probe_host, port), timeout=0.1):
                return True
        except OSError:
            time.sleep(0.02)
    return False


# ───────── واجهة التشغيل العامة ─────────

def start(host: str = "0.0.0.0", port: int = 5000) -> bool:
    global _server_thread, _http_server, _bound_host, _bound_port, _running, _urls_cache

    with _lock:
        if _running and _server_thread is not None and _server_thread.is_alive():
            return True

        if not _can_bind_port(host, port):
            print(f"[web_app] ERROR: Cannot bind {host}:{port} (port may already be in use).")
            return False

        _ensure_workers_started()
        _bound_host = host
        _bound_port = int(port)

        try:
            from werkzeug.serving import make_server
            server = make_server(host, _bound_port, app, threaded=True)
        except Exception as exc:
            print(f"[web_app] ERROR: Failed to create HTTP server on {host}:{port}: {exc}")
            return False

        _http_server = server

        def _serve() -> None:
            global _running
            try:
                server.serve_forever()
            finally:
                with _lock:
                    _running = False

        t = threading.Thread(target=_serve, name="falcon-flask-srv", daemon=True)
        _server_thread = t
        _running = True
        t.start()

    if not _wait_for_port_open(host, _bound_port, timeout_sec=1.0):
        with _lock:
            _running = False
        print(f"[web_app] ERROR: Server did not become ready on {host}:{port} within 1.0s.")
        return False

    urls = get_urls()
    with _lock:
        _urls_cache = urls
    print("[web_app] Falcon Eye Web UI URLs:")
    for u in urls:
        print(f"  -> {u}")
    return True


def stop() -> None:
    global _running, _server_thread, _http_server
    _stop_event.set()
    with _lock:
        srv = _http_server
        _http_server = None
        _running = False
        _server_thread = None

    with _snap_pending_cond:
        _snap_pending_cond.notify_all()
    with _raw_frame_cond:
        _raw_frame_cond.notify_all()

    if srv is not None:
        try:
            srv.shutdown()
        except Exception:
            pass
        try:
            srv.server_close()
        except Exception:
            pass


def get_urls() -> list[str]:
    with _lock:
        port = _bound_port or 5000
    ips = _discover_local_ipv4()
    return [f"http://{ip}:{port}" for ip in ips]


# ───────── من الجوال إلى main ─────────

def _record_phone_event(raw_type: Any, raw_data: Any) -> None:
    global _latest_joystick
    if not isinstance(raw_type, str) or raw_type not in VALID_EVENT_TYPES:
        return
    if raw_data is None:
        raw_data = {}
    if not isinstance(raw_data, dict):
        return

    now_ts = time.time()

    if raw_type == PhoneEventType.JOYSTICK.value:
        pan_val = raw_data.get("pan", 0.0)
        tilt_val = raw_data.get("tilt", 0.0)
        try:
            pan = float(pan_val)
            tilt = float(tilt_val)
        except (TypeError, ValueError):
            return
        if not (np.isfinite(pan) and np.isfinite(tilt)):
            return
        pan = max(-1.0, min(1.0, pan))
        tilt = max(-1.0, min(1.0, tilt))
        ev = PhoneEvent(
            type=PhoneEventType.JOYSTICK,
            data={"pan": pan, "tilt": tilt},
            timestamp=now_ts,
        )
        with _lock:
            _latest_joystick = ev
        return

    if raw_type == PhoneEventType.MODE_REQUEST.value:
        mode_val = raw_data.get("mode")
        if not isinstance(mode_val, str) or not mode_val.strip():
            return
        ev = PhoneEvent(
            type=PhoneEventType.MODE_REQUEST,
            data={"mode": mode_val.strip()},
            timestamp=now_ts,
        )
    elif raw_type == PhoneEventType.GUARD_CONFIRM.value:
        preset_val = raw_data.get("preset", None)
        if preset_val is not None and not isinstance(preset_val, str):
            return
        ev = PhoneEvent(
            type=PhoneEventType.GUARD_CONFIRM,
            data={"preset": preset_val},
            timestamp=now_ts,
        )
    elif raw_type == PhoneEventType.REAIM.value:
        ev = PhoneEvent(
            type=PhoneEventType.REAIM,
            data={},
            timestamp=now_ts,
        )
    else:
        return

    with _lock:
        _events_queue.append(ev)


def poll_events() -> list[PhoneEvent]:
    global _latest_joystick
    with _lock:
        out: list[PhoneEvent] = list(_events_queue)
        _events_queue.clear()
        if _latest_joystick is not None:
            out.append(_latest_joystick)
            _latest_joystick = None
    out.sort(key=lambda e: e.timestamp)
    return out


# ───────── من main إلى الجوال (كلها idempotent) ─────────

def set_mode(mode: str) -> None:
    global _mode, _last_main_update_ts
    if not isinstance(mode, str):
        return
    with _lock:
        _last_main_update_ts = time.monotonic()
        if _mode != mode:
            _mode = mode


def set_phase(phase: str | None) -> None:
    global _phase, _last_main_update_ts
    if phase is not None and not isinstance(phase, str):
        return
    with _lock:
        _last_main_update_ts = time.monotonic()
        if _phase != phase:
            _phase = phase


def set_alert(kind: str, azimuth_deg: float | None = None) -> None:
    global _alert, _last_main_update_ts
    if not isinstance(kind, str) or not kind.strip():
        return
    norm_az: float | None = None
    clock_val: int | None = None
    if azimuth_deg is not None:
        try:
            az_f = float(azimuth_deg)
            if np.isfinite(az_f):
                norm_az = round(az_f % 360.0, 2)
                clock_val = int(az_to_clock(norm_az))
        except (TypeError, ValueError):
            norm_az = None
            clock_val = None

    new_alert = {
        "active": True,
        "kind": kind.strip(),
        "azimuth_deg": norm_az,
        "clock": clock_val,
    }
    with _lock:
        _last_main_update_ts = time.monotonic()
        if _alert != new_alert:
            _alert = new_alert


def clear_alert() -> None:
    global _alert, _last_main_update_ts
    cleared = {
        "active": False,
        "kind": None,
        "azimuth_deg": None,
        "clock": None,
    }
    with _lock:
        _last_main_update_ts = time.monotonic()
        if _alert != cleared:
            _alert = cleared


def set_squad(peers: list[SquadPeer]) -> None:
    global _squad, _last_main_update_ts
    serialized: list[dict[str, Any]] = []
    if isinstance(peers, (list, tuple)):
        for p in peers:
            if isinstance(p, SquadPeer):
                serialized.append({
                    "id": p.id,
                    "online": bool(p.online),
                    "alert": p.alert,
                    "mode": p.mode,
                    "rssi": p.rssi,
                })
            elif isinstance(p, dict):
                serialized.append({
                    "id": p.get("id"),
                    "online": bool(p.get("online", False)),
                    "alert": p.get("alert"),
                    "mode": p.get("mode"),
                    "rssi": p.get("rssi"),
                })

    with _lock:
        _last_main_update_ts = time.monotonic()
        if _squad != serialized:
            _squad = serialized


def push_snapshot(frame: np.ndarray, caption: str = "", azimuth_deg: float | None = None) -> None:
    global _last_main_update_ts, _snap_pending_item
    with _lock:
        _last_main_update_ts = time.monotonic()

    if frame is None or not isinstance(frame, np.ndarray) or frame.size == 0:
        return

    _ensure_workers_started()
    az_str = ""
    if azimuth_deg is not None:
        try:
            az_val = float(azimuth_deg) % 360.0
            clk = int(az_to_clock(az_val))
            az_str = f" [{clk} o'clock / {az_val:.0f}°]"
        except (TypeError, ValueError):
            pass

    full_caption = f"{caption}{az_str}".strip()
    time_str = time.strftime("%H:%M:%S")
    frame_copy = frame.copy()

    with _snap_pending_cond:
        _snap_pending_item = (frame_copy, full_caption, time_str)
        _snap_pending_cond.notify()


def push_frame(frame: np.ndarray) -> None:
    global _last_main_update_ts, _latest_raw_frame
    with _lock:
        _last_main_update_ts = time.monotonic()

    if frame is None or not isinstance(frame, np.ndarray) or frame.size == 0:
        return

    with _stream_clients_lock:
        has_clients = _active_stream_clients > 0

    if not has_clients:
        return

    _ensure_workers_started()
    frame_copy = frame.copy()
    with _raw_frame_cond:
        _latest_raw_frame = (frame_copy, time.monotonic())
        _raw_frame_cond.notify()


def set_status(**fields: Any) -> None:
    global _status_fields, _last_main_update_ts
    cleaned: dict[str, Any] = {}
    for k, v in fields.items():
        if isinstance(v, (bool, int, float, str)) or v is None:
            cleaned[k] = v
        else:
            cleaned[k] = str(v)

    with _lock:
        _last_main_update_ts = time.monotonic()
        if _status_fields != cleaned:
            _status_fields = cleaned


# ───────── مسارات HTTP الداخلية ─────────

@app.get("/")
def index() -> str:
    try:
        return render_template("index.html")
    except Exception:
        return "FALCON EYE UI ERROR", 500


@app.get("/api/status")
def api_status():
    try:
        now_mono = time.monotonic()
        with _lock:
            age_ms = int(max(0.0, (now_mono - _last_main_update_ts) * 1000.0))
            snap_seq = int(_snap_latest["seq"])
            snap_payload = (
                {
                    "seq": snap_seq,
                    "url": _snap_latest["url"],
                    "caption": _snap_latest["caption"],
                    "time": _snap_latest["time"],
                }
                if snap_seq > 0
                else None
            )
            payload = {
                "api": API_VERSION,
                "age_ms": age_ms,
                "mode": _mode,
                "phase": _phase,
                "alert": dict(_alert),
                "snapshot": snap_payload,
                "stream": {
                    "live": False,
                    "url": "/stream.mjpg",
                },
                "squad": [dict(p) for p in _squad],
                "status": dict(_status_fields),
            }

        with _encoded_frame_lock:
            if _latest_encoded_jpeg is not None:
                _, enc_frame_ts = _latest_encoded_jpeg
                payload["stream"]["live"] = (now_mono - enc_frame_ts) <= STREAM_STALE_SEC

        return jsonify(payload)
    except Exception:
        return jsonify({
            "api": API_VERSION,
            "age_ms": 9999,
            "mode": "STANDBY",
            "phase": None,
            "alert": {"active": False, "kind": None, "azimuth_deg": None, "clock": None},
            "snapshot": None,
            "stream": {"live": False, "url": "/stream.mjpg"},
            "squad": [],
            "status": {},
        }), 200


@app.get("/api/snapshot/<int:seq>.jpg")
def api_snapshot(seq: int):
    try:
        with _lock:
            cur_seq = int(_snap_latest["seq"])
            jpeg_bytes = _snap_latest["jpeg_bytes"]
        if jpeg_bytes is None or seq != cur_seq:
            return ("Snapshot not available", 404)
        return Response(
            jpeg_bytes,
            mimetype="image/jpeg",
            headers={"Cache-Control": "no-store, max-age=0"},
        )
    except Exception:
        return ("Snapshot error", 500)


@app.get("/stream.mjpg")
def stream_mjpg():
    _ensure_workers_started()

    def _mjpeg_generator():
        global _active_stream_clients
        with _stream_clients_lock:
            _active_stream_clients += 1

        last_sent_ts = -1.0
        try:
            while not _stop_event.is_set():
                jpeg_data = None
                frame_ts = -1.0
                with _encoded_frame_lock:
                    if _latest_encoded_jpeg is not None:
                        jpeg_data, frame_ts = _latest_encoded_jpeg

                if jpeg_data is not None and frame_ts != last_sent_ts:
                    if (time.monotonic() - frame_ts) <= STREAM_STALE_SEC:
                        last_sent_ts = frame_ts
                        yield (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            b"Cache-Control: no-store\r\n\r\n"
                            + jpeg_data
                            + b"\r\n"
                        )
                time.sleep(1.0 / max(1, STREAM_FPS))
        except GeneratorExit:
            pass
        except Exception:
            pass
        finally:
            with _stream_clients_lock:
                _active_stream_clients = max(0, _active_stream_clients - 1)

    return Response(
        _mjpeg_generator(),
        mimetype="multipart/x-mixed-replace; boundary=frame",
        headers={
            "Cache-Control": "no-store, no-cache, must-revalidate, max-age=0",
            "Pragma": "no-cache",
        },
    )


@app.post("/api/event")
def api_event():
    try:
        body = request.get_json(silent=True)
        if not isinstance(body, dict):
            return jsonify({"ok": False}), 400
        _record_phone_event(body.get("type"), body.get("data"))
        return jsonify({"ok": True}), 200
    except Exception:
        return jsonify({"ok": False}), 400