import os
import sys
import io
import time
import json
import queue
import wave
import threading
import itertools
import hashlib
from datetime import datetime
import numpy as np
import sounddevice as sd
import pygame
import pyttsx3
from vosk import Model, KaldiRecognizer

from voice_phrases import (
    CommandID, INTENT_MAPPER, ALLOWED_GRAMMAR,
    Tone, Priority, PhraseID, TONE_FREQUENCY_HZ,
    PHRASE_DICT_VERSION, render_phrase, cacheable_phrases,
)

# استدعاء مكتبة لوحة المفاتيح المدمجة في ويندوز لزر الطوارئ الفوري
if os.name == "nt":
    import msvcrt

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CACHE_DIR = os.path.join(BASE_DIR, "voice_cache")
TTS_RATE = 160
ENGINE_NAME = "sapi5" if os.name == "nt" else "pyttsx3"

# حالة العتاد: تُهيّأ عند أول حاجة فعلية للصوت (لا عند الاستيراد)
tts_engine = None
_hardware_ready = False
_null_backend = False
_output_device = None
_voice_id = ""

# أحداث تُرسل إلى callback المستخدم (تُضبط من voice_api.start)
_event_sink = None

def set_event_sink(sink_fn):
    global _event_sink
    _event_sink = sink_fn

def _emit_event(event):
    sink = _event_sink
    if sink is not None:
        try:
            sink(event)
        except Exception as err:
            print(f"[Event Sink Error]: {err}")

def _dbg(message):
    if os.environ.get("VOICE_DEBUG") == "1":
        print(message)

# =====================================================================
# 1. الحالة العامة للنظام (تُقرأ من بقية الأقسام)
# =====================================================================
# حالة تشغيل النظام (True = Active, False = Emergency Stopped)
system_running = True

# قراءات الجندي الصحية (يتم تحديثها من الكود الرئيسي Main)
soldier_vitals = {
    "heart_rate": 78,     # bpm
    "skin_temp": 36.8     # Celsius
}

# =====================================================================
# 2. توليد وتحميل نغمات التحذير بصيغة WAV في الذاكرة (< 10ms Latency)
# =====================================================================
SOUND_EFFECTS = {}

def _create_memory_wav(samples, fs=44100):
    """إنشاء ملف WAV قياسي في الذاكرة العشوائية مباشرة لسرعة استجابة فورية"""
    buf = io.BytesIO()
    with wave.open(buf, "wb") as wav_file:
        wav_file.setnchannels(1)
        wav_file.setsampwidth(2)
        wav_file.setframerate(fs)
        pcm_data = (np.clip(samples, -1.0, 1.0) * 32767).astype(np.int16)
        wav_file.writeframes(pcm_data.tobytes())
    buf.seek(0)
    return pygame.mixer.Sound(file=buf)

def init_warning_sounds():
    fs = 44100
    # 1. صافرة إنذار الدرون (Mode A)
    t1 = np.linspace(0, 0.16, int(fs * 0.16), False)
    siren = np.concatenate([0.7 * np.sin(2 * np.pi * 1300 * t1),
                            0.7 * np.sin(2 * np.pi * 900 * t1)] * 3)
    SOUND_EFFECTS["DRONE_SIREN"] = _create_memory_wav(siren, fs)

    # 2. نغمة تنبيه تكتيكية منخفضة لكشف التسلل الخلفي (Mode B)
    t2 = np.linspace(0, 0.12, int(fs * 0.12), False)
    whisper_tone = np.concatenate([0.25 * np.sin(2 * np.pi * 320 * t2),
                                   np.zeros(int(fs * 0.06)),
                                   0.25 * np.sin(2 * np.pi * 320 * t2)])
    SOUND_EFFECTS["TACTICAL_LOW"] = _create_memory_wav(whisper_tone, fs)

    # 3. تنبيه صوتي خفيف عند دخول هدف مربع الكشف (Mode C)
    t3 = np.linspace(0, 0.08, int(fs * 0.08), False)
    scope_beep = 0.35 * np.sin(2 * np.pi * 880 * t3)
    SOUND_EFFECTS["SCOPE_BEEP"] = _create_memory_wav(scope_beep, fs)

    # 4. إنذار طارئ لكسر السكون عند وصول تحذير من الفرقة (Mode D)
    t4 = np.linspace(0, 0.1, int(fs * 0.1), False)
    sos_alarm = np.concatenate([0.8 * np.sin(2 * np.pi * 1500 * t4),
                                np.zeros(int(fs * 0.05))] * 4)
    SOUND_EFFECTS["SQUAD_SOS"] = _create_memory_wav(sos_alarm, fs)


def init_audio_hardware(output_device=None):
    global tts_engine, _hardware_ready, _output_device

    _output_device = output_device

    print("[AUDIO 1] Initializing pygame...", flush=True)
    pygame.mixer.pre_init(44100, -16, 1, 512)

    if isinstance(output_device, str):
        pygame.mixer.init(devicename=output_device)
    else:
        pygame.mixer.init()

    print("[AUDIO 2] Pygame initialized.", flush=True)

    print("[AUDIO 3] Initializing pyttsx3...", flush=True)
    tts_engine = pyttsx3.init()

    print("[AUDIO 4] pyttsx3 initialized.", flush=True)

    tts_engine.setProperty("rate", TTS_RATE)
    tts_engine.setProperty("volume", 1.0)

    print("[AUDIO 5] Creating warning sounds...", flush=True)
    init_warning_sounds()

    print("[AUDIO 6] Hardware ready.", flush=True)
    _hardware_ready = True


def _ensure_hardware():
    """تهيئة العتاد عند أول حاجة إليه، إلا في وضع null"""
    if _hardware_ready or _null_backend:
        return
    try:
        init_audio_hardware(_output_device)
    except Exception as err:
        print(f"   [Audio Init Error]: {err}")
        _emit_event({"type": "FAULT", "component": "audio", "error": str(err)})

def enable_null_backend():
    """وضع الاختبار: بلا أي جهاز صوت"""
    global _null_backend
    _null_backend = True

def shutdown_hardware():
    global _hardware_ready
    if _hardware_ready:
        try:
            pygame.mixer.stop()
            pygame.mixer.quit()
        except Exception:
            pass
        _hardware_ready = False
    _SOUND_FILE_CACHE.clear()
    _TONE_CACHE.clear()

def list_audio_devices():
    """قائمة أجهزة الصوت المتاحة (رقم الجهاز هو index)"""
    devices = []
    for index, info in enumerate(sd.query_devices()):
        devices.append({
            "index": index,
            "name": info["name"],
            "max_input_channels": info["max_input_channels"],
            "max_output_channels": info["max_output_channels"],
        })
    return devices

# =====================================================================
# 3. دوال النطق الإنجليزي المصلحة والتحذيرات القادمة من (Main -> Speaker)
# =====================================================================
audio_queue = queue.Queue()
audio_output_lock = threading.Lock()
def clear_audio_queue():
    """تفريغ طابور الميكروفون لمنع النظام من سماع صدى صوته"""
    while not audio_queue.empty():
        try:
            audio_queue.get_nowait()
        except queue.Empty:
            break

def stop_all_audio_immediately():
    """قطع كافة الأصوات والصافرات الجارية فوراً عند ضغط زر الطوارئ"""
    if _hardware_ready:
        pygame.mixer.stop()
    clear_audio_queue()
    _drain_announcements()

def play_wav_alert(sound_key):
    """تشغيل ملف WAV الفوري عبر السماعة"""
    if not system_running:
        return
    _ensure_hardware()
    if sound_key in SOUND_EFFECTS:
        channel = SOUND_EFFECTS[sound_key].play()
        while channel.get_busy():
            if not system_running:
                stop_all_audio_immediately()
                break
            pygame.time.wait(5)

def speak_tts(text, force_speak=False):
    """
    نطق الرسائل بالإنجليزية أوفلاين في كل مرة دون توقف بعد الأمر الأول
    (تتجاوز مشكلة تعليق حلقة runAndWait في ويندوز مع بقاء الميكروفون يعمل)
    """
    if not system_running and not force_speak:
        return

    print(f"   [Audio Out -> Speaker]: {text}")

    _ensure_hardware()
    if not _hardware_ready:
        return

    try:
        # الطريقة المباشرة المتزامنة على ويندوز (تضمن النطق في كل مرة 100%)
        if hasattr(tts_engine, "proxy") and hasattr(tts_engine.proxy, "_driver") and hasattr(tts_engine.proxy._driver, "_tts"):
            tts_engine.proxy._driver._tts.Speak(text, 0)
        else:
            # بديل قياسي لأنظمة Linux / Raspberry Pi
            pyttsx3._activeEngines.clear()
            eng = pyttsx3.init()
            eng.setProperty("rate", TTS_RATE)
            eng.say(text)
            eng.runAndWait()
            eng.stop()
    except Exception:
        try:
            pyttsx3._activeEngines.clear()
            eng = pyttsx3.init()
            eng.setProperty("rate", TTS_RATE)
            eng.say(text)
            eng.runAndWait()
        except Exception as err:
            print(f"   [TTS Error]: {err}")
            _emit_event({"type": "FAULT", "component": "tts", "error": str(err)})

    # تفريغ ما التقطه الميكروفون أثناء تحدث السماعة
    clear_audio_queue()

def send_audio_warning(warning_type, direction_label="North East", azimuth_deg=45):
    """تشغيل التحذير بشكل متسلسل لمنع تداخل الأصوات."""
    if not system_running:
        print("[Muted Alert]: System is currently disabled by Emergency Switch.")
        return

    # يمنع تشغيل أكثر من تحذير صوتي في الوقت نفسه.
    with audio_output_lock:
        if not system_running:
            return
        _send_audio_warning_locked(warning_type, direction_label, azimuth_deg)


def _send_audio_warning_locked(warning_type, direction_label, azimuth_deg):
    w_type = warning_type.upper()
    print(f"\n[Warning Received from Main]: Type={w_type} | Direction={direction_label} | Angle={azimuth_deg}")

    if w_type in ("DRONE", "MODE_A_DRONE"):
        play_wav_alert("DRONE_SIREN")
        speak_tts(f"Warning! Drone detected, angle {azimuth_deg} degrees, {direction_label}")

    elif w_type in ("MOTION", "MODE_B_BLINDSPOT"):
        play_wav_alert("TACTICAL_LOW")
        speak_tts(f"Alert! Rear motion detected, direction {direction_label}")

    elif w_type in ("TARGET", "MODE_C_TARGET"):
        print("   [Audio Out -> Speaker]: Tactical Scope Beep (Target in Box)")
        play_wav_alert("SCOPE_BEEP")
        clear_audio_queue()

    elif w_type in ("SOS", "MODE_D_SQUAD_SOS"):
        play_wav_alert("SQUAD_SOS")
        speak_tts(f"Emergency alert from squad! Threat at angle {azimuth_deg} degrees")

def activate_mode_from_main(mode_name):
    """[تُستدعى من الكود الرئيسي Main] لتفعيل أي نمط برمجياً ('A', 'B', 'C', 'D')"""
    if not system_running:
        return
    mode_map = {
        "A": CommandID.SET_MODE_A, "MODE_A": CommandID.SET_MODE_A,
        "B": CommandID.SET_MODE_B, "MODE_B": CommandID.SET_MODE_B,
        "C": CommandID.SET_MODE_C, "MODE_C": CommandID.SET_MODE_C,
        "D": CommandID.SET_MODE_D, "MODE_D": CommandID.SET_MODE_D,
    }
    cmd_id = mode_map.get(mode_name.upper())
    if cmd_id:
        event = {
            "source": "MAIN_CODE",
            "cmd_id": cmd_id.value,
            "timestamp": int(time.time())
        }
        print(f"\n[Mode Change from Main]: Activating Mode {mode_name}")
        on_voice_message_received(event)

def update_vitals_from_main(heart_rate, skin_temp):
    """[تُستدعى من الكود الرئيسي Main] لتحديث قيم النبض والحرارة القادمة من MCU 1"""
    soldier_vitals["heart_rate"] = heart_rate
    soldier_vitals["skin_temp"] = skin_temp

# =====================================================================
# 4. دالة زر الطوارئ من الكيبورد (تشغيل / إطفاء النظام فوراً)
# =====================================================================
def toggle_emergency_power(callback_fn):
    """Toggle system ON/OFF immediately via keyboard Space or 'S' key"""
    global system_running
    system_running = not system_running

    if not system_running:
        stop_all_audio_immediately()
        print("\n" + "!" * 60)
        print("   [KEYBOARD EMERGENCY]: System Suspended & Hardware Disabled (OFF)")
        print("   (Press SPACE or 'S' to resume system operation)")
        print("!" * 60)

        emergency_event = {
            "source": "KEYBOARD_EMERGENCY",
            "cmd_id": CommandID.EMERGENCY_OFF.value,
            "status": "SYSTEM_OFF",
            "timestamp": int(time.time())
        }
        callback_fn(emergency_event)
        speak_tts("Emergency stop. System disabled.", force_speak=True)

    else:
        clear_audio_queue()
        print("\n" + "=" * 60)
        print("   [KEYBOARD EMERGENCY]: System Resumed and Active (ON)")
        print("=" * 60)

        resume_event = {
            "source": "KEYBOARD_EMERGENCY",
            "cmd_id": CommandID.EMERGENCY_ON.value,
            "status": "SYSTEM_ON",
            "timestamp": int(time.time())
        }
        callback_fn(resume_event)
        speak_tts("System resumed and active.", force_speak=True)

def set_system_enabled(enabled, callback_fn):
    """تفعيل/إيقاف النظام برمجياً بنفس مسار زر الطوارئ (يُستدعى من voice_api.set_enabled)"""
    if bool(enabled) == system_running:
        return False
    toggle_emergency_power(callback_fn)
    return True

def check_keyboard_emergency(callback_fn):
    """Non-blocking keyboard listener for emergency toggle & exit"""
    if os.name == "nt" and msvcrt.kbhit():
        key = msvcrt.getch()
        if key in (b" ", b"s", b"S"):
            toggle_emergency_power(callback_fn)
            return "TOGGLED"
        elif key in (b"\x1b", b"q", b"Q"):
            return "EXIT"
    return None

# =====================================================================
# 5. قسم استقبال الأوامر الصوتية وتوليد الحدث الموحد (Vosk -> Main)
# =====================================================================
def on_voice_message_received(event):
    """Handle recognized voice event and speak English confirmation"""
    print(f"   [Generated SYSTEM_EVENT -> Main]: {json.dumps(event)}")

    if event.get("source") == "KEYBOARD_EMERGENCY":
        return

    try:
        cmd_id = CommandID(event["cmd_id"])
    except (KeyError, ValueError):
        return

    if cmd_id == CommandID.SET_MODE_A:
        speak_tts("Command received. Mode Alpha, Sky Shield activated.")
    elif cmd_id == CommandID.SET_MODE_B:
        speak_tts("Command received. Mode Bravo, Blind Spot Guard activated.")
    elif cmd_id == CommandID.SET_MODE_C:
        speak_tts("Command received. Mode Charlie, Tactical Periscope activated.")
    elif cmd_id == CommandID.SET_MODE_D:
        speak_tts("Command received. Standby mode activated.")
    elif cmd_id == CommandID.QUERY_TIME:
        now = datetime.now()
        speak_tts(f"The time is {now.strftime('%I:%M %p')}")
    elif cmd_id == CommandID.QUERY_VITALS:
        hr = soldier_vitals["heart_rate"]
        temp = soldier_vitals["skin_temp"]
        speak_tts(f"Heart rate is {hr} beats per minute, skin temperature is {temp} degrees.")

def route_command(event):
    """المسار الموحد لكل الأحداث الصادرة من الاستماع والطوارئ: نطق التأكيد ثم إرسال الحدث للمستخدم"""
    with audio_output_lock:
        on_voice_message_received(event)
    _emit_event(event)

def audio_callback(indata, frames, time_info, status):
    if status:
        print(status, file=sys.stderr)
    if system_running:
        audio_queue.put(bytes(indata))

def parse_vosk_message(vosk_json_str, callback_fn=on_voice_message_received):
    """
    فلترة صارمة: لا يطبع أي شيء على التيرمنال ولا يخرج صوتاً
    إلا إذا كانت العبارة المنطوقة موجودة داخل قاموس INTENT_MAPPER
    """
    if not system_running:
        return

    vosk_raw_output = json.loads(vosk_json_str)
    raw_text = vosk_raw_output.get("text", "").strip()

    # إزالة رموز الكلمات غير المعروفة [unk] وتنظيف المسافات الزائدة
    clean_text = " ".join(raw_text.replace("[unk]", "").split())

    if not clean_text:
        return

    # البحث عن تطابق مع أوامر القاموس المعتمدة فقط
    matched_cmd_id = INTENT_MAPPER.get(clean_text)
    matched_phrase = clean_text if matched_cmd_id else None

    if not matched_cmd_id:
        for phrase, cid in INTENT_MAPPER.items():
            if phrase in clean_text:
                matched_cmd_id = cid
                matched_phrase = phrase
                break

    # لا يتم الطباعة على التيرمنال أو التوليد إلا إذا وُجد الأمر في القاموس فعلاً
    if matched_cmd_id:
        print(f"\n[Recognized Dictionary Command]: \"{matched_phrase}\"")
        system_event = {
            "source": "VOICE",
            "cmd_id": matched_cmd_id.value,
            "timestamp": int(time.time())
        }
        callback_fn(system_event)

def start_voice_module(main_callback=on_voice_message_received, model_path="model_en",
                       input_device=None, blocking=True, stop_event=None):
    """Start continuous offline English voice recognition & emergency listener"""
    samplerate = 16000

    if not os.path.exists(model_path):
        print("Error: 'model_en' folder not found. Please download the English Vosk model.")
        sys.exit(1)

    _ensure_hardware()
    print("Loading Offline English Voice Model (Vosk)...")
    model = Model(model_path)
    grammar = json.dumps(ALLOWED_GRAMMAR)
    recognizer = KaldiRecognizer(model, samplerate, grammar)
    stop_event = stop_event or threading.Event()

    args = (recognizer, main_callback, input_device, samplerate, stop_event)
    if blocking:
        _listen_loop(*args)
        return None

    thread = threading.Thread(target=_listen_loop, args=args, name="voice-listen", daemon=True)
    thread.start()
    return thread

def _listen_loop(recognizer, main_callback, input_device, samplerate, stop_event):
    try:
        stream = sd.RawInputStream(samplerate=samplerate, blocksize=4000, dtype="int16",
                                   channels=1, device=input_device, callback=audio_callback)
    except Exception as err:
        print(f"   [Mic Error]: {err}")
        _emit_event({"type": "FAULT", "component": "mic", "error": str(err)})
        return

    with stream:
        print("\n============================================================")
        print("   FALCON EYE - ENGLISH VOICE MODULE & STATE MACHINE READY")
        print("============================================================")
        print("• Mode A (Anti-Drone) : 'mode one'")
        print("• Mode B (Blind-Spot) : 'mode two'")
        print("• Mode C (Periscope)  : 'mode three'")
        print("• Mode D (Standby)    : 'standby'")
        print("• Status Queries      : 'time' |'health'")
        print("• [Emergency Switch]  : Press (SPACE) or (S) to Toggle System ON/OFF")
        print("• [Exit Program]      : Press (ESC) or (Q) to Quit\n")

        try:
            while not stop_event.is_set():
                kb_action = check_keyboard_emergency(main_callback)
                if kb_action == "EXIT":
                    print("\nSystem terminated via keyboard.")
                    _emit_event({"type": "EXIT_REQUESTED"})
                    break
                elif kb_action == "TOGGLED":
                    recognizer.Reset()
                    continue

                if not system_running:
                    time.sleep(0.05)
                    continue

                try:
                    data = audio_queue.get(timeout=0.05)
                except queue.Empty:
                    continue

                if recognizer.AcceptWaveform(data):
                    parse_vosk_message(recognizer.Result(), main_callback)
                    recognizer.Reset()

        except KeyboardInterrupt:
            print("\nVoice module stopped successfully.")

# =====================================================================
# 6. طابور الإعلانات (announce) والنغمات والعبارات المخزنة مؤقتاً
# =====================================================================
class Announcement:
    def __init__(self, tone, tone_ms, phrase, args, priority, ttl_ms, key, repeat):
        self.tone = tone
        self.tone_ms = tone_ms
        self.phrase = phrase
        self.args = dict(args or {})
        self.priority = priority
        self.key = key
        self.repeat = repeat
        self.cancelled = False
        self.expires_at = time.monotonic() + ttl_ms / 1000.0 if ttl_ms is not None else None

_announce_queue = queue.PriorityQueue()
_announce_seq = itertools.count()
_pending_by_key = {}
_pending_lock = threading.Lock()
_current_priority = None
_preempt_event = threading.Event()
_announcer_stop = threading.Event()
_announcer_thread = None
_TONE_CACHE = {}
_SOUND_FILE_CACHE = {}

def enqueue_announcement(item, interrupt=False):
    """إضافة إعلان للطابور دون انتظار التشغيل (غير حاجب)"""
    with _pending_lock:
        if item.key is not None:
            previous = _pending_by_key.get(item.key)
            if previous is not None:
                previous.cancelled = True
            _pending_by_key[item.key] = item

    if interrupt:
        current = _current_priority
        if current is not None and item.priority >= current:
            _preempt_event.set()

    _announce_queue.put((-int(item.priority), next(_announce_seq), item))

def _drain_announcements():
    with _pending_lock:
        _pending_by_key.clear()
    while True:
        try:
            _, _, item = _announce_queue.get_nowait()
        except queue.Empty:
            break
        item.cancelled = True

def _phrase_name(phrase):
    return getattr(phrase, "value", phrase)

def _sleep_interruptible(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if _preempt_event.is_set() or not system_running or _announcer_stop.is_set():
            return False
        time.sleep(0.005)
    return True

def _play_sound_interruptible(sound):
    channel = sound.play()
    while channel.get_busy():
        if _preempt_event.is_set() or not system_running or _announcer_stop.is_set():
            pygame.mixer.stop()
            return False
        pygame.time.wait(5)
    return True

def _tone_sound(tone, tone_ms):
    key = (tone.value, tone_ms)
    if key not in _TONE_CACHE:
        fs = 44100
        t = np.linspace(0, tone_ms / 1000.0, int(fs * tone_ms / 1000.0), False)
        samples = 0.7 * np.sin(2 * np.pi * TONE_FREQUENCY_HZ[tone] * t)
        _TONE_CACHE[key] = _create_memory_wav(samples, fs)
    return _TONE_CACHE[key]

def _play_tone(tone, tone_ms):
    if _null_backend:
        return _sleep_interruptible(tone_ms / 1000.0)
    return _play_sound_interruptible(_tone_sound(tone, tone_ms))

def _cache_path(text):
    raw = "|".join([text, f"rate={TTS_RATE}", _voice_id, PHRASE_DICT_VERSION, ENGINE_NAME])
    digest = hashlib.sha256(raw.encode("utf-8")).hexdigest()
    return os.path.join(CACHE_DIR, digest + ".wav")

def _cached_file(text):
    path = _cache_path(text)
    return path if os.path.exists(path) else None

def _load_sound_file(path):
    if path not in _SOUND_FILE_CACHE:
        _SOUND_FILE_CACHE[path] = pygame.mixer.Sound(path)
    return _SOUND_FILE_CACHE[path]
def build_phrase_cache():
    """Generate WAV cache files for predefined phrases."""
    global _voice_id

    _ensure_hardware()

    if not _hardware_ready:
        return

    os.makedirs(CACHE_DIR, exist_ok=True)

    try:
        _voice_id = str(tts_engine.getProperty("voice"))
    except Exception:
        _voice_id = ""

    print("[CACHE] Starting phrase cache generation...", flush=True)

    for phrase, args in cacheable_phrases():
        text = render_phrase(phrase, args)
        path = _cache_path(text)

        if os.path.exists(path) and os.path.getsize(path) > 0:
            continue

        try:
            print(f"[CACHE] Generating: {text}", flush=True)

            tts_engine.save_to_file(text, path)
            tts_engine.runAndWait()

            if not os.path.exists(path) or os.path.getsize(path) == 0:
                raise RuntimeError("Empty WAV produced")

            print(f"[CACHE] Saved: {path}", flush=True)

        except Exception as err:
            print(f"[Cache Error] {text}: {err}", flush=True)

            _emit_event({
                "type": "FAULT",
                "component": "cache",
                "error": str(err)
            })

            if os.path.exists(path) and os.path.getsize(path) == 0:
                os.remove(path)

    print("[CACHE] Phrase cache generation completed.", flush=True)


def _announcer_loop():
    global _current_priority
    while not _announcer_stop.is_set():
        try:
            _, _, item = _announce_queue.get(timeout=0.1)
        except queue.Empty:
            continue

        with _pending_lock:
            if item.key is not None and _pending_by_key.get(item.key) is item:
                del _pending_by_key[item.key]

        reason = None
        if item.cancelled:
            reason = "replaced"
        elif not system_running:
            reason = "disabled"
        elif item.expires_at is not None and time.monotonic() > item.expires_at:
            reason = "ttl_expired"
        if reason is not None:
            _emit_event({"type": "SKIPPED", "reason": reason,
                         "phrase": _phrase_name(item.phrase), "key": item.key})
            continue

        with audio_output_lock:
            _preempt_event.clear()
            _current_priority = item.priority
            try:
                for index in range(item.repeat):
                    if _preempt_event.is_set() or not system_running or _announcer_stop.is_set():
                        break
                    if index > 0 and not _sleep_interruptible(0.15):
                        break
                    _play_announcement_once(item)
            except Exception as err:
                print(f"   [Announce Error]: {err}")
                _emit_event({"type": "FAULT", "component": "announce", "error": str(err)})
            finally:
                _current_priority = None

def start_announcer():
    global _announcer_thread
    if _announcer_thread is not None and _announcer_thread.is_alive():
        return
    _announcer_stop.clear()
    _announcer_thread = threading.Thread(target=_announcer_loop, name="voice-announce", daemon=True)
    _announcer_thread.start()

def stop_announcer():
    _announcer_stop.set()
    if _announcer_thread is not None:
        _announcer_thread.join(timeout=2)
    _drain_announcements()

if __name__ == "__main__":
    init_audio_hardware()
    start_voice_module()
