"""Offline voice subsystem implementation for voice_api.py / voice_phrases.py.

The public API is implemented here.  The contract modules are intentionally kept
separate and unchanged.  All speech-engine work is confined to the audio worker
thread; microphone recognition runs in its own thread and posts events back to
that worker so the public callback always runs on the audio worker.
"""
from __future__ import annotations

import hashlib
import io
import json
import os
import queue
import re
import sys
import tempfile
import threading
import time
import wave
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import numpy as np
import sounddevice as sd
import pygame
import pyttsx3
from vosk import Model, KaldiRecognizer

# استدعاء مكتبة لوحة المفاتيح المدمجة في ويندوز لزر الطوارئ الفوري
if os.name == "nt":
    import msvcrt

# تهيئة مشغل الصوت بزمن تأخير منخفض جداً (< 10ms) لتشغيل تنبيهات WAV الفورية
pygame.mixer.pre_init(44100, -16, 1, 512)
pygame.mixer.init()

# تهيئة محرك النطق المحلي الأوفلاين (pyttsx3)
tts_engine = pyttsx3.init()
tts_engine.setProperty("rate", 160)
tts_engine.setProperty("volume", 1.0)

# =====================================================================
# 1. رموز الأوامر القياسية (Command Enum IDs) وقاموس الأوامر الإنجليزية
# =====================================================================
class CommandID(str, Enum):
    SET_MODE_A = "SET_MODE_A"           # Mode A: Sky Shield (Anti-Drone)
    SET_MODE_B = "SET_MODE_B"           # Mode B: Blind-Spot Guard
    SET_MODE_C = "SET_MODE_C"           # Mode C: Tactical Periscope
    SET_MODE_D = "SET_MODE_D"           # Mode D: Standby / Sleep Mode

    QUERY_TIME = "QUERY_TIME"           # Query current time
    QUERY_VITALS = "QUERY_VITALS"       # Query soldier vitals (Heart rate & Temp)

    EMERGENCY_OFF = "SET_MODE_D"        # Emergency Kill-Switch OFF
    EMERGENCY_ON = "EMERGENCY_RESUME"   # Emergency Resume ON

# قاموس المطابقة (Intent Mapper): فقط هذه العبارات هي التي ستظهر في التيرمنال وتُنطق
INTENT_MAPPER = {
    # Mode A: Anti-Drone / Sky Shield
    "tracking": CommandID.SET_MODE_A,

    # Mode B: Blind-Spot Guard
    "mode two": CommandID.SET_MODE_B,

    # Mode C: Tactical Periscope

    "mode three": CommandID.SET_MODE_C,

    # Mode D: Standby & Power Saving
  
    "standby": CommandID.SET_MODE_D,

    # Status Queries (Time & Vitals)

    "show time": CommandID.QUERY_TIME,
    "health": CommandID.QUERY_VITALS,

}

ALLOWED_GRAMMAR = list(INTENT_MAPPER.keys()) + ["[unk]"]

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

init_warning_sounds()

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
    pygame.mixer.stop()
    clear_audio_queue()

def play_wav_alert(sound_key):
    """تشغيل ملف WAV الفوري عبر السماعة"""
    if not system_running:
        return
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

    try:
        # الطريقة المباشرة المتزامنة على ويندوز (تضمن النطق في كل مرة 100%)
        if hasattr(tts_engine, "proxy") and hasattr(tts_engine.proxy, "_driver") and hasattr(tts_engine.proxy._driver, "_tts"):
            tts_engine.proxy._driver._tts.Speak(text, 0)
        else:
            # بديل قياسي لأنظمة Linux / Raspberry Pi
            pyttsx3._activeEngines.clear()
            eng = pyttsx3.init()
            eng.setProperty("rate", 160)
            eng.say(text)
            eng.runAndWait()
            eng.stop()
    except Exception:
        try:
            pyttsx3._activeEngines.clear()
            eng = pyttsx3.init()
            eng.setProperty("rate", 160)
            eng.say(text)
            eng.runAndWait()
        except Exception as err:
            print(f"   [TTS Error]: {err}")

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

def start_voice_module(main_callback=on_voice_message_received):
    """Start continuous offline English voice recognition & emergency listener"""
    model_path = "model_en"
    samplerate = 16000

    if not os.path.exists(model_path):
        print("Error: 'model_en' folder not found. Please download the English Vosk model.")
        sys.exit(1)

    print("Loading Offline English Voice Model (Vosk)...")
    model = Model(model_path)
    grammar = json.dumps(ALLOWED_GRAMMAR)
    recognizer = KaldiRecognizer(model, samplerate, grammar)

    with sd.RawInputStream(samplerate=samplerate, blocksize=4000, dtype="int16",
                           channels=1, callback=audio_callback):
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
            while True:
                kb_action = check_keyboard_emergency(main_callback)
                if kb_action == "EXIT":
                    print("\nSystem terminated via keyboard.")
                    break
                elif kb_action == "TOGGLED":
                    recognizer.Reset()
                    continue
                # Commands may be spoken with a leading wake word or natural
                # filler; match the final contiguous phrase to avoid false intents.
                start = len(tokens) - len(phrase_tokens)
                if tokens[start:] != phrase_tokens:
                    continue
                wake_before = WAKE_WORD.lower() in tokens[:start]
                needs_wake = bool(spec.get("needs_wake_word", False))
                candidate = (len(phrase_tokens), command, (not needs_wake or wake_before))
                if best is None or candidate[0] > best[0]:
                    best = candidate
        if best is None:
            return

        _, command, wake_ok = best
        if confidence < MIN_CONFIDENCE or not wake_ok:
            with self.lock:
                self.stats["commands_rejected"] += 1
            return
        now = time.monotonic()
        with self.lock:
            last = self.last_command.get(command)
            if last is not None and (now - last) * 1000.0 < COMMAND_COOLDOWN_MS:
                self.stats["commands_rejected"] += 1
                return
            self.last_command[command] = now
            self.stats["commands_accepted"] += 1
        self._queue_event(self._event(VoiceEventType.COMMAND, command=command,
                                      confidence=max(0.0, min(1.0, confidence))))

    def _mic_main(self) -> None:
        model = None
        recognizer = None
        model_failed = False
        if self.config.backend == "null" or not self.config.enable_listening:
            with self.lock:
                self.mic_initialized = True
                self.mic_ok = False
            self._maybe_ready()
            while not self.stop_event.wait(0.1):
                pass
            return

        if Model is None or KaldiRecognizer is None:
            self._emit_fault("MODEL")
            model_failed = True
        else:
            model_path = Path(self.config.model_path)
            if not model_path.is_dir():
                self._emit_fault("MODEL")
                model_failed = True
            else:
                try:
                    model = Model(str(model_path))
                    grammar = self._grammar_phrases()
                    oov = self._check_model_vocabulary(model_path, grammar)
                    if oov:
                        self._emit_fault("MODEL")
                        _debug("Vosk vocabulary is missing:", ", ".join(oov))
                        model_failed = True
                    else:
                        recognizer = KaldiRecognizer(model, _MIC_RATE, json.dumps(grammar))
                        recognizer.SetWords(True)
                except Exception as exc:
                    self._emit_fault("MODEL")
                    _debug("Vosk model initialization failed:", exc)
                    model_failed = True

        if model_failed:
            with self.lock:
                self.mic_initialized = True
                self.mic_ok = False
            self._maybe_ready()
            while not self.stop_event.wait(0.1):
                pass
            return

        with self.lock:
            self.mic_initialized = True
        self._maybe_ready()

        while not self.stop_event.is_set():
            with self.lock:
                should_listen = self.enabled and self.listening
            if not should_listen:
                with self.lock:
                    self.mic_ok = False
                self.mic_reset_event.set()
                self.stop_event.wait(0.1)
                continue
            if sd is None:
                self._emit_fault("MIC")
                with self.lock:
                    self.mic_ok = False
                self.stop_event.wait(5.0)
                continue

            try:
                device = self.config.input_device
                with sd.RawInputStream(samplerate=_MIC_RATE, blocksize=4000, dtype="int16",
                                       channels=1, device=device, callback=self._mic_callback):
                    with self.lock:
                        self.mic_ok = True
                    self._clear_fault("MIC")
                    self.mic_reset_event.set()
                    while not self.stop_event.is_set():
                        with self.lock:
                            still_enabled = self.enabled and self.listening
                        if not still_enabled:
                            break
                        if self.mic_reset_event.is_set() or self._mic_muted():
                            self.mic_reset_event.clear()
                            try:
                                recognizer.Reset()
                            except Exception:
                                pass
                            while True:
                                try:
                                    self.mic_audio_queue.get_nowait()
                                except queue.Empty:
                                    break
                            self.stop_event.wait(0.01)
                            continue
                        try:
                            audio = self.mic_audio_queue.get(timeout=0.05)
                        except queue.Empty:
                            continue
                        if self._mic_muted():
                            self.mic_reset_event.set()
                            continue
                        try:
                            if recognizer.AcceptWaveform(audio):
                                self._handle_recognized(recognizer)
                        except Exception as exc:
                            _debug("Vosk recognition error:", exc)
                            self.mic_reset_event.set()
            except Exception as exc:
                with self.lock:
                    self.mic_ok = False
                self._emit_fault("MIC")
                _debug("microphone open/read failed:", exc)
                self.stop_event.wait(5.0)
        with self.lock:
            self.mic_ok = False


_ENGINE = _VoiceSystem()


def start(on_event, config: Optional[VoiceConfig] = None) -> bool:
    """Start the audio subsystem asynchronously and return immediately."""
    return _ENGINE.start(on_event, config)


def stop() -> None:
    _ENGINE.stop()


def announce(*, phrase: Optional[PhraseID] = None, args: Optional[dict] = None,
             tone: Optional[Tone] = None, tone_ms: Optional[int] = None,
             volume: Optional[float] = None, priority: Priority = Priority.NORMAL,
             interrupt: bool = False, ttl_ms: int = 3000, key: Optional[str] = None,
             repeat: int = 1, gap_ms: int = 350) -> Optional[int]:
    return _ENGINE.announce(phrase=phrase, args=args, tone=tone, tone_ms=tone_ms,
                            volume=volume, priority=priority, interrupt=interrupt,
                            ttl_ms=ttl_ms, key=key, repeat=repeat, gap_ms=gap_ms)


def cancel(msg_id: int) -> bool:
    return _ENGINE.cancel(msg_id)


def cancel_all(max_priority: Optional[Priority] = None) -> int:
    return _ENGINE.cancel_all(max_priority)


def set_enabled(enabled: bool) -> None:
    _ENGINE.set_enabled(enabled)


def set_master_volume(volume: float) -> None:
    _ENGINE.set_master_volume(volume)


def set_listening(enabled: bool) -> None:
    _ENGINE.set_listening(enabled)


def is_busy() -> bool:
    return _ENGINE.is_busy()


def get_state():
    return _ENGINE.get_state()


def get_stats():
    return _ENGINE.get_stats()


def list_audio_devices() -> list[AudioDevice]:
    return _ENGINE.list_audio_devices()


__all__ = [
    "start", "stop", "announce", "cancel", "cancel_all", "set_enabled",
    "set_master_volume", "set_listening", "is_busy", "get_state", "get_stats",
    "list_audio_devices", "TTSBackend",
]
