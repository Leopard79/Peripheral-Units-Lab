"""Falcon Eye voice subsystem implementation for voice_api.py / voice_phrases.py v1.
All policy decisions (when/what to announce) belong to main.py.
"""
from __future__ import annotations

import hashlib
import json
import os
import queue
import re
import tempfile
import threading
import time
import wave
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np

import voice_api as api
from voice_phrases import (
    Tone, PhraseID, CommandID, TONE_SPECS, TONE_TO_SPEECH_GAP_MS,
    TTS_RATE_WPM, SENTENCE_GAP_MS, CLOCK_WORDS, PRONUNCIATION_OVERRIDES,
    PHRASES, PHRASE_ARGS, SPEECH_TARGET_RMS_DBFS, PEAK_LIMIT_DBFS,
    MASTER_VOLUME_DEFAULT, MASTER_VOLUME_MAX, MIC_MUTE_TAIL_MS,
    QUEUE_MAX_PENDING, WAKE_WORD, MIN_CONFIDENCE, COMMAND_COOLDOWN_MS,
    COMMANDS, PHRASES_VERSION,
)

try:
    import pygame
except Exception:
    pygame = None
try:
    import pyttsx3
except Exception:
    pyttsx3 = None
try:
    import sounddevice as sd
except Exception:
    sd = None
try:
    from vosk import Model, KaldiRecognizer
except Exception:
    Model = KaldiRecognizer = None

SAMPLE_RATE = 44100
MIC_RATE = 16000

@dataclass
class _Message:
    msg_id: int
    phrase: Optional[PhraseID]
    args: dict
    tone: Optional[Tone]
    tone_ms: Optional[int]
    volume: Optional[float]
    priority: api.Priority
    interrupt: bool
    expires_at: float
    key: Optional[str]
    repeat: int
    gap_ms: int
    created_at: float = field(default_factory=time.monotonic)
    cancelled: bool = False

class TTSBackend:
    """Small synthesis boundary; returns WAV bytes and is used only by the worker thread."""
    def __init__(self, engine):
        self.engine = engine

    def synthesize(self, text: str) -> bytes:
        fd, path = tempfile.mkstemp(suffix=".wav")
        os.close(fd)
        try:
            self.engine.save_to_file(text, path)
            self.engine.runAndWait()
            with open(path, "rb") as stream:
                return stream.read()
        finally:
            try: os.remove(path)
            except OSError: pass

class _VoiceRuntime:
    def __init__(self):
        self.lock = threading.RLock()
        self.cv = threading.Condition(self.lock)
        self.running = False
        self.ready = False
        self.enabled = True
        self.listening_requested = True
        self.mic_ok = False
        self.tts_ok = False
        self.audio_ok = False
        self.backend = "null"
        self.config = api.VoiceConfig()
        self.callback = None
        self.worker = None
        self.mic_thread = None
        self.stop_event = threading.Event()
        self.mic_stop = threading.Event()
        self.preempt = threading.Event()
        self.mic_mute_until = 0.0
        self.current: Optional[_Message] = None
        self.current_started = None
        self.queue_items: list[_Message] = []
        self.pending_keys: dict[str, int] = {}
        self.next_id = 1
        self.master_volume = MASTER_VOLUME_DEFAULT
        self.engine = None
        self.tts = None
        self.model = None
        self.cache_dir = Path("voice_cache")
        self.tone_cache = {}
        self.sound_cache = {}
        self.faults_active = set()
        self.last_fault_retry = 0.0
        self.last_command = {}
        self.stats = {k: 0 for k in (
            "announced", "played", "dropped_expired", "dropped_replaced",
            "dropped_cancelled", "dropped_disabled", "dropped_queue_full",
            "dropped_bad_args", "preempted", "commands_accepted",
            "commands_rejected", "faults")}
        self.max_queue_wait_ms = 0.0

    def emit(self, typ, **kwargs):
        cb = self.callback
        if cb is None:
            return
        event = api.VoiceEvent(type=api.VoiceEventType(typ), timestamp=time.time(), **kwargs)
        try:
            cb(event)
        except Exception as exc:
            self.debug(f"[callback error] {exc}")

    @staticmethod
    def debug(message):
        if os.environ.get("VOICE_DEBUG") == "1":
            print(message, flush=True)

    def fault(self, reason):
        if reason not in self.faults_active:
            self.faults_active.add(reason)
            self.stats["faults"] += 1
            self.emit("FAULT", reason=reason)

    def clear_fault(self, reason):
        if reason in self.faults_active:
            self.faults_active.remove(reason)
            self.emit("FAULT_CLEARED", reason=reason)

    def phrase_text(self, phrase, args):
        if phrase is None:
            return None
        phrase = PhraseID(phrase)
        args = dict(args or {})
        required = PHRASE_ARGS.get(phrase, ())
        if set(args) != set(required):
            raise ValueError(f"{phrase.value} requires args {required}, got {tuple(args)}")
        if phrase in (PhraseID.DRONE, PhraseID.PERSON):
            clock = args["clock"]
            if type(clock) is not int or not 1 <= clock <= 12:
                raise ValueError("clock must be an integer from 1 to 12")
            word = PRONUNCIATION_OVERRIDES.get(clock, CLOCK_WORDS[clock])
            return PHRASES[phrase].format(clock=word)
        if phrase == PhraseID.SQUAD_DRONE:
            ids = args["ids"]
            if not isinstance(ids, (list, tuple)) or not ids:
                raise ValueError("ids must be a non-empty list of soldier IDs")
            if any(type(x) is not int or not 1 <= x <= 250 for x in ids):
                raise ValueError("soldier IDs must be integers 1..250")
            ids = sorted(set(ids))
            words = [self.number_word(x) for x in ids]
            if len(ids) == 1:
                who = f"Soldier {words[0]}"
            elif len(ids) == 2:
                who = f"Soldiers {words[0]} and {words[1]}"
            elif len(ids) == 3:
                who = f"Soldiers {words[0]}, {words[1]}, and {words[2]}"
            else:
                who = "Several soldiers"
            return PHRASES[phrase].format(who=who)
        if phrase == PhraseID.TIME:
            h, m = args["hour"], args["minute"]
            if type(h) is not int or not 0 <= h <= 23 or type(m) is not int or not 0 <= m <= 59:
                raise ValueError("hour must be 0..23 and minute 0..59")
            time_words = self.time_words(h, m)
            return PHRASES[phrase].format(time=time_words)
        if phrase == PhraseID.STATUS:
            mode, peers = args["mode"], args["peers"]
            modes = {"alpha": "Mode alpha.", "bravo": "Mode bravo.",
                     "charlie": "Mode charlie.", "standby": "Standby."}
            if mode not in modes or type(peers) is not int or peers < 0:
                raise ValueError("invalid status mode/peers")
            squad = "Squad offline." if peers == 0 else f"Squad {self.number_word(peers)} online."
            return PHRASES[phrase].format(mode_phrase=modes[mode], squad_phrase=squad)
        return PHRASES[phrase]

    @staticmethod
    def number_word(n):
        ones = ["zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine"]
        teens = ["ten", "eleven", "twelve", "thirteen", "fourteen", "fifteen", "sixteen", "seventeen", "eighteen", "nineteen"]
        tens = ["", "", "twenty", "thirty", "forty", "fifty", "sixty", "seventy", "eighty", "ninety"]
        if n < 10: return ones[n]
        if n < 20: return teens[n-10]
        if n < 100: return tens[n//10] + (" " + ones[n%10] if n%10 else "")
        if n < 1000:
            remainder = n % 100
            return ones[n//100] + " hundred" + (" " + _VoiceRuntime.number_word(remainder) if remainder else "")
        return str(n)

    def time_words(self, h, m):
        if m == 0:
            return f"{self.number_word(h) if h < 10 else self.number_word(h)} hundred" if h else "zero zero hundred"
        hh = f"zero {self.number_word(h)}" if h < 10 else self.number_word(h)
        if m < 10: mm = "oh " + self.number_word(m)
        else: mm = self.number_word(m)
        return f"{hh} {mm}"

    def cache_key(self, text):
        voice = ""
        try:
            voice = str(self.engine.getProperty("voice")) if self.engine else ""
        except Exception:
            pass
        raw = f"{text}|{TTS_RATE_WPM}|{voice}|{PHRASES_VERSION}|pyttsx3"
        return hashlib.sha256(raw.encode("utf-8")).hexdigest() + ".wav"

    def normalize_wav(self, path):
        with wave.open(path, "rb") as wf:
            params = wf.getparams()
            raw = wf.readframes(wf.getnframes())
        if params.sampwidth != 2:
            return
        audio = np.frombuffer(raw, dtype=np.int16).astype(np.float32)
        if audio.size == 0: return
        rms = float(np.sqrt(np.mean(audio ** 2)))
        if rms <= 0: return
        target = 32767.0 * (10 ** (SPEECH_TARGET_RMS_DBFS / 20.0))
        peak = 32767.0 * (10 ** (PEAK_LIMIT_DBFS / 20.0))
        gain = min(target / rms, peak / max(float(np.max(np.abs(audio))), 1.0))
        audio = np.clip(audio * gain, -32768, 32767).astype(np.int16)
        tmp = path + ".tmp"
        with wave.open(tmp, "wb") as wf:
            wf.setparams(params)
            wf.writeframes(audio.tobytes())
        os.replace(tmp, path)

    def get_speech_sound(self, text):
        key = self.cache_key(text)
        path = self.cache_dir / key
        if not path.exists() or path.stat().st_size == 0:
            if not self.tts_ok or self.tts is None:
                raise RuntimeError("TTS unavailable for uncached phrase")
            wav_data = self.tts.synthesize(text)
            with open(path, "wb") as stream:
                stream.write(wav_data)
            self.normalize_wav(str(path))
        cache_key = str(path)
        if cache_key not in self.sound_cache:
            self.sound_cache[cache_key] = pygame.mixer.Sound(cache_key)
        return self.sound_cache[cache_key]

    def make_tone(self, tone, duration_ms):
        key = (tone, duration_ms)
        if key in self.tone_cache:
            return self.tone_cache[key]
        spec = TONE_SPECS[tone]
        pattern = spec["pattern"]
        cycle = sum(ms for _, ms in pattern)
        cycles = max(1, round(duration_ms / cycle))
        parts = []
        for _ in range(cycles):
            for freq, ms in pattern:
                n = max(1, int(SAMPLE_RATE * ms / 1000))
                if freq == 0:
                    arr = np.zeros(n, dtype=np.float32)
                else:
                    t = np.arange(n, dtype=np.float32) / SAMPLE_RATE
                    arr = np.sin(2 * np.pi * freq * t).astype(np.float32)
                    fade = min(int(SAMPLE_RATE * 0.008), n // 2)
                    if fade:
                        ramp = np.linspace(0, 1, fade, dtype=np.float32)
                        arr[:fade] *= ramp
                        arr[-fade:] *= ramp[::-1]
                parts.append(arr)
        data = np.concatenate(parts)
        pcm = (np.clip(data * spec["volume"], -1, 1) * 32767).astype(np.int16)
        sound = pygame.mixer.Sound(buffer=pcm.tobytes())
        self.tone_cache[key] = sound
        return sound

    def init_hardware(self):
        if self.config.backend == "null":
            self.backend = "null"
            self.audio_ok = self.tts_ok = True
            return
        if pygame is None:
            self.fault("AUDIO_OUT")
            self.backend = "null"
            return
        try:
            pygame.mixer.pre_init(44100, -16, 1, 512)
            if self.config.output_device:
                pygame.mixer.init(devicename=self.config.output_device)
            else:
                pygame.mixer.init()
            self.audio_ok = True
            self.backend = "real"
            self.clear_fault("AUDIO_OUT")
        except Exception as exc:
            self.debug(f"audio init: {exc}")
            self.audio_ok = False
            self.backend = "null"
            self.fault("AUDIO_OUT")
        if pyttsx3 is not None and self.audio_ok:
            try:
                self.engine = pyttsx3.init()
                self.engine.setProperty("rate", TTS_RATE_WPM)
                self.tts = TTSBackend(self.engine)
                self.tts_ok = True
                self.clear_fault("TTS")
            except Exception as exc:
                self.debug(f"tts init: {exc}")
                self.tts_ok = False
                self.fault("TTS")
        elif self.backend == "null":
            self.tts_ok = False
        else:
            self.fault("TTS")
        self.cache_dir = Path(self.config.cache_dir)
        if not self.cache_dir.is_absolute():
            self.cache_dir = Path(__file__).resolve().parent / self.cache_dir
        self.cache_dir.mkdir(parents=True, exist_ok=True)

    def build_static_cache(self):
        if not self.tts_ok or self.backend == "null":
            return
        fixed = [p for p in PhraseID if p not in (PhraseID.DRONE, PhraseID.PERSON, PhraseID.SQUAD_DRONE, PhraseID.TIME, PhraseID.STATUS)]
        items = [(p, {}) for p in fixed]
        items += [(p, {"clock": h}) for p in (PhraseID.DRONE, PhraseID.PERSON) for h in range(1, 13)]
        for phrase, args in items:
            try:
                text = self.phrase_text(phrase, args)
                self.get_speech_sound(text)
            except Exception as exc:
                self.debug(f"cache phrase {phrase}: {exc}")
                self.fault("TTS")
                break

    def run(self):
        com_initialized = False
        try:
            if os.name == "nt":
                try:
                    import pythoncom
                    pythoncom.CoInitialize()
                    com_initialized = True
                except Exception as exc:
                    self.debug(f"COM initialization: {exc}")
            self.init_hardware()
            # Diagnostic override: allow READY and a first test announcement without
            # synthesizing every cached phrase during startup. Phrases are synthesized
            # lazily by the worker when first requested.
            if os.environ.get("VOICE_SKIP_STATIC_CACHE") != "1":
                self.build_static_cache()
            else:
                self.debug("static phrase cache skipped by VOICE_SKIP_STATIC_CACHE=1")
            if self.config.enable_listening and self.enabled:
                self.start_mic_thread()
            with self.lock:
                self.ready = True
            self.emit("READY")
            while not self.stop_event.is_set():
                msg = self.pop_next()
                if msg is None:
                    self.retry_faults()
                    with self.cv:
                        self.cv.wait(timeout=0.05)
                    continue
                self.play_message(msg)
        finally:
            self.stop_mic_thread()
            try:
                if pygame is not None and pygame.mixer.get_init():
                    pygame.mixer.stop()
                    pygame.mixer.quit()
            except Exception:
                pass
            try:
                if self.engine is not None:
                    self.engine.stop()
            except Exception:
                pass
            with self.lock:
                self.running = False
                self.ready = False
                self.current = None
            if com_initialized:
                try:
                    import pythoncom
                    pythoncom.CoUninitialize()
                except Exception:
                    pass

    def retry_faults(self):
        now = time.monotonic()
        if now - self.last_fault_retry < 5:
            return
        self.last_fault_retry = now
        if (self.config.backend == "auto" and self.enabled and self.listening_requested
                and (self.mic_thread is None or not self.mic_thread.is_alive())):
            self.start_mic_thread()
        if self.backend == "null" and self.config.backend == "auto" and pygame is not None:
            try:
                pygame.mixer.pre_init(44100, -16, 1, 512)
                pygame.mixer.init(devicename=self.config.output_device) if self.config.output_device else pygame.mixer.init()
                self.audio_ok = True
                self.backend = "real"
                self.clear_fault("AUDIO_OUT")
            except Exception:
                pass

    def pop_next(self):
        with self.lock:
            self.queue_items = [m for m in self.queue_items if not m.cancelled]
            if not self.queue_items:
                return None
            self.queue_items.sort(key=lambda m: (-int(m.priority), m.created_at))
            msg = self.queue_items.pop(0)
            if msg.key and self.pending_keys.get(msg.key) == msg.msg_id:
                self.pending_keys.pop(msg.key, None)
            if time.monotonic() > msg.expires_at:
                self.drop(msg, "EXPIRED")
                return None
            return msg

    def drop(self, msg, reason):
        counter = {"EXPIRED": "dropped_expired", "REPLACED": "dropped_replaced",
                   "CANCELLED": "dropped_cancelled", "DISABLED": "dropped_disabled",
                   "QUEUE_FULL": "dropped_queue_full", "BAD_ARGS": "dropped_bad_args"}.get(reason)
        if counter: self.stats[counter] += 1
        self.emit("MESSAGE_DROPPED", msg_id=msg.msg_id, reason=reason)

    def play_sound(self, sound, volume=1.0):
        if self.backend == "null" or not self.audio_ok:
            duration = getattr(sound, "get_length", lambda: 0.1)() if sound else 0.1
            return self.wait_interruptible(duration)
        sound.set_volume(max(0.0, min(1.0, self.master_volume * volume)))
        channel = sound.play()
        while channel and channel.get_busy():
            if self.preempt.is_set() or self.stop_event.is_set() or not self.enabled:
                try: pygame.mixer.stop()
                except Exception: pass
                return False
            time.sleep(0.005)
        return not self.preempt.is_set()

    def wait_interruptible(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.preempt.is_set() or self.stop_event.is_set() or not self.enabled:
                return False
            time.sleep(0.005)
        return True

    def play_message(self, msg):
        started = time.time()
        started_mono = time.monotonic()
        with self.lock:
            self.current = msg
            self.current_started = started
            self.mic_mute_until = float("inf")
        self.preempt.clear()
        interrupted = False
        try:
            if msg.tone is not None:
                duration = msg.tone_ms or TONE_SPECS[msg.tone]["default_ms"]
                if self.backend == "null":
                    if not self.wait_interruptible(duration / 1000): interrupted = True
                else:
                    tone = self.make_tone(msg.tone, duration)
                    tone_volume = msg.volume if msg.volume is not None else TONE_SPECS[msg.tone]["volume"]
                    if not self.play_sound(tone, tone_volume): interrupted = True
                if msg.phrase is not None and not interrupted:
                    if not self.wait_interruptible(TONE_TO_SPEECH_GAP_MS / 1000): interrupted = True
            for idx in range(msg.repeat if msg.phrase is not None else 0):
                if interrupted or self.preempt.is_set() or not self.enabled: break
                if idx and not self.wait_interruptible(msg.gap_ms / 1000):
                    interrupted = True; break
                text = self.phrase_text(msg.phrase, msg.args)
                if self.backend == "null":
                    self.debug(f"[NULL ANNOUNCE] {text}")
                    approx = max(0.25, len(text.split()) * 60 / TTS_RATE_WPM)
                    if not self.wait_interruptible(approx): interrupted = True
                else:
                    try:
                        sound = self.get_speech_sound(text)
                        # TTS output uses master level only; phrase files are normalized.
                        if not self.play_sound(sound, 1.0): interrupted = True
                        if not interrupted:
                            dots = text.count(".")
                            if dots > 1 and not self.wait_interruptible((dots - 1) * SENTENCE_GAP_MS / 1000): interrupted = True
                    except Exception as exc:
                        self.debug(f"speech error: {exc}")
                        self.fault("TTS")
                        self.drop(msg, "BAD_ARGS")
                        return
            if interrupted or self.preempt.is_set():
                self.stats["preempted"] += 1
            else:
                self.stats["played"] += 1
            self.max_queue_wait_ms = max(self.max_queue_wait_ms, (started_mono - msg.created_at) * 1000)
            self.emit("MESSAGE_DONE", msg_id=msg.msg_id, started_at=started,
                      ended_at=time.time(), interrupted=bool(interrupted or self.preempt.is_set()))
        finally:
            with self.lock:
                self.current = None
                self.current_started = None
                self.mic_mute_until = time.monotonic() + MIC_MUTE_TAIL_MS / 1000.0
            self.preempt.clear()

    def start_mic_thread(self):
        if self.config.backend == "null":
            self.mic_ok = False
            return
        if self.mic_thread and self.mic_thread.is_alive(): return
        if Model is None or KaldiRecognizer is None or sd is None:
            self.fault("MODEL" if Model is None else "MIC")
            return
        model_path = Path(self.config.model_path)
        if not model_path.is_absolute(): model_path = Path(__file__).resolve().parent / model_path
        if not model_path.is_dir():
            self.debug(f"[MIC] Vosk model directory not found: {model_path.resolve()}")
            self.fault("MODEL")
            return
        try:
            self.debug(f"[MIC] Loading Vosk model from: {model_path.resolve()}")
            self.model = Model(str(model_path))
            self.clear_fault("MODEL")
            self.debug("[MIC] Vosk model loaded successfully")
        except Exception as exc:
            self.debug(f"[MIC] Vosk model load failed: {type(exc).__name__}: {exc}")
            self.fault("MODEL")
            return
        self.mic_stop.clear()
        self.mic_thread = threading.Thread(target=self.mic_loop, name="voice-microphone", daemon=True)
        self.mic_thread.start()

    def stop_mic_thread(self):
        self.mic_stop.set()
        if self.mic_thread and self.mic_thread.is_alive() and threading.current_thread() is not self.mic_thread:
            self.mic_thread.join(timeout=1.5)
        self.mic_thread = None

    def mic_loop(self):
        grammar = sorted(set([WAKE_WORD] + [p for v in COMMANDS.values() for p in v["phrases"]] +
                             [WAKE_WORD + " " + p for v in COMMANDS.values() if v["needs_wake_word"] for p in v["phrases"]] + ["[unk]"]))
        recognizer = KaldiRecognizer(self.model, MIC_RATE, json.dumps(grammar))
        recognizer.SetWords(True)
        self.debug(f"[MIC] Recognizer ready at {MIC_RATE} Hz; requested input_device={self.config.input_device!r}")
        while not self.mic_stop.is_set() and self.enabled and self.listening_requested:
            try:
                def audio_cb(indata, frames, time_info, status):
                    if status:
                        self.debug(f"[MIC] PortAudio callback status: {status}")
                    if self.mic_stop.is_set() or not self.enabled or not self.listening_requested:
                        return
                    if time.monotonic() < self.mic_mute_until:
                        return
                    try:
                        if recognizer.AcceptWaveform(bytes(indata)):
                            self.handle_recognition(recognizer.Result())
                    except Exception as exc:
                        self.debug(f"recognizer callback: {exc}")
                input_device = self.config.input_device
                if input_device is None:
                    default_devices = sd.default.device
                    input_device = default_devices[0] if default_devices else None
                try:
                    device_info = sd.query_devices(input_device, "input")
                    self.debug(f"[MIC] Opening input #{input_device}: {device_info['name']} "
                               f"({device_info['max_input_channels']} input channels)")
                except Exception as exc:
                    self.debug(f"[MIC] Could not query input device {input_device!r}: {exc}")
                with sd.RawInputStream(samplerate=MIC_RATE, blocksize=4000, dtype="int16", channels=1,
                                       device=input_device, callback=audio_cb):
                    self.mic_ok = True
                    self.debug("[MIC] Input stream opened; microphone is ready")
                    self.clear_fault("MIC")
                    while not self.mic_stop.wait(0.05) and self.enabled and self.listening_requested:
                        if time.monotonic() < self.mic_mute_until:
                            recognizer.Reset()
                break
            except Exception as exc:
                self.mic_ok = False
                self.debug(f"[MIC] Input stream failed: {type(exc).__name__}: {exc}")
                self.fault("MIC")
                self.mic_stop.wait(5)

    def handle_recognition(self, raw):
        if time.monotonic() < self.mic_mute_until or not self.enabled:
            return
        try: data = json.loads(raw)
        except Exception: return
        text = " ".join(data.get("text", "").lower().split())
        words = data.get("result", [])
        confidence = (sum(float(w.get("conf", 0)) for w in words) / len(words)) if words else 0.0
        match = None
        wake_present = text.startswith(WAKE_WORD + " ")
        candidate = text[len(WAKE_WORD):].strip() if wake_present else text
        for cmd, spec in COMMANDS.items():
            if candidate in spec["phrases"] and (not spec["needs_wake_word"] or wake_present):
                match = cmd; break
        if match is None or confidence < MIN_CONFIDENCE:
            self.stats["commands_rejected"] += 1
            return
        now = time.monotonic()
        last = self.last_command.get(match)
        if last is not None and (now - last) * 1000 < COMMAND_COOLDOWN_MS:
            self.stats["commands_rejected"] += 1
            return
        self.last_command[match] = now
        self.stats["commands_accepted"] += 1
        self.emit("COMMAND", command=match, confidence=confidence)

    def enqueue(self, msg):
        with self.cv:
            if not self.enabled:
                self.drop(msg, "DISABLED")
                return None
            if msg.key:
                for old in list(self.queue_items):
                    if old.key == msg.key and not old.cancelled:
                        old.cancelled = True
                        self.drop(old, "REPLACED")
                self.pending_keys[msg.key] = msg.msg_id
            if len([x for x in self.queue_items if not x.cancelled]) >= QUEUE_MAX_PENDING:
                candidates = [x for x in self.queue_items if not x.cancelled]
                worst = min(candidates, key=lambda x: (int(x.priority), -x.created_at))
                if int(msg.priority) < int(worst.priority):
                    self.drop(msg, "QUEUE_FULL")
                    return None
                worst.cancelled = True
                self.drop(worst, "QUEUE_FULL")
            self.queue_items.append(msg)
            self.stats["announced"] += 1
            if msg.interrupt and self.current is not None and msg.priority >= self.current.priority:
                self.preempt.set()
                if pygame is not None and self.audio_ok:
                    try: pygame.mixer.stop()
                    except Exception: pass
            self.cv.notify_all()
            return msg.msg_id

R = _VoiceRuntime()

# The following functions are implementation entry points. voice_api.py remains the
# exact, team-owned contract snapshot; main can bind these through voice_system.
def start(on_event, config=None):
    if not callable(on_event): raise TypeError("on_event must be callable")
    with R.lock:
        if R.running: return False
        R.config = config or api.VoiceConfig()
        if R.config.backend not in ("auto", "null"):
            raise ValueError("backend must be 'auto' or 'null'")
        R.callback = on_event
        R.stop_event.clear(); R.mic_stop.clear(); R.enabled = True
        R.listening_requested = bool(R.config.enable_listening)
        R.ready = False; R.running = True
        R.worker = threading.Thread(target=R.run, name="voice-worker", daemon=True)
        R.worker.start()
    return True

def stop():
    with R.lock:
        if not R.running: return
        R.stop_event.set(); R.preempt.set()
        if pygame is not None and R.audio_ok:
            try: pygame.mixer.stop()
            except Exception: pass
        R.cv.notify_all()
    if R.worker and threading.current_thread() is not R.worker:
        R.worker.join(timeout=5)

def announce(*, phrase=None, args=None, tone=None, tone_ms=None, volume=None,
             priority=api.Priority.NORMAL, interrupt=False, ttl_ms=3000,
             key=None, repeat=1, gap_ms=350):
    # Validate synchronously; playback/synthesis never blocks this call.
    try:
        phrase = PhraseID(phrase) if phrase is not None else None
        tone = Tone(tone) if tone is not None else None
        priority = api.Priority(priority)
        if phrase is None and tone is None: raise ValueError("phrase or tone is required")
        if phrase is not None: R.phrase_text(phrase, args or {})
        if tone is not None:
            if tone_ms is not None and (type(tone_ms) is not int or tone_ms <= 0): raise ValueError("tone_ms must be positive")
            if volume is not None and not 0 <= volume <= 1: raise ValueError("volume must be 0..1")
        if type(ttl_ms) is not int or ttl_ms <= 0: raise ValueError("ttl_ms must be positive")
        if type(repeat) is not int or repeat < 1: raise ValueError("repeat must be >= 1")
        if type(gap_ms) is not int or gap_ms < 0: raise ValueError("gap_ms must be >= 0")
        if key is not None and not isinstance(key, str): raise ValueError("key must be str or None")
    except Exception:
        with R.lock:
            msg_id = R.next_id; R.next_id += 1
        R.drop(_Message(msg_id, None, {}, None, None, None, api.Priority.NORMAL, False,
                        time.monotonic(), None, 1, 0), "BAD_ARGS")
        return None
    with R.lock:
        msg_id = R.next_id; R.next_id += 1
    msg = _Message(msg_id, phrase, dict(args or {}), tone, tone_ms, volume, priority,
                   bool(interrupt), time.monotonic() + ttl_ms / 1000, key, repeat, gap_ms)
    if not R.running:
        R.drop(msg, "DISABLED")
        return None
    return R.enqueue(msg)

def cancel(msg_id):
    with R.cv:
        for msg in R.queue_items:
            if msg.msg_id == msg_id and not msg.cancelled:
                msg.cancelled = True; R.drop(msg, "CANCELLED"); R.cv.notify_all(); return True
        if R.current is not None and R.current.msg_id == msg_id:
            R.preempt.set()
            if pygame is not None and R.audio_ok:
                try: pygame.mixer.stop()
                except Exception: pass
            return True
    return False

def cancel_all(max_priority=None):
    limit = api.Priority.CRITICAL if max_priority is None else api.Priority(max_priority)
    count = 0
    with R.cv:
        for msg in R.queue_items:
            if not msg.cancelled and msg.priority <= limit:
                msg.cancelled = True; R.drop(msg, "CANCELLED"); count += 1
        if R.current is not None and R.current.priority <= limit:
            R.preempt.set()
            if pygame is not None and R.audio_ok:
                try: pygame.mixer.stop()
                except Exception: pass
            count += 1
        R.cv.notify_all()
    return count

def set_enabled(enabled):
    enabled = bool(enabled)
    with R.cv:
        R.enabled = enabled
        if not enabled:
            R.preempt.set()
            for msg in R.queue_items:
                if not msg.cancelled:
                    msg.cancelled = True; R.drop(msg, "DISABLED")
            R.pending_keys.clear()
            R.mic_stop.set()
            if pygame is not None and R.audio_ok:
                try: pygame.mixer.stop()
                except Exception: pass
        else:
            R.preempt.clear()
            if R.config.enable_listening and (R.mic_thread is None or not R.mic_thread.is_alive()):
                R.start_mic_thread()
        R.cv.notify_all()

def set_master_volume(volume):
    if not isinstance(volume, (int, float)) or not 0 <= volume <= MASTER_VOLUME_MAX:
        raise ValueError("volume must be between 0 and MASTER_VOLUME_MAX")
    with R.lock: R.master_volume = float(volume)

def set_listening(enabled):
    with R.lock:
        R.listening_requested = bool(enabled)
        if not enabled:
            R.stop_mic_thread()
        elif R.enabled and R.running:
            R.start_mic_thread()

def is_busy():
    with R.lock:
        return R.current is not None or any(not m.cancelled for m in R.queue_items)

def get_state():
    with R.lock:
        queued = sum(not m.cancelled for m in R.queue_items)
        cur = R.current
        return api.VoiceState(
            ready=R.ready, enabled=R.enabled,
            listening=bool(R.mic_thread and R.mic_thread.is_alive() and R.listening_requested),
            speaking=cur is not None, current_msg_id=cur.msg_id if cur else None,
            current_priority=cur.priority if cur else None, queued=queued,
            mic_ok=R.mic_ok, tts_ok=R.tts_ok, audio_ok=R.audio_ok,
            backend=R.backend)

def get_stats():
    with R.lock:
        return api.VoiceStats(**R.stats, max_queue_wait_ms=R.max_queue_wait_ms)

def list_audio_devices():
    if sd is None: return []
    result = []
    try:
        for index, info in enumerate(sd.query_devices()):
            result.append(api.AudioDevice(index=index, name=info["name"],
                is_input=bool(info["max_input_channels"]),
                is_output=bool(info["max_output_channels"])))
    except Exception as exc:
        R.debug(f"device enumeration: {exc}")
    return result

__all__ = ["start", "stop", "announce", "cancel", "cancel_all", "set_enabled",
           "set_master_volume", "set_listening", "is_busy", "get_state", "get_stats",
           "list_audio_devices", "TTSBackend"]
