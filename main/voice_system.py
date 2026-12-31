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

import voice_api as va
from voice_api import AudioDevice, Priority, VoiceConfig, VoiceEvent, VoiceEventType
from voice_phrases import (
    CLOCK_WORDS,
    COMMANDS,
    COMMAND_COOLDOWN_MS,
    MASTER_VOLUME_DEFAULT,
    MASTER_VOLUME_MAX,
    MIC_MUTE_TAIL_MS,
    MIN_CONFIDENCE,
    PHRASES,
    PHRASES_VERSION,
    PHRASE_ARGS,
    PRONUNCIATION_OVERRIDES,
    QUEUE_MAX_PENDING,
    SENTENCE_GAP_MS,
    SPEECH_TARGET_RMS_DBFS,
    PEAK_LIMIT_DBFS,
    TONE_SPECS,
    TONE_TO_SPEECH_GAP_MS,
    TTS_RATE_WPM,
    WAKE_WORD,
    CommandID,
    PhraseID,
    Tone,
)

try:  # Optional device/audio dependencies.  Missing hardware must not kill import.
    import sounddevice as sd  # type: ignore
except Exception:  # pragma: no cover - depends on host installation
    sd = None

try:
    import pygame  # type: ignore
except Exception:  # pragma: no cover - depends on host installation
    pygame = None

try:
    from vosk import Model, KaldiRecognizer  # type: ignore
except Exception:  # pragma: no cover - depends on host installation
    Model = None
    KaldiRecognizer = None


_FS = 44100
_MIC_RATE = 16000
_DEBUG = os.environ.get("VOICE_DEBUG", "0").strip().lower() in {"1", "true", "yes", "on"}


def _debug(*parts: Any) -> None:
    if _DEBUG:
        print("[voice]", *parts, flush=True)


def _now() -> float:
    return time.time()


def _enum_value(enum_cls: Any, value: Any) -> Any:
    if isinstance(value, enum_cls):
        return value
    return enum_cls(value)


def _number_words(n: int) -> str:
    """English cardinal words for the range used by the voice contract (0..250)."""
    ones = (
        "zero", "one", "two", "three", "four", "five", "six", "seven",
        "eight", "nine", "ten", "eleven", "twelve", "thirteen", "fourteen",
        "fifteen", "sixteen", "seventeen", "eighteen", "nineteen",
    )
    tens = {20: "twenty", 30: "thirty", 40: "forty", 50: "fifty", 60: "sixty",
            70: "seventy", 80: "eighty", 90: "ninety"}
    if n < 0:
        raise ValueError("negative number is not supported")
    if n < 20:
        return ones[n]
    if n < 100:
        base = (n // 10) * 10
        return tens[base] if n % 10 == 0 else f"{tens[base]} {ones[n % 10]}"
    if n < 1000:
        hundreds, rem = divmod(n, 100)
        return f"{ones[hundreds]} hundred" if rem == 0 else f"{ones[hundreds]} hundred {_number_words(rem)}"
    scales = ((1_000_000_000, "billion"), (1_000_000, "million"), (1_000, "thousand"))
    for scale, label in scales:
        if n >= scale:
            head, remainder = divmod(n, scale)
            result = f"{_number_words(head)} {label}"
            return result if remainder == 0 else f"{result} {_number_words(remainder)}"
    raise ValueError("number outside supported range")


def _clock_word(clock: int) -> str:
    return PRONUNCIATION_OVERRIDES.get(clock, CLOCK_WORDS[clock])


def _format_time(hour: int, minute: int) -> str:
    hour_part = f"zero {_number_words(hour)}" if hour < 10 else _number_words(hour)
    if minute == 0:
        minute_part = "hundred"
    elif minute < 10:
        minute_part = f"oh {_number_words(minute)}"
    else:
        minute_part = _number_words(minute)
    return f"{hour_part} {minute_part}"


def _squad_who(ids: list[int]) -> str:
    ordered = sorted(set(ids))
    if len(ordered) == 1:
        return f"Soldier {_number_words(ordered[0])}"
    if len(ordered) == 2:
        return f"Soldiers {_number_words(ordered[0])} and {_number_words(ordered[1])}"
    if len(ordered) == 3:
        return (f"Soldiers {_number_words(ordered[0])}, {_number_words(ordered[1])}, "
                f"and {_number_words(ordered[2])}")
    return "Several soldiers"


def _build_phrase(phrase: PhraseID, args: Optional[dict]) -> str:
    """Validate arguments and expand a PHRASES template without changing it."""
    values = {} if args is None else dict(args)
    required = PHRASE_ARGS.get(phrase, ())
    if set(values) != set(required):
        raise ValueError("phrase arguments do not match PHRASE_ARGS")

    if phrase in (PhraseID.DRONE, PhraseID.PERSON):
        clock = values["clock"]
        if isinstance(clock, bool) or not isinstance(clock, int) or not 1 <= clock <= 12:
            raise ValueError("clock must be an integer from 1 to 12")
        values["clock"] = _clock_word(clock)

    elif phrase == PhraseID.SQUAD_DRONE:
        ids = values["ids"]
        if not isinstance(ids, (list, tuple)) or not ids:
            raise ValueError("ids must be a non-empty list of soldier IDs")
        if any(isinstance(item, bool) or not isinstance(item, int) or not 1 <= item <= 250 for item in ids):
            raise ValueError("soldier IDs must be integers from 1 to 250")
        values["who"] = _squad_who(list(ids))

    elif phrase == PhraseID.TIME:
        hour, minute = values["hour"], values["minute"]
        if (isinstance(hour, bool) or not isinstance(hour, int) or not 0 <= hour <= 23 or
                isinstance(minute, bool) or not isinstance(minute, int) or not 0 <= minute <= 59):
            raise ValueError("hour must be 0..23 and minute must be 0..59")
        values["time"] = _format_time(hour, minute)

    elif phrase == PhraseID.STATUS:
        mode, peers = values["mode"], values["peers"]
        if mode not in {"alpha", "bravo", "charlie", "standby"}:
            raise ValueError("invalid status mode")
        if isinstance(peers, bool) or not isinstance(peers, int) or peers < 0:
            raise ValueError("peers must be a non-negative integer")
        values["mode_phrase"] = "Standby." if mode == "standby" else f"Mode {mode}."
        values["squad_phrase"] = "Squad offline." if peers == 0 else f"Squad {_number_words(peers)} online."

    try:
        return PHRASES[phrase].format(**values)
    except (KeyError, ValueError) as exc:
        raise ValueError("unable to format phrase") from exc


def _phrase_prewarm_texts() -> list[str]:
    """Return all fixed phrases and every clock variant required by the contract."""
    result: list[str] = []
    dynamic = set(PHRASE_ARGS)
    for phrase in PHRASES:
        if phrase in (PhraseID.DRONE, PhraseID.PERSON):
            for clock in range(1, 13):
                result.append(_build_phrase(phrase, {"clock": clock}))
        elif phrase not in dynamic:
            result.append(_build_phrase(phrase, {}))
    return result


def _read_wav(data: bytes) -> tuple[int, int, int, bytes]:
    with wave.open(io.BytesIO(data), "rb") as wf:
        if wf.getcomptype() != "NONE":
            raise ValueError("compressed WAV is unsupported")
        return wf.getnchannels(), wf.getsampwidth(), wf.getframerate(), wf.readframes(wf.getnframes())


def _write_wav(frames: bytes, channels: int, sampwidth: int, rate: int) -> bytes:
    target = io.BytesIO()
    with wave.open(target, "wb") as wf:
        wf.setnchannels(channels)
        wf.setsampwidth(sampwidth)
        wf.setframerate(rate)
        wf.writeframes(frames)
    return target.getvalue()


def _normalize_wav(data: bytes) -> bytes:
    """Normalize 16-bit PCM WAV to the configured RMS and peak ceiling."""
    try:
        channels, width, rate, frames = _read_wav(data)
        if width != 2 or not frames:
            return data
        pcm = np.frombuffer(frames, dtype="<i2").astype(np.float32) / 32768.0
        if pcm.size == 0:
            return data
        rms = float(np.sqrt(np.mean(np.square(pcm))))
        peak = float(np.max(np.abs(pcm)))
        if rms <= 1e-8 or peak <= 1e-8:
            return data
        target_rms = 10.0 ** (SPEECH_TARGET_RMS_DBFS / 20.0)
        peak_limit = 10.0 ** (PEAK_LIMIT_DBFS / 20.0)
        gain = min(target_rms / rms, peak_limit / peak)
        normalized = np.clip(pcm * gain, -1.0, 1.0)
        out = (normalized * 32767.0).astype("<i2").tobytes()
        return _write_wav(out, channels, width, rate)
    except Exception as exc:  # retain usable source audio if a TTS driver uses an unusual WAV
        _debug("WAV normalization skipped:", exc)
        return data


def _join_sentence_wavs(chunks: list[bytes]) -> bytes:
    if not chunks:
        raise ValueError("no synthesized audio chunks")
    parsed = [_read_wav(chunk) for chunk in chunks]
    channels, width, rate, _ = parsed[0]
    if any((c, w, r) != (channels, width, rate) for c, w, r, _ in parsed):
        # A driver changing its output format between utterances is unusual; let it
        # synthesize a full phrase instead of joining incompatible PCM streams.
        raise ValueError("TTS output format changed between sentence segments")
    silence_frames = int(rate * SENTENCE_GAP_MS / 1000.0)
    silence = b"\x00" * (silence_frames * channels * width)
    output = bytearray()
    for idx, (_, _, _, frames) in enumerate(parsed):
        if idx:
            output.extend(silence)
        output.extend(frames)
    return _write_wav(bytes(output), channels, width, rate)


def _tone_wav(tone: Tone, duration_ms: Optional[int]) -> bytes:
    spec = TONE_SPECS[tone]
    requested = spec["default_ms"] if duration_ms is None else int(duration_ms)
    if requested <= 0:
        raise ValueError("tone_ms must be positive")
    pattern = spec["pattern"]
    cycle_ms = sum(int(ms) for _, ms in pattern)
    repetitions = max(1, int(round(requested / max(1, cycle_ms))))
    pieces: list[np.ndarray] = []
    fade_n = max(1, int(_FS * 0.008))
    for _ in range(repetitions):
        for frequency, segment_ms in pattern:
            count = max(0, int(round(_FS * int(segment_ms) / 1000.0)))
            if count == 0:
                continue
            if int(frequency) == 0:
                pieces.append(np.zeros(count, dtype=np.float32))
                continue
            t = np.arange(count, dtype=np.float32) / float(_FS)
            segment = np.sin(2.0 * np.pi * float(frequency) * t).astype(np.float32)
            fade = min(fade_n, count // 2)
            if fade > 0:
                ramp = np.linspace(0.0, 1.0, fade, endpoint=True, dtype=np.float32)
                segment[:fade] *= ramp
                segment[-fade:] *= ramp[::-1]
            pieces.append(segment)
    samples = np.concatenate(pieces) if pieces else np.zeros(1, dtype=np.float32)
    pcm = (np.clip(samples, -1.0, 1.0) * 32767.0).astype("<i2").tobytes()
    return _write_wav(pcm, 1, 2, _FS)


class TTSBackend:
    """Small backend boundary: synthesize(text) -> WAV bytes."""
    def __init__(self) -> None:
        import pyttsx3  # imported and initialized only on the audio worker
        self._pyttsx3 = pyttsx3
        self.engine = pyttsx3.init()
        self.engine.setProperty("rate", TTS_RATE_WPM)
        self.voice_name = str(self.engine.getProperty("voice") or "default")
        self.engine_name = "pyttsx3"

    def synthesize(self, text: str) -> bytes:
        import subprocess
        fd, filename = tempfile.mkstemp(prefix="voice_tts_", suffix=".wav")
        os.close(fd)
        path = Path(filename)
        try:
            script = (
                "import pyttsx3, sys; "
                "e=pyttsx3.init(); "
                f"e.setProperty('rate', {TTS_RATE_WPM}); "
                "e.save_to_file(sys.argv[1], sys.argv[2]); "
                "e.runAndWait()"
            )
            subprocess.run(
                [sys.executable, "-c", script, text, str(path)],
                check=True,
                timeout=10,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            if not path.exists() or path.stat().st_size < 44:
                raise RuntimeError("TTS subprocess did not create a WAV file")
            return path.read_bytes()
        finally:
            try:
                path.unlink(missing_ok=True)
            except Exception:
                pass


@dataclass
class _Message:
    msg_id: int
    sequence: int
    created_mono: float
    phrase: Optional[PhraseID]
    phrase_text: Optional[str]
    tone: Optional[Tone]
    tone_ms: Optional[int]
    tone_volume: Optional[float]
    priority: Priority
    interrupt: bool
    ttl_ms: int
    key: Optional[str]
    repeat: int
    gap_ms: int
    cancel_event: threading.Event = field(default_factory=threading.Event)


class _VoiceSystem:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.condition = threading.Condition(self.lock)
        self.stop_event = threading.Event()
        self.mic_reset_event = threading.Event()
        self.events_to_dispatch: queue.Queue[VoiceEvent] = queue.Queue()
        self.mic_audio_queue: queue.Queue[bytes] = queue.Queue(maxsize=64)
        self.pending: list[_Message] = []
        self.current: Optional[_Message] = None
        self.sequence = 0
        self.next_msg_id = 1
        self.callback = None
        self.config = VoiceConfig()
        self.worker_thread: Optional[threading.Thread] = None
        self.mic_thread: Optional[threading.Thread] = None
        self.running = False
        self.ready = False
        self.worker_initialized = False
        self.mic_initialized = False
        self.enabled = True
        self.listening = True
        self.speaking = False
        self.mute_until = 0.0
        self.master_volume = float(MASTER_VOLUME_DEFAULT)
        self.backend_name = "null"
        self.mic_ok = False
        self.tts_ok = False
        self.audio_ok = False
        self.tts_backend: Optional[TTSBackend] = None
        self.sound_cache: dict[str, bytes] = {}
        self.tone_cache: dict[tuple[Tone, Optional[int]], bytes] = {}
        self.fault_active: set[str] = set()
        self.last_audio_retry = 0.0
        self.last_mic_retry = 0.0
        self.last_command: dict[CommandID, float] = {}
        self.stats = {
            "announced": 0, "played": 0, "dropped_expired": 0,
            "dropped_replaced": 0, "dropped_cancelled": 0,
            "dropped_disabled": 0, "dropped_queue_full": 0,
            "dropped_bad_args": 0, "preempted": 0,
            "max_queue_wait_ms": 0.0, "commands_accepted": 0,
            "commands_rejected": 0, "faults": 0,
        }

    # ---------- event and fault handling ----------
    def _queue_event(self, event: VoiceEvent) -> None:
        self.events_to_dispatch.put(event)
        with self.condition:
            self.condition.notify_all()

    def _event(self, event_type: VoiceEventType, **kwargs: Any) -> VoiceEvent:
        return VoiceEvent(type=event_type, timestamp=_now(), **kwargs)

    def _emit_fault(self, reason: str) -> None:
        with self.lock:
            if reason in self.fault_active:
                return
            self.fault_active.add(reason)
            self.stats["faults"] += 1
        self._queue_event(self._event(VoiceEventType.FAULT, reason=reason))
        _debug("fault", reason)

    def _clear_fault(self, reason: str) -> None:
        with self.lock:
            if reason not in self.fault_active:
                return
            self.fault_active.remove(reason)
        self._queue_event(self._event(VoiceEventType.FAULT_CLEARED, reason=reason))
        _debug("fault cleared", reason)

    def _drain_events(self) -> None:
        while True:
            try:
                event = self.events_to_dispatch.get_nowait()
            except queue.Empty:
                break
            callback = self.callback
            if callback is not None:
                try:
                    callback(event)
                except Exception as exc:
                    _debug("on_event callback raised:", exc)

    def _maybe_ready(self) -> None:
        should_emit = False
        with self.lock:
            if self.running and self.worker_initialized and self.mic_initialized and not self.ready:
                self.ready = True
                should_emit = True
        if should_emit:
            self._queue_event(self._event(VoiceEventType.READY))

    def _drop_message_locked(self, msg: _Message, reason: str) -> None:
        field_by_reason = {
            "EXPIRED": "dropped_expired", "REPLACED": "dropped_replaced",
            "CANCELLED": "dropped_cancelled", "DISABLED": "dropped_disabled",
            "QUEUE_FULL": "dropped_queue_full", "BAD_ARGS": "dropped_bad_args",
        }
        stat = field_by_reason.get(reason)
        if stat:
            self.stats[stat] += 1
        self.events_to_dispatch.put(self._event(VoiceEventType.MESSAGE_DROPPED,
                                                msg_id=msg.msg_id, reason=reason))
        self.condition.notify_all()

    # ---------- start / stop ----------
    def start(self, on_event: Any, config: Optional[VoiceConfig] = None) -> bool:
        with self.condition:
            if self.running:
                if on_event is not None:
                    self.callback = on_event
                return True
            self.config = config or VoiceConfig()
            self.callback = on_event
            self.stop_event.clear()
            self.mic_reset_event.clear()
            self.pending.clear()
            self.current = None
            self.mic_audio_queue = queue.Queue(maxsize=64)
            self.events_to_dispatch = queue.Queue()
            self.ready = False
            self.worker_initialized = False
            self.mic_initialized = False
            self.enabled = True
            self.listening = bool(self.config.enable_listening)
            self.speaking = False
            self.mute_until = 0.0
            self.master_volume = float(MASTER_VOLUME_DEFAULT)
            self.backend_name = "null"
            self.mic_ok = False
            self.tts_ok = False
            self.audio_ok = False
            self.tts_backend = None
            self.sound_cache.clear()
            self.tone_cache.clear()
            self.fault_active.clear()
            self.last_audio_retry = 0.0
            self.last_mic_retry = 0.0
            self.last_command.clear()
            self.stats = {
                "announced": 0, "played": 0, "dropped_expired": 0,
                "dropped_replaced": 0, "dropped_cancelled": 0,
                "dropped_disabled": 0, "dropped_queue_full": 0,
                "dropped_bad_args": 0, "preempted": 0,
                "max_queue_wait_ms": 0.0, "commands_accepted": 0,
                "commands_rejected": 0, "faults": 0,
            }
            self.running = True
            self.worker_thread = threading.Thread(target=self._worker_main,
                                                  name="voice-audio-worker", daemon=True)
            self.mic_thread = threading.Thread(target=self._mic_main,
                                               name="voice-microphone", daemon=True)
            self.worker_thread.start()
            self.mic_thread.start()
            return True

    def stop(self) -> None:
        with self.condition:
            if not self.running:
                return
            self.stop_event.set()
            for msg in list(self.pending):
                self._drop_message_locked(msg, "CANCELLED")
            self.pending.clear()
            if self.current is not None:
                self.current.cancel_event.set()
            self.enabled = False
            self.listening = False
            self.mic_reset_event.set()
            self.condition.notify_all()
        self._stop_mixer_now()
        current = threading.current_thread()
        if self.mic_thread and self.mic_thread is not current:
            self.mic_thread.join()
        if self.worker_thread and self.worker_thread is not current:
            # The worker owns the TTS/COM engine; wait for it to finish using and
            # closing that engine before allowing a later start().
            self.worker_thread.join()
        with self.lock:
            self.running = False
            self.ready = False

    # ---------- public message API ----------
    def announce(self, *, phrase: Optional[PhraseID] = None, args: Optional[dict] = None,
                 tone: Optional[Tone] = None, tone_ms: Optional[int] = None,
                 volume: Optional[float] = None, priority: Priority = Priority.NORMAL,
                 interrupt: bool = False, ttl_ms: int = 3000, key: Optional[str] = None,
                 repeat: int = 1, gap_ms: int = 350) -> Optional[int]:
        """Enqueue quickly; all audio work happens on the worker."""
        now = time.monotonic()
        try:
            if phrase is not None:
                phrase = _enum_value(PhraseID, phrase)
                phrase_text = _build_phrase(phrase, args)
            else:
                if args not in (None, {}):
                    raise ValueError("args require a phrase")
                phrase_text = None
            if tone is not None:
                tone = _enum_value(Tone, tone)
                if tone_ms is not None and (isinstance(tone_ms, bool) or not isinstance(tone_ms, int) or tone_ms <= 0):
                    raise ValueError("tone_ms must be a positive integer")
                if volume is not None and (isinstance(volume, bool) or not isinstance(volume, (int, float)) or not 0.0 <= float(volume) <= 1.0):
                    raise ValueError("volume must be between 0 and 1")
            elif tone_ms is not None or volume is not None:
                raise ValueError("tone_ms/volume require a tone")
            if phrase is None and tone is None:
                raise ValueError("a message must contain a phrase or a tone")
            priority = _enum_value(Priority, priority)
            if isinstance(ttl_ms, bool) or not isinstance(ttl_ms, int) or ttl_ms < 0:
                raise ValueError("ttl_ms must be a non-negative integer")
            if isinstance(repeat, bool) or not isinstance(repeat, int) or repeat < 1:
                raise ValueError("repeat must be a positive integer")
            if isinstance(gap_ms, bool) or not isinstance(gap_ms, int) or gap_ms < 0:
                raise ValueError("gap_ms must be a non-negative integer")
            if key is not None and not isinstance(key, str):
                raise ValueError("key must be a string or None")
        except Exception as exc:
            with self.condition:
                msg_id = self.next_msg_id
                self.next_msg_id += 1
                dummy = _Message(msg_id, self.sequence, now, None, None, None, None, None,
                                 Priority.NORMAL, False, max(0, int(ttl_ms)) if isinstance(ttl_ms, int) else 0,
                                 None, 1, 0)
                self._drop_message_locked(dummy, "BAD_ARGS")
            _debug("announce rejected:", exc)
            return None

        with self.condition:
            if not self.running:
                return None
            msg_id = self.next_msg_id
            self.next_msg_id += 1
            self.sequence += 1
            msg = _Message(msg_id=msg_id, sequence=self.sequence, created_mono=now,
                           phrase=phrase, phrase_text=phrase_text, tone=tone,
                           tone_ms=tone_ms, tone_volume=float(volume) if volume is not None else None,
                           priority=priority, interrupt=bool(interrupt), ttl_ms=ttl_ms,
                           key=key, repeat=repeat, gap_ms=gap_ms)
            self.stats["announced"] += 1
            if not self.enabled:
                self._drop_message_locked(msg, "DISABLED")
                return None

            # Replace only pending messages with the same key; current audio is untouched.
            if key is not None:
                for old in list(self.pending):
                    if old.key == key:
                        self.pending.remove(old)
                        self._drop_message_locked(old, "REPLACED")

            if len(self.pending) >= QUEUE_MAX_PENDING:
                # Lowest priority, then oldest sequence, is the eviction candidate.
                victim = min(self.pending + [msg], key=lambda item: (int(item.priority), item.sequence))
                if victim is msg:
                    self._drop_message_locked(msg, "QUEUE_FULL")
                    return None
                self.pending.remove(victim)
                self._drop_message_locked(victim, "QUEUE_FULL")

            self.pending.append(msg)
            if self.current is not None and msg.interrupt and msg.priority >= self.current.priority:
                self.current.cancel_event.set()
                if self.current.cancel_event.is_set():
                    self.stats["preempted"] += 1
                self._stop_mixer_now()
            self.condition.notify_all()
            return msg_id

    def cancel(self, msg_id: int) -> bool:
        with self.condition:
            for msg in list(self.pending):
                if msg.msg_id == msg_id:
                    self.pending.remove(msg)
                    self._drop_message_locked(msg, "CANCELLED")
                    return True
            if self.current is not None and self.current.msg_id == msg_id:
                self.current.cancel_event.set()
                self._stop_mixer_now()
                return True
            return False

    def cancel_all(self, max_priority: Optional[Priority] = None) -> int:
        try:
            limit = None if max_priority is None else _enum_value(Priority, max_priority)
        except Exception:
            return 0
        removed = 0
        with self.condition:
            for msg in list(self.pending):
                if limit is None or msg.priority <= limit:
                    self.pending.remove(msg)
                    self._drop_message_locked(msg, "CANCELLED")
                    removed += 1
            if self.current is not None and (limit is None or self.current.priority <= limit):
                self.current.cancel_event.set()
                self._stop_mixer_now()
                removed += 1
            self.condition.notify_all()
        return removed

    def set_enabled(self, enabled: bool) -> None:
        with self.condition:
            self.enabled = bool(enabled)
            if not self.enabled:
                for msg in list(self.pending):
                    self.pending.remove(msg)
                    self._drop_message_locked(msg, "DISABLED")
                if self.current is not None:
                    self.current.cancel_event.set()
                self.mic_reset_event.set()
                self.mic_audio_queue = queue.Queue(maxsize=64)
                self.condition.notify_all()
            else:
                self.mic_reset_event.set()
                self.condition.notify_all()
        if not enabled:
            self._stop_mixer_now()

    def set_master_volume(self, volume: float) -> None:
        try:
            value = float(volume)
        except (TypeError, ValueError):
            return
        if not np.isfinite(value):
            return
        value = max(0.0, min(float(MASTER_VOLUME_MAX), value))
        with self.lock:
            self.master_volume = value
            if pygame is not None and self.audio_ok:
                try:
                    pygame.mixer.music.set_volume(value)
                except Exception:
                    pass

    def set_listening(self, enabled: bool) -> None:
        with self.condition:
            self.listening = bool(enabled)
            self.mic_reset_event.set()
            self.mic_audio_queue = queue.Queue(maxsize=64)
            self.condition.notify_all()

    # ---------- state / stats ----------
    def is_busy(self) -> bool:
        with self.lock:
            return self.current is not None or bool(self.pending)

    def get_state(self):
        with self.lock:
            current = self.current
            return va.VoiceState(
                ready=self.ready, enabled=self.enabled,
                listening=self.enabled and self.listening and self.mic_ok,
                speaking=self.speaking, current_msg_id=current.msg_id if current else None,
                current_priority=current.priority if current else None,
                queued=len(self.pending), mic_ok=self.mic_ok, tts_ok=self.tts_ok,
                audio_ok=self.audio_ok, backend=self.backend_name,
            )

    def get_stats(self):
        with self.lock:
            return va.VoiceStats(**self.stats)

    def list_audio_devices(self) -> list[AudioDevice]:
        if sd is None:
            return []
        try:
            devices = sd.query_devices()
            result = []
            for index, item in enumerate(devices):
                result.append(AudioDevice(index=index, name=str(item.get("name", f"Device {index}")),
                                          is_input=int(item.get("max_input_channels", 0)) > 0,
                                          is_output=int(item.get("max_output_channels", 0)) > 0))
            return result
        except Exception as exc:
            _debug("query audio devices failed:", exc)
            return []

    # ---------- audio worker setup and loop ----------
    def _init_com_for_worker(self):
        if os.name == "nt":
            try:
                import pythoncom  # type: ignore
                pythoncom.CoInitialize()
                return pythoncom
            except Exception:
                # pyttsx3's SAPI driver normally initializes COM itself.  The call
                # above is used when pywin32 is available, but is not mandatory.
                return None
        return None

    def _init_audio_output(self) -> bool:
        if self.config.backend == "null":
            with self.lock:
                self.backend_name = "null"
                self.audio_ok = True
            return True
        if pygame is None:
            with self.lock:
                self.backend_name = "null"
                self.audio_ok = False
                self.last_audio_retry = time.monotonic()
            self._emit_fault("AUDIO_OUT")
            return False
        try:
            try:
                pygame.mixer.quit()
            except Exception:
                pass
            try:
                pygame.mixer.pre_init(_FS, -16, 1, 512)
            except Exception:
                pass
            init_args: dict[str, Any] = {"frequency": _FS, "size": -16, "channels": 1, "buffer": 512}
            if self.config.output_device:
                init_args["devicename"] = self.config.output_device
            pygame.mixer.init(**init_args)
            with self.lock:
                self.backend_name = "real"
                self.audio_ok = True
            self._clear_fault("AUDIO_OUT")
            _debug("pygame output initialized")
            return True
        except Exception as exc:
            _debug("audio output init failed:", exc)
            with self.lock:
                self.backend_name = "null"
                self.audio_ok = False
                self.last_audio_retry = time.monotonic()
            self._emit_fault("AUDIO_OUT")
            return False

    def _cache_key(self, text: str) -> str:
        voice_name = self.tts_backend.voice_name if self.tts_backend else "unknown"
        engine_name = self.tts_backend.engine_name if self.tts_backend else "unknown"
        payload = f"{text}\0{TTS_RATE_WPM}\0{voice_name}\0{PHRASES_VERSION}\0{engine_name}"
        return hashlib.sha256(payload.encode("utf-8")).hexdigest()

    def _synthesize_phrase(self, text: str) -> bytes:
        if self.tts_backend is None:
            raise RuntimeError("TTS backend is unavailable")
        # Explicitly insert SENTENCE_GAP_MS at full-stop boundaries.
        sentences = [part.strip() for part in re.split(r"(?<=[.!?])\s+", text.strip()) if part.strip()]
        if len(sentences) <= 1:
            return _normalize_wav(self.tts_backend.synthesize(text))
        chunks = [self.tts_backend.synthesize(part) for part in sentences]
        try:
            joined = _join_sentence_wavs(chunks)
        except Exception:
            joined = self.tts_backend.synthesize(text)
        return _normalize_wav(joined)

    def _get_or_create_speech(self, text: str) -> Optional[bytes]:
        key = self._cache_key(text)
        if key in self.sound_cache:
            return self.sound_cache[key]
        cache_dir = Path(self.config.cache_dir)
        try:
            cache_dir.mkdir(parents=True, exist_ok=True)
            cache_path = cache_dir / f"{key}.wav"
            if cache_path.is_file():
                data = cache_path.read_bytes()
                self.sound_cache[key] = data
                return data
            if self.tts_backend is None:
                return None
            data = self._synthesize_phrase(text)
            cache_path.write_bytes(data)
            self.sound_cache[key] = data
            with self.lock:
                self.tts_ok = True
            self._clear_fault("TTS")
            return data
        except Exception as exc:
            with self.lock:
                self.tts_ok = False
            self._emit_fault("TTS")
            _debug("speech cache/synthesis failed:", exc)
            return None

    def _prewarm_phrases(self) -> None:
        if self.config.backend == "null":
            return
        try:
            self.tts_backend = TTSBackend()
            with self.lock:
                self.tts_ok = True
            self._clear_fault("TTS")
        except Exception as exc:
            self.tts_backend = None
            with self.lock:
                self.tts_ok = False
            self._emit_fault("TTS")
            _debug("TTS initialization failed:", exc)
            return
        return
        for text in _phrase_prewarm_texts():
            if self.stop_event.is_set():
                return
            self._get_or_create_speech(text)
        _debug("fixed phrase cache ready:", len(self.sound_cache))

    def _worker_main(self) -> None:
        com_module = self._init_com_for_worker()
        try:
            self._init_audio_output()
            if self.config.backend != "null":
                self._prewarm_phrases()
            else:
                with self.lock:
                    self.tts_ok = True  # null backend simulates successful speech timing
            with self.lock:
                self.worker_initialized = True
            self._maybe_ready()

            while not self.stop_event.is_set():
                self._drain_events()
                self._maybe_retry_audio()
                msg = self._take_next_message()
                if msg is None:
                    with self.condition:
                        self.condition.wait(timeout=0.05)
                    continue
                self._process_message(msg)
            self._drain_events()
        except Exception as exc:
            _debug("audio worker fatal guard caught:", exc)
            self._emit_fault("AUDIO_OUT")
            with self.lock:
                self.worker_initialized = True
            self._maybe_ready()
        finally:
            self._stop_mixer_now()
            if self.tts_backend is not None:
                try:
                    self.tts_backend.close()
                except Exception:
                    pass
                self.tts_backend = None
            if pygame is not None:
                try:
                    pygame.mixer.quit()
                except Exception:
                    pass
            if com_module is not None:
                try:
                    com_module.CoUninitialize()
                except Exception:
                    pass
            self._drain_events()

    def _maybe_retry_audio(self) -> None:
        if self.config.backend == "null" or self.audio_ok or self.stop_event.is_set():
            return
        now = time.monotonic()
        if now - self.last_audio_retry < 5.0:
            return
        self.last_audio_retry = now
        self._init_audio_output()

    def _take_next_message(self) -> Optional[_Message]:
        with self.condition:
            if self.stop_event.is_set() or not self.enabled or not self.pending:
                return None
            # Highest priority first; FIFO within a priority.
            msg = min(self.pending, key=lambda item: (-int(item.priority), item.sequence))
            self.pending.remove(msg)
            self.current = msg
            return msg

    def _is_interrupted(self, msg: _Message) -> bool:
        with self.lock:
            return (msg.cancel_event.is_set() or self.stop_event.is_set() or
                    (not self.enabled))

    def _mark_speaking(self, active: bool) -> None:
        with self.condition:
            self.speaking = active
            if active:
                self.mute_until = max(self.mute_until, time.monotonic() + 0.01)
                self.mic_reset_event.set()
            else:
                self.mute_until = max(self.mute_until, time.monotonic() + MIC_MUTE_TAIL_MS / 1000.0)
                self.mic_reset_event.set()
            self.condition.notify_all()

    def _estimate_wav_seconds(self, data: bytes) -> float:
        try:
            channels, width, rate, frames = _read_wav(data)
            return len(frames) / max(1, channels * width * rate)
        except Exception:
            return 0.0

    def _play_wav(self, data: bytes, volume: float, msg: _Message) -> tuple[bool, Optional[float]]:
        """Play a WAV or emulate it in null mode. Returns (completed, first_sample_time)."""
        if self._is_interrupted(msg):
            return False, None
        if self.config.backend == "null" or not self.audio_ok or pygame is None:
            started = _now()
            self._mark_speaking(True)
            duration = self._estimate_wav_seconds(data)
            end = time.monotonic() + duration
            while time.monotonic() < end:
                self._drain_events()
                if self._is_interrupted(msg):
                    self._mark_speaking(False)
                    return False, started
                time.sleep(min(0.01, max(0.0, end - time.monotonic())))
            self._mark_speaking(False)
            return True, started
        channel = None
        try:
            sound = pygame.mixer.Sound(file=io.BytesIO(data))
            channel = sound.play()
            if channel is None:
                raise RuntimeError("no free pygame mixer channel")
            channel.set_volume(max(0.0, min(1.0, float(volume))))
            started = _now()
            self._mark_speaking(True)
            while channel.get_busy():
                self._drain_events()
                if self._is_interrupted(msg):
                    channel.stop()
                    self._mark_speaking(False)
                    return False, started
                with self.condition:
                    self.condition.wait(timeout=0.005)
            self._mark_speaking(False)
            return True, started
        except Exception as exc:
            self._mark_speaking(False)
            with self.lock:
                self.audio_ok = False
                self.backend_name = "null"
            self._emit_fault("AUDIO_OUT")
            _debug("WAV playback failed:", exc)
            return False, None

    def _play_tone(self, msg: _Message) -> tuple[bool, Optional[float]]:
        if msg.tone is None:
            return True, None
        key = (msg.tone, msg.tone_ms)
        data = self.tone_cache.get(key)
        if data is None:
            try:
                data = _tone_wav(msg.tone, msg.tone_ms)
                self.tone_cache[key] = data
            except Exception as exc:
                _debug("tone generation failed:", exc)
                return False, None
        default_volume = float(TONE_SPECS[msg.tone].get("volume", 1.0))
        tone_volume = default_volume if msg.tone_volume is None else msg.tone_volume
        with self.lock:
            master = self.master_volume
        return self._play_wav(data, master * tone_volume, msg)

    def _play_speech(self, text: str, msg: _Message) -> tuple[bool, Optional[float]]:
        if self.config.backend == "null" or not self.audio_ok:
            # Print exactly what the speaker would say; emulate speech duration.
            print(f"[voice null] {text}", flush=True)
            started = _now()
            self._mark_speaking(True)
            words = max(1, len(re.findall(r"[A-Za-z0-9']+", text)))
            duration = words * 60.0 / max(1, TTS_RATE_WPM)
            duration += text.count(".") * SENTENCE_GAP_MS / 1000.0
            end = time.monotonic() + duration
            while time.monotonic() < end:
                self._drain_events()
                if self._is_interrupted(msg):
                    self._mark_speaking(False)
                    return False, started
                time.sleep(min(0.01, max(0.0, end - time.monotonic())))
            self._mark_speaking(False)
            return True, started

        data = self._get_or_create_speech(text)
        if data is None:
            # Dynamic speech is intentionally omitted on a TTS fault.  A tone in
            # the same atomic message, if present, has already been played.
            return True, None
        with self.lock:
            master = self.master_volume
        return self._play_wav(data, master, msg)

    def _process_message(self, msg: _Message) -> None:
        started_at: Optional[float] = None
        interrupted = False
        try:
            age_ms = (time.monotonic() - msg.created_mono) * 1000.0
            if age_ms > msg.ttl_ms:
                with self.condition:
                    self._drop_message_locked(msg, "EXPIRED")
                return
            queue_wait = max(0.0, age_ms)
            with self.lock:
                self.stats["max_queue_wait_ms"] = max(self.stats["max_queue_wait_ms"], queue_wait)

            if msg.tone is not None:
                ok, tone_started = self._play_tone(msg)
                if tone_started is not None:
                    started_at = tone_started
                if not ok:
                    interrupted = self._is_interrupted(msg)
                if msg.phrase_text is not None and not self._is_interrupted(msg):
                    if TONE_TO_SPEECH_GAP_MS:
                        end_gap = time.monotonic() + TONE_TO_SPEECH_GAP_MS / 1000.0
                        while time.monotonic() < end_gap:
                            self._drain_events()
                            if self._is_interrupted(msg):
                                interrupted = True
                                break
                            time.sleep(0.005)

            if msg.phrase_text is not None and not self._is_interrupted(msg):
                for repetition in range(msg.repeat):
                    if self._is_interrupted(msg):
                        interrupted = True
                        break
                    ok, speech_started = self._play_speech(msg.phrase_text, msg)
                    if started_at is None and speech_started is not None:
                        started_at = speech_started
                    if not ok:
                        interrupted = self._is_interrupted(msg)
                        break
                    if repetition < msg.repeat - 1:
                        end_gap = time.monotonic() + msg.gap_ms / 1000.0
                        while time.monotonic() < end_gap:
                            self._drain_events()
                            if self._is_interrupted(msg):
                                interrupted = True
                                break
                            time.sleep(0.005)

            if self._is_interrupted(msg):
                interrupted = True
            if started_at is not None:
                with self.lock:
                    self.stats["played"] += 1
            self._queue_event(self._event(VoiceEventType.MESSAGE_DONE, msg_id=msg.msg_id,
                                          started_at=started_at, ended_at=_now(),
                                          interrupted=interrupted))
        except Exception as exc:
            # A malformed WAV/driver exception must not terminate the worker.
            self._emit_fault("AUDIO_OUT")
            _debug("message playback failed:", exc)
            self._queue_event(self._event(VoiceEventType.MESSAGE_DONE, msg_id=msg.msg_id,
                                          started_at=started_at, ended_at=_now(),
                                          interrupted=self._is_interrupted(msg)))
        finally:
            with self.condition:
                if self.current is msg:
                    self.current = None
                self.condition.notify_all()

    def _stop_mixer_now(self) -> None:
        if pygame is not None:
            try:
                pygame.mixer.stop()
            except Exception:
                pass

    # ---------- microphone / Vosk ----------
    def _grammar_phrases(self) -> list[str]:
        phrases = {WAKE_WORD}
        for command_spec in COMMANDS.values():
            for phrase in command_spec["phrases"]:
                normalized = " ".join(str(phrase).lower().split())
                phrases.add(normalized)
                phrases.add(f"{WAKE_WORD} {normalized}")
        return sorted(phrases) + ["[unk]"]

    def _check_model_vocabulary(self, model_path: Path, grammar: list[str]) -> list[str]:
        candidates = [model_path / "graph" / "words.txt", model_path / "words.txt"]
        lexicon = next((path for path in candidates if path.is_file()), None)
        if lexicon is None:
            return []  # Some packaged Vosk models do not expose words.txt.
        try:
            known = set()
            for line in lexicon.read_text(encoding="utf-8", errors="ignore").splitlines():
                parts = line.strip().split()
                if parts:
                    known.add(parts[0].lower())
            required = {word for phrase in grammar if phrase != "[unk]"
                        for word in phrase.split()}
            return sorted(required - known)
        except Exception:
            return []

    def _mic_muted(self) -> bool:
        with self.lock:
            return (not self.enabled or not self.listening or self.speaking or
                    time.monotonic() < self.mute_until)

    def _mic_callback(self, indata, frames, time_info, status) -> None:
        if status:
            _debug("microphone status:", status)
        if self.stop_event.is_set() or self._mic_muted():
            self.mic_reset_event.set()
            return
        try:
            raw = bytes(indata)
            self.mic_audio_queue.put_nowait(raw)
        except queue.Full:
            try:
                self.mic_audio_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self.mic_audio_queue.put_nowait(bytes(indata))
            except queue.Full:
                pass

    def _handle_recognized(self, recognizer: Any) -> None:
        try:
            raw = json.loads(recognizer.Result())
        except Exception:
            return
        text = " ".join(str(raw.get("text", "")).lower().strip().split())
        if not text:
            return
        results = raw.get("result") or []
        confidences = [float(item.get("conf", 0.0)) for item in results if isinstance(item, dict)]
        confidence = sum(confidences) / len(confidences) if confidences else 0.0
        tokens = re.findall(r"[a-z0-9']+", text)

        best: Optional[tuple[int, CommandID, bool]] = None
        for command, spec in COMMANDS.items():
            for phrase in spec["phrases"]:
                phrase_tokens = re.findall(r"[a-z0-9']+", phrase.lower())
                if not phrase_tokens or len(phrase_tokens) > len(tokens):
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
