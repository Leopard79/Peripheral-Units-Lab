"""
واجهة قسم الصوت v1 (حسب README).
الاستخدام: start() ثم announce() / set_enabled() ثم stop().
"""

import os
import threading
from dataclasses import dataclass

try:
    from . import voice_system as vs
    from .voice_phrases import (
        CommandID, INTENT_MAPPER, ALLOWED_GRAMMAR,
        Priority, Tone, PhraseID, render_phrase,
    )
except ImportError:
    import voice_system as vs
    from voice_phrases import (
        CommandID, INTENT_MAPPER, ALLOWED_GRAMMAR,
        Priority, Tone, PhraseID, render_phrase,
    )

_BASE_DIR = os.path.dirname(os.path.abspath(__file__))

@dataclass
class VoiceConfig:
    model_path: str = "model_en"        # يُقبل مساراً نسبياً لمجلد التشغيل أو لمجلد الملف
    backend: str = "auto"               # "auto" = أجهزة حقيقية، "null" = بلا أجهزة (اختبار)
    enable_listening: bool = True       # تشغيل الميكروفون و Vosk
    input_device: object = None         # رقم جهاز أو اسمه (sounddevice)
    output_device: object = None        # اسم جهاز pygame.mixer (نصّ فقط)

_state_lock = threading.Lock()
_started = False
_listen_thread = None
_listen_stop = None

def _resolve_model_path(path):
    if os.path.isabs(path) or os.path.isdir(path):
        return os.path.abspath(path)
    return os.path.join(_BASE_DIR, path)

def _require_started():
    if not _started:
        raise RuntimeError("voice_api.start() must be called first")

def start(event_cb, config=None):
    """
    تشغيل قسم الصوت. event_cb يُستدعى من خيوط الصوت، لذا يجب أن يضع الحدث في طابور فقط.
    يرفع استثناءً إذا كان الموديل غير موجود أو الإعدادات خاطئة.
    """
    global _started, _listen_thread, _listen_stop
    if not callable(event_cb):
        raise TypeError("event_cb must be callable")

    cfg = config or VoiceConfig()
    if cfg.backend not in ("auto", "null"):
        raise ValueError(f"unknown backend: {cfg.backend!r}")

    # التحقق من كل شيء قبل أي تغيير في الحالة
    listen = cfg.enable_listening and cfg.backend == "auto"
    model_path = None
    if listen:
        model_path = _resolve_model_path(cfg.model_path)
        if not os.path.isdir(model_path):
            raise FileNotFoundError(f"Vosk model folder not found: {model_path}")

    with _state_lock:
        if _started:
            raise RuntimeError("voice already started; call stop() first")

        vs.set_event_sink(event_cb)
        if cfg.backend == "null":
            vs.enable_null_backend()
        else:
           vs.init_audio_hardware(cfg.output_device)
           vs.build_phrase_cache()
           print("[TEST] Skipping phrase cache for speaker test.", flush=True)


        vs.start_announcer()

        if listen:
            _listen_stop = threading.Event()
            _listen_thread = vs.start_voice_module(
                main_callback=vs.route_command,
                model_path=model_path,
                input_device=cfg.input_device,
                blocking=False,
                stop_event=_listen_stop,
            )

        _started = True

    vs._emit_event({"type": "READY", "backend": cfg.backend, "listening": listen})

def announce(tone=Tone.NONE, tone_ms=0, phrase=None, args=None, priority=Priority.NORMAL,
             interrupt=False, ttl_ms=None, key=None, repeat=1):
    """
    إضافة تنبيه للطابور (غير حاجب).
    - tone / tone_ms: نغمة قبل النطق ومدتها بالميلي ثانية
    - phrase / args: عبارة من PhraseID مع معاملاتها، مثل {"clock": 2}
    - priority: الأعلى يُشغَّل أولاً
    - interrupt: يقطع التنبيه الجاري إذا كانت أولويته أقل أو تساويه
    - ttl_ms: يُلغى التنبيه إذا لم يبدأ خلال هذه المدة
    - key: التنبيه الجديد بنفس المفتاح يستبدل المعلّق القديم
    - repeat: عدد مرات التشغيل
    """
    _require_started()

    tone = Tone(tone)
    priority = Priority(priority)
    if phrase is not None:
        phrase = PhraseID(phrase)
        render_phrase(phrase, args)          # يرفع ValueError عند خطأ في args
    if tone is not Tone.NONE and tone_ms <= 0:
        raise ValueError("tone_ms must be > 0 when a tone is given")
    if tone is Tone.NONE and phrase is None:
        raise ValueError("announce needs a tone or a phrase")
    if repeat < 1:
        raise ValueError("repeat must be >= 1")
    if ttl_ms is not None and ttl_ms <= 0:
        raise ValueError("ttl_ms must be > 0")

    item = vs.Announcement(
        tone=tone,
        tone_ms=int(tone_ms),
        phrase=phrase,
        args=args,
        priority=priority,
        ttl_ms=ttl_ms,
        key=key,
        repeat=int(repeat),
    )
    vs.enqueue_announcement(item, interrupt=bool(interrupt))

def set_enabled(enabled):
    """تشغيل النظام أو إيقافه (نفس منطق زر الطوارئ). الإيقاف يلغي التنبيهات المعلّقة."""
    _require_started()
    vs.set_system_enabled(enabled, vs.route_command)

def stop():
    """إيقاف قسم الصوت وتحرير العتاد"""
    global _started, _listen_thread, _listen_stop
    with _state_lock:
        if not _started:
            return
        if _listen_stop is not None:
            _listen_stop.set()
        if _listen_thread is not None:
            _listen_thread.join(timeout=2)
        vs.stop_announcer()
        vs.shutdown_hardware()
        _listen_thread = None
        _listen_stop = None
        _started = False
    vs._emit_event({"type": "STOPPED"})

__all__ = [
    "VoiceConfig", "start", "announce", "set_enabled", "stop",
    "Priority", "Tone", "PhraseID",
    "CommandID", "INTENT_MAPPER", "ALLOWED_GRAMMAR",
    "send_audio_warning", "activate_mode_from_main", "update_vitals_from_main",
    "toggle_emergency_power", "check_keyboard_emergency",
    "on_voice_message_received", "parse_vosk_message", "start_voice_module",
    "list_audio_devices",
]

try:
    from .voice_system import (  # noqa: E402  (re-exports for legacy callers)
        send_audio_warning,
        activate_mode_from_main,
        update_vitals_from_main,
        toggle_emergency_power,
        check_keyboard_emergency,
        on_voice_message_received,
        parse_vosk_message,
        start_voice_module,
        list_audio_devices,
    )
except ImportError:
    from voice_system import (
        send_audio_warning,
        activate_mode_from_main,
        update_vitals_from_main,
        toggle_emergency_power,
        check_keyboard_emergency,
        on_voice_message_received,
        parse_vosk_message,
        start_voice_module,
        list_audio_devices,
    )
