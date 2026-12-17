# main/voice_api.py — عقد الواجهة v1 (توقيعات وأنواع فقط، التنفيذ بـ voice_system.py)
# القاعدة: يُضاف ولا يُحذف/يُغيَّر شي قائم بدون موافقة الطرفين.
from dataclasses import dataclass
from enum import Enum, IntEnum
from typing import Callable, Optional

from voice_phrases import Tone, PhraseID, CommandID

API_VERSION = 1


class Priority(IntEnum):
    LOW = 0          # معلومة غير مستعجلة
    NORMAL = 1       # ردود الاستعلام وتأكيد الأنماط
    HIGH = 2         # تنبيهات تكتيكية، أعطال
    CRITICAL = 3     # خطر مباشر (درون جديد)


class VoiceEventType(str, Enum):
    READY = "READY"                       # كل شي جاهز (الموديل + تجهيز الجمل)
    COMMAND = "COMMAND"                   # أمر صوتي معتمد
    MESSAGE_DONE = "MESSAGE_DONE"         # رسالة انتهت (أو انقطعت: interrupted)
    MESSAGE_DROPPED = "MESSAGE_DROPPED"   # رسالة ما نُطقت (reason)
    FAULT = "FAULT"                       # عطل: reason = "MIC" | "TTS" | "AUDIO_OUT" | "MODEL"
    FAULT_CLEARED = "FAULT_CLEARED"       # عاد العطل لطبيعته (نفس reason)


@dataclass(frozen=True)
class VoiceEvent:
    type: VoiceEventType
    timestamp: float                      # time.time()
    command: Optional[CommandID] = None   # COMMAND
    confidence: Optional[float] = None    # COMMAND، 0..1
    msg_id: Optional[int] = None          # MESSAGE_DONE / MESSAGE_DROPPED
    reason: Optional[str] = None          # DROPPED: "EXPIRED"|"REPLACED"|"CANCELLED"|"DISABLED"|"QUEUE_FULL"|"BAD_ARGS"
                                          # FAULT / FAULT_CLEARED: انظر أعلاه
    started_at: Optional[float] = None    # MESSAGE_DONE: لحظة بدء أول عينة صوت
    ended_at: Optional[float] = None      # MESSAGE_DONE: لحظة النهاية
    interrupted: bool = False             # MESSAGE_DONE: قُطعت بأولوية أعلى أو cancel


@dataclass
class VoiceConfig:
    model_path: str = "model_en"          # مجلد موديل Vosk الإنجليزي
    input_device: Optional[str] = None    # اسم أو رقم جهاز المايك، None = الافتراضي
    output_device: Optional[str] = None   # None = الافتراضي
    cache_dir: str = "voice_cache"        # تخزين الجمل المجهّزة
    backend: str = "auto"                 # "auto" | "null" (null = بدون صوت حقيقي، للاختبار)
    enable_listening: bool = True         # تشغيل التعرف على الأوامر


@dataclass(frozen=True)
class VoiceState:
    ready: bool
    enabled: bool                         # False بعد set_enabled(False)
    listening: bool
    speaking: bool                        # في صوت جاري الآن
    current_msg_id: Optional[int]
    current_priority: Optional[Priority]
    queued: int                           # عدد الرسائل المعلّقة
    mic_ok: bool
    tts_ok: bool
    audio_ok: bool
    backend: str                          # "real" | "null"


@dataclass(frozen=True)
class VoiceStats:                         # الحقول تُضاف بالنهاية فقط
    announced: int
    played: int
    dropped_expired: int
    dropped_replaced: int
    dropped_cancelled: int
    dropped_disabled: int
    dropped_queue_full: int
    dropped_bad_args: int
    preempted: int
    max_queue_wait_ms: float
    commands_accepted: int
    commands_rejected: int                # ثقة منخفضة / بدون كلمة التنبيه المطلوبة / مكرر
    faults: int


@dataclass(frozen=True)
class AudioDevice:
    index: int
    name: str
    is_input: bool
    is_output: bool


# ───────── تشغيل ─────────
def start(on_event: Callable[[VoiceEvent], None], config: Optional[VoiceConfig] = None) -> bool: ...
def stop() -> None: ...

# ───────── الكلام والنغمات (قلب العقد) ─────────
def announce(*,
             phrase: Optional[PhraseID] = None,
             args: Optional[dict] = None,        # {"clock": 2} / {"ids": [1, 3]} / {"hour": 16, "minute": 15} / {"mode": "alpha", "peers": 2}
             tone: Optional[Tone] = None,
             tone_ms: Optional[int] = None,      # None = الافتراضي من voice_phrases
             volume: Optional[float] = None,     # 0..1 للنغمة فقط. None = الافتراضي
             priority: Priority = Priority.NORMAL,
             interrupt: bool = False,
             ttl_ms: int = 3000,
             key: Optional[str] = None,
             repeat: int = 1,
             gap_ms: int = 350) -> Optional[int]: ...

def cancel(msg_id: int) -> bool: ...
def cancel_all(max_priority: Optional[Priority] = None) -> int: ...

# ───────── تحكم ─────────
def set_enabled(enabled: bool) -> None: ...
def set_master_volume(volume: float) -> None: ...
def set_listening(enabled: bool) -> None: ...

# ───────── استعلام ─────────
def is_busy() -> bool: ...
def get_state() -> VoiceState: ...
def get_stats() -> VoiceStats: ...
def list_audio_devices() -> list[AudioDevice]: ...
