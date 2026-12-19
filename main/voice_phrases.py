from enum import Enum, IntEnum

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

# =====================================================================
# 2. عقد المحتوى حسب README: الأولوية والنغمات والعبارات
# =====================================================================
class Priority(IntEnum):
    LOW = 1
    NORMAL = 2
    HIGH = 3
    CRITICAL = 4

class Tone(str, Enum):
    NONE = "NONE"
    ALERT_HIGH = "ALERT_HIGH"   # صافرة عالية (1300 Hz)
    ALERT_LOW = "ALERT_LOW"     # نغمة منخفضة للتسلل (320 Hz)
    BEEP = "BEEP"               # نغمة خفيفة (880 Hz)
    SOS = "SOS"                 # إنذار الفرقة (1500 Hz)

TONE_FREQUENCY_HZ = {
    Tone.ALERT_HIGH: 1300,
    Tone.ALERT_LOW: 320,
    Tone.BEEP: 880,
    Tone.SOS: 1500,
}

class PhraseID(str, Enum):
    DRONE = "DRONE"             # يحتاج args={"clock": 1..12}
    PERSON = "PERSON"           # يحتاج args={"clock": 1..12}
    SYSTEM_OFF = "SYSTEM_OFF"
    SYSTEM_ON = "SYSTEM_ON"

# إصدار قاموس الجمل: يدخل في مفتاح الـcache، لذلك يُغيَّر عند تعديل أي نص
PHRASE_DICT_VERSION = "1"

CLOCK_PHRASES = (PhraseID.DRONE, PhraseID.PERSON)

PHRASE_TEMPLATES = {
    PhraseID.DRONE: "Warning! Drone detected, {clock} o'clock",
    PhraseID.PERSON: "Warning! Person detected, {clock} o'clock",
    PhraseID.SYSTEM_OFF: "Emergency stop. System disabled.",
    PhraseID.SYSTEM_ON: "System resumed and active.",
}

def render_phrase(phrase, args=None):
    """يحوّل PhraseID + args إلى نص إنجليزي، ويرفع ValueError عند خطأ في المدخلات"""
    pid = PhraseID(phrase)
    args = dict(args or {})
    if pid in CLOCK_PHRASES:
        clock = args.get("clock")
        if not isinstance(clock, int) or isinstance(clock, bool) or not 1 <= clock <= 12:
            raise ValueError(f"{pid.value} needs args={{'clock': 1..12}}, got {args!r}")
        return PHRASE_TEMPLATES[pid].format(clock=clock)
    if args:
        raise ValueError(f"{pid.value} takes no args, got {args!r}")
    return PHRASE_TEMPLATES[pid]

def cacheable_phrases():
    """كل زوج (phrase, args) يجب تجهيزه مسبقاً كملف WAV في voice_cache"""
    items = [(PhraseID.SYSTEM_OFF, {}), (PhraseID.SYSTEM_ON, {})]
    for pid in CLOCK_PHRASES:
        items += [(pid, {"clock": clock}) for clock in range(1, 13)]
    return items
