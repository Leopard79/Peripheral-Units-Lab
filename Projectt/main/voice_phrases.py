# main/voice_phrases.py — عقد المحتوى v1 (يملكه قائد الفريق)
# مسؤول الصوت ينفّذ ولا يغيّر نصاً أو رقماً هنا بدون موافقة قائد الفريق.
# القاعدة: يُضاف ولا يُحذف/يُغيَّر شي قائم بدون موافقة الطرفين.
from enum import Enum

PHRASES_VERSION = 1


class Tone(str, Enum):
    ALERT_HIGH = "ALERT_HIGH"     # خطر مباشر
    ALERT_LOW = "ALERT_LOW"       # تنبيه هادئ (النمط B)
    NOTICE = "NOTICE"             # إشعار قصير (تنبيه فرقة)
    CLEAR = "CLEAR"               # انتهى الخطر
    CONFIRM = "CONFIRM"           # تأكيد
    ERROR = "ERROR"               # عطل


class PhraseID(str, Enum):
    DRONE = "DRONE"
    PERSON = "PERSON"
    SQUAD_DRONE = "SQUAD_DRONE"
    MODE_ALPHA = "MODE_ALPHA"
    MODE_BRAVO = "MODE_BRAVO"
    MODE_CHARLIE = "MODE_CHARLIE"
    STANDBY = "STANDBY"
    NOT_AVAILABLE = "NOT_AVAILABLE"
    TIME = "TIME"
    STATUS = "STATUS"
    GUARD_LOST = "GUARD_LOST"
    LINK_LOST = "LINK_LOST"
    CAMERA_FAULT = "CAMERA_FAULT"
    SENSOR_FAULT = "SENSOR_FAULT"
    MUTED = "MUTED"
    RESUMED = "RESUMED"
    READY = "READY"


class CommandID(str, Enum):
    SET_MODE_A = "SET_MODE_A"
    SET_MODE_B = "SET_MODE_B"
    SET_MODE_C = "SET_MODE_C"
    SET_MODE_D = "SET_MODE_D"
    QUERY_TIME = "QUERY_TIME"
    QUERY_STATUS = "QUERY_STATUS"
    # أوامر جديدة تُضاف هنا فقط


# ───────── النغمات ─────────
# pattern: قائمة (تردد Hz, مدة ms). التردد 0 = صمت.
# duration_ms من main = المجموع المطلوب: كرّر الدورة كاملة round(duration/cycle) مرة (حد أدنى 1)،
# مع fade-in/out بمدة 8ms لمنع الطقطقة. volume: 0..1 (قبل المستوى الرئيسي).
TONE_SPECS = {
    Tone.ALERT_HIGH: {"pattern": [(1000, 110), (0, 40), (1500, 110), (0, 40)], "default_ms": 300, "volume": 0.85},
    Tone.ALERT_LOW:  {"pattern": [(320, 120), (0, 60), (320, 120)],            "default_ms": 300, "volume": 0.35},
    Tone.NOTICE:     {"pattern": [(880, 150)],                                  "default_ms": 150, "volume": 0.60},
    Tone.CLEAR:      {"pattern": [(700, 120), (500, 160)],                      "default_ms": 280, "volume": 0.40},
    Tone.CONFIRM:    {"pattern": [(1200, 80)],                                  "default_ms": 80,  "volume": 0.50},
    Tone.ERROR:      {"pattern": [(400, 100), (0, 60), (400, 100), (0, 60), (400, 100)], "default_ms": 420, "volume": 0.60},
}

TONE_TO_SPEECH_GAP_MS = 120     # فاصل بين النغمة والكلام داخل رسالة واحدة

# ───────── النطق ─────────
TTS_RATE_WPM = 150              # بطيء ومفهوم بالضجيج
SENTENCE_GAP_MS = 250           # صمت عند كل نقطة "." داخل الجملة

# أسماء الساعات. PRONUNCIATION_OVERRIDES للتجربة لاحقاً (مثلاً {5: "fife", 9: "niner"})
CLOCK_WORDS = {1: "one", 2: "two", 3: "three", 4: "four", 5: "five", 6: "six",
               7: "seven", 8: "eight", 9: "nine", 10: "ten", 11: "eleven", 12: "twelve"}
PRONUNCIATION_OVERRIDES = {}    # فارغ افتراضياً

# قوالب الجمل. الحقول بين {} تُملأ من args. لا تضف أو تحذف علامات الترقيم: هي التي تصنع الوقفات.
PHRASES = {
    PhraseID.DRONE:         "Drone. {clock} o'clock.",
    PhraseID.PERSON:        "Person. {clock} o'clock.",
    PhraseID.SQUAD_DRONE:   "{who}. Drone.",
    PhraseID.MODE_ALPHA:    "Mode alpha.",
    PhraseID.MODE_BRAVO:    "Mode bravo.",
    PhraseID.MODE_CHARLIE:  "Mode charlie.",
    PhraseID.STANDBY:       "Standby.",
    PhraseID.NOT_AVAILABLE: "Not available.",
    PhraseID.TIME:          "Time. {time}.",
    PhraseID.STATUS:        "{mode_phrase} {squad_phrase}",
    PhraseID.GUARD_LOST:    "Guard lost.",
    PhraseID.LINK_LOST:     "Link lost.",
    PhraseID.CAMERA_FAULT:  "Camera fault.",
    PhraseID.SENSOR_FAULT:  "Sensor fault.",
    PhraseID.MUTED:         "Muted.",
    PhraseID.RESUMED:       "Resumed.",
    PhraseID.READY:         "Falcon ready.",
}

# الحقول المطلوبة بـargs لكل جملة (غير المذكورة: بدون args). نقص أو قيمة غير صالحة = MESSAGE_DROPPED(BAD_ARGS)
PHRASE_ARGS = {
    PhraseID.DRONE:       ("clock",),            # int من 1 إلى 12
    PhraseID.PERSON:      ("clock",),
    PhraseID.SQUAD_DRONE: ("ids",),              # list[int] أرقام جنود 1..250
    PhraseID.TIME:        ("hour", "minute"),    # 0..23 و 0..59
    PhraseID.STATUS:      ("mode", "peers"),     # mode: "alpha"|"bravo"|"charlie"|"standby" ، peers: int >= 0
}

# قواعد بناء الحقول المركّبة (أرقام تُنطق بالإنجليزية الكاملة، بدون مكتبات خارجية):
#  who (SQUAD_DRONE):  ids مرتبة تصاعدياً بدون تكرار
#       1 جندي  → "Soldier three"
#       2       → "Soldiers one and three"
#       3       → "Soldiers one, three, and five"
#       4 أو أكثر → "Several soldiers"
#  time (TIME): نظام 24 ساعة عسكري، أربعة أرقام
#       16:15 → "sixteen fifteen"     16:05 → "sixteen oh five"      16:00 → "sixteen hundred"
#       08:30 → "zero eight thirty"   00:10 → "zero zero ten"        12:00 → "twelve hundred"
#  mode_phrase (STATUS): "alpha"→"Mode alpha." ، "bravo"→"Mode bravo." ، "charlie"→"Mode charlie." ، "standby"→"Standby."
#  squad_phrase (STATUS): peers=0 → "Squad offline."   peers=2 → "Squad two online."   peers=1 → "Squad one online."
#  clock: CLOCK_WORDS[clock] (أو PRONUNCIATION_OVERRIDES إن وُجد)

# ───────── المستويات والتوقيتات ─────────
SPEECH_TARGET_RMS_DBFS = -18.0  # طبّع كل الجمل لنفس القوة
PEAK_LIMIT_DBFS = -1.0
MASTER_VOLUME_DEFAULT = 0.8     # 0..1
MASTER_VOLUME_MAX = 1.0
MIC_MUTE_TAIL_MS = 300          # كتم المايك أثناء أي صوت وبعده بهالمدة
QUEUE_MAX_PENDING = 16

# ───────── الأوامر الصوتية ─────────
WAKE_WORD = "falcon"
MIN_CONFIDENCE = 0.75           # متوسط ثقة الكلمات (يُضبط بالاختبار)
COMMAND_COOLDOWN_MS = 1500      # تجاهل نفس الأمر إذا تكرر خلال هالمدة

COMMANDS = {
    CommandID.SET_MODE_A:   {"phrases": ("mode alpha",),   "needs_wake_word": False},
    CommandID.SET_MODE_B:   {"phrases": ("mode bravo",),   "needs_wake_word": False},
    CommandID.SET_MODE_C:   {"phrases": ("mode charlie",), "needs_wake_word": False},
    CommandID.SET_MODE_D:   {"phrases": ("standby",),      "needs_wake_word": True},   # إطفاء الحماية بالغلط خطر
    CommandID.QUERY_TIME:   {"phrases": ("time",),         "needs_wake_word": False},
    CommandID.QUERY_STATUS: {"phrases": ("status",),       "needs_wake_word": False},
}
