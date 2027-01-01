# main.py — المنسّق الرئيسي (شغّل هذا الملف)

from hardware import FakeHardware
from mode_a import ModeA
from mode_b import ModeB
from mode_c import ModeC
from mode_d import ModeD

# 1. تشغيل الجهاز الثابت (مرة واحدة فقط)
hw = FakeHardware()

# 2. تجهيز الأشرطة الأربعة في قاموس بسيط
modes = {
    "a": ModeA(),
    "b": ModeB(),
    "c": ModeC(),
    "d": ModeD(),
}

# 3. البداية الآمنة في وضع السكون D
current_mode = modes["d"]
current_mode.on_enter()

print("===============================================================")
print("Falcon Eye Mini-System Ready!")
print("  Switch mode : a | b | c | d")
print("  Events      : [Enter]=next frame | drone | lost | joy | lock | intruder")
print("  Exit        : q")
print("===============================================================")

# 4. الحلقة الرئيسية (تمثل دورة كل إطار)
while True:
    user_cmd = input("\nCommand > ").strip().lower()

    if user_cmd == "q":
        current_mode.on_exit()
        hw.apply_decision({"cmd": "SLEEP", "pan": 0, "tilt": 0, "alert": None})
        print("[MAIN] Safe shutdown complete.")
        break

    # تبديل الشريط بنظافة عند كتابة a أو b أو c أو d
    if user_cmd in modes:
        current_mode.on_exit()
        hw.apply_decision({"cmd": "VEL", "pan": 0, "tilt": 0, "alert": None})
        current_mode = modes[user_cmd]
        current_mode.on_enter()
        decision = current_mode.step(hw, "")
        hw.apply_decision(decision)
        continue

    # تنفيذ خطوة واحدة في الشريط الفعّال وتمرير قراره للعتاد
    decision = current_mode.step(hw, user_cmd)
    hw.apply_decision(decision)