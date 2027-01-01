# mode_b.py — النمط B: العين العمياء (توجيه ثم قفل ومراقبة)

class ModeB:
    def __init__(self):
        self.locked = False

    def on_enter(self):
        self.locked = False
        print("[MODE B] Entered: Blind-Spot Guard (Use 'joy' to aim, 'lock' to fix)")

    def step(self, hw, event):
        if event == "lock":
            self.locked = not self.locked
            status = "LOCKED (Guarding)" if self.locked else "UNLOCKED (Aiming)"
            print(f"[MODE B] Status changed -> {status}")
            return {"cmd": "VEL", "pan": 0, "tilt": 0, "alert": None}

        # قبل القفل: التوجيه بالـ Joystick
        if not self.locked:
            if event == "joy":
                return {"cmd": "VEL", "pan": 40, "tilt": 10, "alert": None}
            return {"cmd": "VEL", "pan": 0, "tilt": 0, "alert": None}

        # بعد القفل: تثبيت الزاوية ومراقبة أي متسلل
        alert_msg = "INTRUDER SPOTTED! Snapshot sent to phone." if event == "intruder" else None
        return {"cmd": "POS", "pan": hw.pan, "tilt": hw.tilt, "alert": alert_msg}

    def on_exit(self):
        self.locked = False
        print("[MODE B] Exited cleanly")