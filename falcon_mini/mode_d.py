# mode_d.py — النمط D: السكون وحفظ الطاقة

class ModeD:
    def on_enter(self):
        print("[MODE D] Entered: Standby (Returning home & turning camera OFF)")

    def step(self, hw, event):
        return {"cmd": "SLEEP", "pan": 0, "tilt": 0, "alert": None}

    def on_exit(self):
        print("[MODE D] Waking up from Standby")