# mode_a.py — النمط A: درع السماء (مسح ثم تتبع)

class ModeA:
    def __init__(self):
        self.state = "SCANNING"
        self.scan_dir = 1  # +1 يمين، -1 يسار

    def on_enter(self):
        self.state = "SCANNING"
        print("[MODE A] Entered: Anti-Drone (SCANNING)")

    def step(self, hw, event):
        # محاكاة ظهور درون أو اختفائه
        if event == "drone":
            self.state = "TRACKING"
        elif event == "lost":
            self.state = "SCANNING"

        if self.state == "SCANNING":
            # مسح ذهاباً وإياباً داخل حدود الأسلاك
            if hw.pan >= 160:
                self.scan_dir = -1
            elif hw.pan <= -160:
                self.scan_dir = 1
            return {"cmd": "VEL", "pan": 30 * self.scan_dir, "tilt": 0, "alert": None}

        # حالة التتبع وحساب اتجاه الساعة
        hour = hw.get_clock_hour()
        return {
            "cmd": "VEL",
            "pan": 15,
            "tilt": 5,
            "alert": f"DRONE DETECTED at {hour} o'clock!"
        }

    def on_exit(self):
        self.state = "SCANNING"
        print("[MODE A] Exited cleanly (Kalman reset)")