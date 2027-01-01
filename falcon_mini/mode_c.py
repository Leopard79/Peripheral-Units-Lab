# mode_c.py — النمط C: المنظار المباشر (بث حي + تحكم يدوي)

class ModeC:
    def on_enter(self):
        print("[MODE C] Entered: Tactical Periscope (Live MJPEG Stream ON)")

    def step(self, hw, event):
        print("[MODE C] Streaming live video to phone...")
        if event == "joy":
            return {"cmd": "VEL", "pan": -30, "tilt": 15, "alert": None}
        return {"cmd": "VEL", "pan": 0, "tilt": 0, "alert": None}

    def on_exit(self):
        print("[MODE C] Live stream stopped, exited cleanly")