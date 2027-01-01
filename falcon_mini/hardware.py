# hardware.py
# يمثّل العتاد المشترك (الكاميرا + ESP32) والوحيد المسموح له بتحريك الزوايا

class FakeHardware:
    def __init__(self):
        self.pan = 0          # زاوية الستيبر الحالية (-175 إلى +175)
        self.tilt = 0         # زاوية السيرفو الحالية (-80 إلى +80)
        self.camera_on = True

    def get_clock_hour(self):
        """تحويل زاوية الستيبر إلى رقم الساعة (من 1 إلى 12)"""
        deg_360 = self.pan % 360
        hour = round(deg_360 / 30) % 12
        return 12 if hour == 0 else hour

    def apply_decision(self, decision):
        """تنفيذ 'بطاقة القرار' القادمة من النمط الفعّال"""
        cmd = decision["cmd"]

        if cmd == "VEL":
            # حركة بالسرعة (نضيف الخطوة على الزاوية الحالية)
            self.camera_on = True
            new_pan = self.pan + decision["pan"]
            new_tilt = self.tilt + decision["tilt"]

            # حاجز حماية الأسلاك ±175° داخل الـ ESP32
            if new_pan > 175 or new_pan < -175:
                print("[ESP32] WARNING: Wire limit reached (+-175 deg)!")
            self.pan = max(-175, min(175, new_pan))
            self.tilt = max(-80, min(80, new_tilt))

        elif cmd == "POS":
            # تثبيت على زاوية محددة
            self.camera_on = True
            self.pan = max(-175, min(175, decision["pan"]))
            self.tilt = max(-80, min(80, decision["tilt"]))

        elif cmd == "SLEEP":
            # عودة آمنة للصفر وإيقاف الكاميرا
            self.pan = 0
            self.tilt = 0
            self.camera_on = False

        print(f"[ESP32] cmd={cmd} | pan={self.pan:+d} deg | tilt={self.tilt:+d} deg | cam={'ON' if self.camera_on else 'OFF'}")

        # إذا احتوت البطاقة على تنبيه، نرسله للصوت والهاتف والفرقة
        if decision["alert"] is not None:
            print(f"[ALERT -> Voice/Phone/Squad] {decision['alert']}")