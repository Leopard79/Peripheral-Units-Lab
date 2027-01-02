import math
import time
import cv2
import numpy as np


class AutoExposure:
    """
    تعريض تلقائي مخصص لتتبع الدرون:
    - يفرض سقفاً أفتح exp_bright=-4 لضمان بقاء الكاميرا عند 25-30 FPS.
    - يستخدم Gain الهاردوير عند الحاجة فقط (مع فحص تلقائي إن كانت الكاميرا تدعمه).
    - عند locked=True: يجمّد التعديلات البسيطة أثناء تتبع الدرون، لكنه يسمح بقفزات الطوارئ.
    """

    def __init__(
        self, cap,
        exp_bright=-4, exp_dark=-12, start_exp=-5,
        target=110, k=0.6, max_step=3, wait_frames=5,
        burnt_th=240, black_th=10,
        burnt_limit=5.0, black_limit=15.0,
        coarse_hi=180, coarse_lo=25,
        margin=3.0, hist_ttl=1.5, min_dwell=0.8,
        use_gain=True, gain_step=15, gain_max=100,
    ):
        self.cap = cap
        self.exp_bright, self.exp_dark = exp_bright, exp_dark
        self.target, self.k, self.max_step = target, k, max_step
        self.wait_frames = wait_frames
        self.burnt_th, self.black_th = burnt_th, black_th
        self.burnt_limit, self.black_limit = burnt_limit, black_limit
        self.coarse_hi, self.coarse_lo = coarse_hi, coarse_lo
        self.margin, self.hist_ttl, self.min_dwell = margin, hist_ttl, min_dwell
        self.gain_ok, self.gain_step, self.gain_max = use_gain, gain_step, gain_max

        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)  # وضع يدوي على DirectShow
        cap.set(cv2.CAP_PROP_AUTO_WB, 0)

        self.exp = None
        self.gain = None
        self._apply(max(exp_dark, min(exp_bright, start_exp)), 0)

        self.hist = {}
        self.cooldown = 8
        self.stats = {}
        self._gain_probe = None
        self._gain_fail = 0
        self._last_change = 0.0
        self._t_change = None

    def _apply(self, exp=None, gain=None):
        if exp is not None and exp != self.exp:
            self.cap.set(cv2.CAP_PROP_EXPOSURE, exp)
            self.exp = exp
        if gain is not None and gain != self.gain:
            self.cap.set(cv2.CAP_PROP_GAIN, gain)
            self.gain = gain

    def set_exposure(self, value):
        """تحكم يدوي للاختبار (مقيّد ضمن الحدود الآمنة)."""
        self._apply(max(self.exp_dark, min(self.exp_bright, value)), None)
        self.cooldown = self.wait_frames

    def measure(self, frame):
        small = cv2.resize(frame, (160, 120), interpolation=cv2.INTER_AREA)
        g = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        burnt = float((g >= self.burnt_th).mean() * 100.0)
        black = float((g <= self.black_th).mean() * 100.0)
        return {
            "mean": float(g.mean()),
            "std": float(g.std()),
            "burnt": burnt,
            "black": black,
            "unusable": burnt + black,
            "limit": False,
        }

    def _brighter(self, n=1):
        if self.exp < self.exp_bright:
            return min(self.exp_bright, self.exp + n), self.gain
        if self.gain_ok and self.gain < self.gain_max:
            return self.exp, min(self.gain_max, self.gain + self.gain_step)
        return self.exp, self.gain

    def _darker(self, n=1, coarse=False):
        if coarse:
            return max(self.exp_dark, self.exp - n), 0
        if self.gain > 0:
            return self.exp, max(0, self.gain - self.gain_step)
        return max(self.exp_dark, self.exp - n), self.gain

    def update(self, frame, locked=False):
        """
        مرّر لها الفريم الخام (raw_frame) قبل أي معالجة برمجية.
        locked=True يثبّت التعريض أثناء تتبع الدرون، ويسمح فقط بقفزة طوارئ عند العمى المفاجئ.
        """
        s = self.measure(frame)
        self.stats = s

        if self.cooldown > 0:
            self.cooldown -= 1
            return s

        now = time.time()
        cur = (self.exp, self.gain)
        mean = max(s["mean"], 1.0)

        # التحقق من استجابة الكاميرا للـ Gain
        if self._gain_probe is not None:
            before, self._gain_probe = self._gain_probe, None
            if abs(s["mean"] - before) / max(before, 1.0) < 0.05:
                self._gain_fail += 1
                if self._gain_fail >= 2:
                    self.gain_ok = False
                    self._apply(gain=0)
                    self.cooldown = self.wait_frames
                    print("[AE] Camera ignores Gain -> falling back to software brightening")
                    return s
            else:
                self._gain_fail = 0

        # القفل الذكي: أثناء تتبع الدرون نتجاهل التعديلات العادية، ونتدخل فقط عند العمى المفاجئ
        if locked:
            emergency_bright = (s["burnt"] > 50.0) or (mean > self.coarse_hi + 15)
            emergency_dark = (mean < self.coarse_lo) and (self.exp < self.exp_bright)
            if not (emergency_bright or emergency_dark):
                return s

        self.hist[cur] = (s["unusable"], now)
        too_bright = s["burnt"] > self.burnt_limit
        too_dark = s["black"] > self.black_limit

        coarse = True
        if s["burnt"] > 60:
            new = self._darker(self.max_step, coarse=True)
        elif mean > self.coarse_hi:
            n = max(1, min(self.max_step, round(math.log(mean / self.target) / self.k)))
            new = self._darker(n, coarse=True)
        elif mean < self.coarse_lo:
            n = max(1, min(self.max_step, round(math.log(self.target / mean) / self.k)))
            new = self._brighter(n)
        else:
            coarse = False
            if not (too_bright or too_dark):
                new = cur
            elif now - self._last_change < self.min_dwell:
                return s
            else:
                go_dark = too_bright and (not too_dark or s["burnt"] > s["black"])
                new = self._darker(1) if go_dark else self._brighter(1)
                if new == cur:
                    s["limit"] = True
                else:
                    rec = self.hist.get(new)
                    if rec and now - rec[1] < self.hist_ttl and rec[0] > s["unusable"] - self.margin:
                        new = cur

        if coarse:
            if new == cur:
                s["limit"] = True
            else:
                self.hist.clear()

        if new != cur:
            print(f"[AE] exp {cur[0]} gain {cur[1]} -> exp {new[0]} gain {new[1]} | "
                  f"mean={s['mean']:.0f} burnt={s['burnt']:.1f}% black={s['black']:.1f}%")
            if new[1] > cur[1]:
                self._gain_probe = s["mean"]
            if self._t_change is None:
                self._t_change = now
            self._apply(*new)
            self.cooldown = self.wait_frames
            self._last_change = now
        elif self._t_change is not None:
            print(f"[AE] Settled at exp={self.exp} gain={self.gain} after {now - self._t_change:.2f}s")
            self._t_change = None

        return s


class AdaptiveEnhancer:
    """
    بديل مطوّر عن SkyEnhancer يعمل بوضعين دون التأثير على FPS:
    1) SKY (exp <= -7): CLAHE + حدة خفيفة لإبراز الدرون أمام السماء الساطعة.
    2) LOW_LIGHT (عند exp_bright والسطوع منخفض): جاما تكيّفية سريعة (LUT) + CLAHE لطيف بدون حدة.
    3) OFF (إضاءة طبيعية): لا يستهلك أي وقت معالجة.
    """

    def __init__(
        self,
        sky_on_exp=-7,
        sky_off_exp=-5,
        low_target=100.0,
        min_gamma=0.45,
        smooth=0.15,
        use_low_clahe=True,
    ):
        self.sky_on_exp = sky_on_exp
        self.sky_off_exp = sky_off_exp
        self.low_target = low_target
        self.min_gamma = min_gamma
        self.smooth = smooth
        self.use_low_clahe = use_low_clahe

        self.clahe_sky = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        self.clahe_low = cv2.createCLAHE(clipLimit=1.8, tileGridSize=(8, 8))

        self.mode = "OFF"
        self.sky_active = False
        self.gamma = 1.0
        self._lut_gamma = 1.0
        self._lut = np.arange(256, dtype=np.uint8)

    def _rebuild_lut(self):
        inv = np.arange(256, dtype=np.float32) / 255.0
        self._lut = np.clip((inv ** self.gamma) * 255.0, 0, 255).astype(np.uint8)
        self._lut_gamma = self.gamma

    def update_state(self, exp, exp_bright, raw_mean):
        # 1) فحص وضع السماء (مع hysteresis)
        if exp <= self.sky_on_exp:
            self.sky_active = True
        elif exp >= self.sky_off_exp:
            self.sky_active = False

        if self.sky_active:
            self.mode = "SKY"
            self.gamma = 1.0
            return self.mode

        # 2) فحص وضع الإضاءة الضعيفة (فقط عند بلوغ الحد الأفتح الآمن للفريمات)
        if exp >= exp_bright and raw_mean < self.low_target:
            safe_mean = max(raw_mean, 5.0)
            target_gamma = math.log(self.low_target / 255.0) / math.log(safe_mean / 255.0)
            target_gamma = max(self.min_gamma, min(1.0, target_gamma))
        else:
            target_gamma = 1.0

        # تنعيم الجاما لمنع الوميض المفاجئ أمام YOLO
        self.gamma = (1.0 - self.smooth) * self.gamma + self.smooth * target_gamma
        if abs(self.gamma - self._lut_gamma) > 0.015:
            self._rebuild_lut()

        self.mode = "LOW_LIGHT" if self.gamma < 0.96 else "OFF"
        return self.mode

    def apply(self, frame):
        if self.mode == "OFF":
            return frame

        if self.mode == "LOW_LIGHT":
            # تفتيح سريع للظلال عبر جدول بحث LUT (< 0.3ms)
            out = cv2.LUT(frame, self._lut)
            if self.use_low_clahe and self.gamma < 0.90:
                ycrcb = cv2.cvtColor(out, cv2.COLOR_BGR2YCrCb)
                y, cr, cb = cv2.split(ycrcb)
                ycrcb = cv2.merge((self.clahe_low.apply(y), cr, cb))
                out = cv2.cvtColor(ycrcb, cv2.COLOR_YCrCb2BGR)
            return out

        # وضع السماء (SKY): تحسين تباين وحدّة خفيفة
        ycrcb = cv2.cvtColor(frame, cv2.COLOR_BGR2YCrCb)
        y, cr, cb = cv2.split(ycrcb)
        out = cv2.cvtColor(cv2.merge((self.clahe_sky.apply(y), cr, cb)), cv2.COLOR_YCrCb2BGR)
        blur = cv2.GaussianBlur(out, (0, 0), 1.5)
        return cv2.addWeighted(out, 1.4, blur, -0.4, 0)