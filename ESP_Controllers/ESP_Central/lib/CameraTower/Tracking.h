#pragma once

#include <Arduino.h>
#include <ESP32Servo.h>
#include <AccelStepper.h>

class Tracking {
public:
    Tracking(uint8_t stepPin1, uint8_t stepPin2, uint8_t stepPin3, uint8_t stepPin4, uint8_t tiltServoPin);

    void begin();
    void update(); // يجب استدعاؤها باستمرار في loop() دون delay()

    void setYawCenter(); // اعتبار النقطة الحالية هي المركز (نقطة الصفر)
    void setYawLimits(float min, float max);
    void setYawDirection(int8_t dir); // +1 افتراضي، أو -1 لعكس اتجاه الدوران
    void setStepsPerRevolution(float stepsPerRev); // الافتراضي 4096 لنمط HALF4WIRE

    void setTiltCenter(float center);
    void setTiltLimits(float min, float max);

    void setYawAngle(float angle);  // تعيين زاوية التدوير المطلقة (درجة)
    void setTiltAngle(float angle); // تعيين زاوية الإمالة المطلقة (درجة)

    void rotateYaw(float degrees);  // التدوير مع عقارب الساعة موجب، وعكس عقارب الساعة سالب
    void rotateTilt(float degrees); // الإمالة للأعلى سالبة، والإمالة للأسفل موجبة

    void centerYaw();  // العودة إلى مركز الـ Yaw (0 درجة)
    void centerTilt(); // العودة إلى مركز الـ Tilt (_tiltCenter)
    void goHome();     // إعادة المحورين إلى المركز

    void stopYaw();        // إيقاف تدريجي بسلاسة (مع تباطؤ)
    void emergencyStop();  // إيقاف فوري
    void releaseStepper(); // فصل التغذية عن ملفات المحرك الخطوي لمنع السخونة
    void setAutoRelease(bool enable, uint32_t delayMs = 500);

    void setYawSpeed(float speed);               // تعيين سرعة التدوير (درجة/ثانية)
    void setYawAcceleration(float acceleration); // تعيين تسارع التدوير (درجة/ثانية^2)

    float getYawAngle() const;
    float getYawTarget() const;
    long  getYawSteps() const;
    bool  isYawMoving() const;
    float getTiltAngle() const;

private:
    long  degreesToSteps(float degrees) const;
    float stepsToDegrees(long steps) const;
    void  writeTiltServo(float angleDeg);
    static float clampFloat(float val, float minVal, float maxVal);

    static constexpr int   PULSE_MIN_US       = 500;
    static constexpr int   PULSE_MAX_US       = 2400;
    static constexpr float MIN_YAW_SPEED_DPS  = 2.0f;
    static constexpr float MAX_YAW_SPEED_DPS  = 88.0f;  // ~1000 خطوة/ثانية (الحد الأقصى الآمن لـ 28BYJ-48)
    static constexpr float MIN_YAW_ACCEL_DPS2 = 5.0f;
    static constexpr float MAX_YAW_ACCEL_DPS2 = 120.0f; // ~1365 خطوة/ثانية^2

    uint8_t _stepPin1;
    uint8_t _stepPin2;
    uint8_t _stepPin3;
    uint8_t _stepPin4;
    uint8_t _tiltServoPin;

    mutable AccelStepper _stepper;
    Servo _tiltServo;

    bool     _initialized    = false;
    bool     _coilsEnergized = false;
    bool     _autoRelease    = true;
    uint32_t _releaseDelayMs = 500;
    uint32_t _lastMoveMs     = 0;

    float  _stepsPerRev = 4096.0f;
    float  _stepsPerDeg = 4096.0f / 360.0f;
    int8_t _yawDir      = 1;

    float _yawAngle       = 0.0f;
    float _yawTargetAngle = 0.0f;
    float _tiltAngle      = 165.0f;

    float _yawSpeed        = 60.0f; // درجة/ثانية (قيمة متزنة وآمنة مع وزن الكاميرا)
    float _yawAcceleration = 60.0f; // درجة/ثانية^2

    float _yawCenter =  0.0f;
    float _yawMin    = -180.0f;
    float _yawMax    =  180.0f;

    float _tiltCenter = 165.0f;
    float _tiltMin    = 0.0f;
    float _tiltMax    = 180.0f;
};