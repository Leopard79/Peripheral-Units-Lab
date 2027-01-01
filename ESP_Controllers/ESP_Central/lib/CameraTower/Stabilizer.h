#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <MPU6050_light.h>

struct PIDAxis {
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float integral = 0.0f;
    float dFilt = 0.0f;   // مرشح تمرير منخفض للحد التفاضلي
};

struct MPUData {
    float ax = 0.0f;      // التسارع الخطي (g)
    float ay = 0.0f;
    float az = 0.0f;
    float accMag = 0.0f;  // محصلة التسارع sqrt(ax^2 + ay^2 + az^2) لكشف السقوط
    float gx = 0.0f;      // السرعة الزاوية (deg/s)
    float gy = 0.0f;
    float gz = 0.0f;
    float roll = 0.0f;    // زاوية Roll المفلترة (درجة)
    float pitch = 0.0f;   // زاوية Pitch المفلترة (درجة)
    bool isValid = false; // حالة اتصال الحساس في آخر قراءة
};

class Stabilizer {
public:
    void printConfig(Print &out);
    Stabilizer(uint8_t pitchPin, uint8_t rollPin, uint8_t mpuSda = 21, uint8_t mpuScl = 22);

    // التهيئة والتحديث غير المعطّل
    bool begin(float hz = 200.0f);
    bool update();

    // ضبط معدل التحديث وثوابت PID
    void setUpdateRate(float hz);
    void setPitchPID(float kp, float ki, float kd);
    void setRollPID(float kp, float ki, float kd);

    // تعديل إمالة القاعدة من main.cpp (مطلق أو نسبي)
    void setTargets(float pitchDeg, float rollDeg);
    void adjustTargets(float deltaPitchDeg, float deltaRollDeg);
    void resetTargets();

    // إعدادات المحركات والحساس
    void setServoCenter(float pitchCenter, float rollCenter);
    void setServoLimits(float pitchMin, float pitchMax, float rollMin, float rollMax);
    void setServoDirection(int8_t pitchDir, int8_t rollDir);
    void setGyroSigns(int8_t gxSign, int8_t gySign);
    void setUpsideDown(bool upsideDown);
    void setDeadband(float deadbandDeg);

    // التحكم بحالة التشغيل
    void setEnable(bool enable);
    void resetIntegrals();

    // دوال القراءة (Getters)
    float getRoll() const;
    float getPitch() const;
    float getTargetPitch() const;
    float getTargetRoll() const;
    float getPitchServoAngle() const;
    float getRollServoAngle() const;
    MPUData getMPUData() const;

    // ───────── إضافات التشخيص والمعايرة وإيقاف المحركين (النمط D) ─────────
    bool     isHealthy() const;
    uint32_t getRecoveryCount() const;

    bool calibrateGyro();
    bool isCalibrating() const;
    bool lastCalibrationOk() const;

    void park();
    bool isParked() const;
    bool release();
    bool resume();

private:
    enum class State : uint8_t {
        ACTIVE = 0,
        PARKING,
        PARKED,
        RELEASED
    };

    void readAndFilterIMU(float dt);
    void seedAnglesFromAccel();
    void runStabilization(float dt);
    void stepParking(float dt);
    void stepCalibration();
    float computePID(PIDAxis &axis,
                     float target,
                     float current,
                     float gyroRate,
                     float dt,
                     float minOut,
                     float maxOut);
    void writeServoFloat(ESP32PWM &pwm, float angleDeg, float minDeg, float maxDeg, float &lastPulseUs);
    bool pingMPU();
    bool checkMPUHealth();
    void recoverI2C();
    bool attemptRecovery();
    void handleSensorFailure(uint32_t nowMs);

    // حالة التشغيل والتوقيت
    bool _initialized = false;
    bool _enabled = true;
    State _state = State::ACTIVE;
    uint32_t _lastUpdateUs = 0;
    uint32_t _updateIntervalUs = 5000; // 200Hz
    uint32_t _lastHealthMs = 0;
    static constexpr uint32_t HEALTH_CHECK_MS = 250;

    // الصحة والاسترجاع بالتأخير التصاعدي
    bool _mpuHealthy = false;
    uint32_t _recoveryCount = 0;
    uint32_t _lastRecoveryAttemptMs = 0;
    uint8_t _recoveryBackoffIdx = 0;

    // إزاحات الجيروسكوب المحفوظة وحالة المعايرة غير الحاجبة
    float _gyroOffsetX = 0.0f;
    float _gyroOffsetY = 0.0f;
    float _gyroOffsetZ = 0.0f;
    bool _calibrating = false;
    bool _lastCalibrationOk = false;
    uint16_t _calibCount = 0;
    float _calibMean[3] = {0.0f, 0.0f, 0.0f};
    float _calibM2[3]   = {0.0f, 0.0f, 0.0f};

    // الحساس والبيانات
    MPU6050 _mpu{Wire};
    static constexpr uint8_t MPU_ADDR = 0x68;
    MPUData _mpuData;

    float _rollAngle = 0.0f;
    float _pitchAngle = 0.0f;
    float _yawAngle = 0.0f;
    float _rollRate = 0.0f;
    float _pitchRate = 0.0f;

    float _targetPitch = 0.0f;
    float _targetRoll = 0.0f;

    bool _upsideDown = true;
    float _alpha = 0.98f;
    int8_t _gxSign = -1;
    int8_t _gySign = -1;

    // قنوات PWM عالية الدقة (16-bit على Timer 0 بدلاً من 10-bit الافتراضية)
    ESP32PWM _pitchPwm;
    ESP32PWM _rollPwm;

    // ثوابت PID المحسوبة من نموذج النظام (FOPDT + SIMC):
    //                kp      ki      kd      integral  dFilt
    PIDAxis _pitchPID{0.60f, 12.50f, 0.008f,  0.0f,     0.0f};
    // ملاحظة لـ Roll: القيمة 0.85/13.50 آمنة مع الخلوص الحالي (1.37°).
    // بعد شدّ الوصلات الميكانيكية يمكنك رفعها إلى {1.05f, 16.50f, 0.006f}.
    PIDAxis _rollPID {0.85f, 13.50f, 0.006f,  0.0f,     0.0f};

    uint8_t _pitchPin;
    uint8_t _rollPin;
    uint8_t _mpuSda;
    uint8_t _mpuScl;

    static constexpr uint32_t SERVO_PWM_FREQ_HZ  = 50;
    static constexpr uint8_t  SERVO_PWM_RES_BITS = 16;     // 0.305us/step على ESP32 الكلاسيكي (14-bit على S3/C3)
    static constexpr float    PULSE_MIN_US       = 500.0f;
    static constexpr float    PULSE_MAX_US       = 2400.0f;

    int8_t _pitchDir = 1;
    int8_t _rollDir = 1;

    // تنبيه: في اختبار القياس أعطت 88° زاوية منصة -12.35° (الأفق الفعلي كان ~103.4°)،
    // وأعطت 98° زاوية منصة -1.84° (الأفق الفعلي ~100.4°). تحقق منهما على سطح أفقي تماماً.
    float _pitchCenter = 88.0f;
    float _pitchMin    = 43.0f;
    float _pitchMax    = 133.0f;
    float _rollCenter  = 98.0f;
    float _rollMin     = 53.0f;
    float _rollMax     = 143.0f;
    float _deadband    = 0.25f; // خُفّضت من 0.9f بعد حل مشكلة تكميم 10-bit

    float _pitchServoAngle = _pitchCenter;
    float _rollServoAngle  = _rollCenter;

    float _lastPitchPulseUs = -1.0f;
    float _lastRollPulseUs  = -1.0f;
};