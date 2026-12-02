#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <MPU6050_light.h>

struct PIDAxis {
    float kp = 0.5f;
    float ki = 4.0f;
    float kd = 0.02f;
    float integral = 0.0f; // integral limit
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

private:
    // دوال داخلية مساعدة تُنفّذ في Stabilizer.cpp
    void readAndFilterIMU(float dt);
    float computePID(PIDAxis &axis, float target, float current, float gyroRate, float dt, float maxOut);
    void writeServoFloat(Servo &servo, float angleDeg, float minDeg, float maxDeg);
    bool checkMPUHealth();
    void recoverI2C();

    // حالة التشغيل والتوقيت
    bool _initialized = false;
    bool _enabled = true;
    uint32_t _lastUpdateUs = 0;
    uint32_t _updateIntervalUs = 5000; // 200Hz
    uint32_t _lastHealthMs = 0;
    static constexpr uint32_t HEALTH_CHECK_MS = 250;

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
    float _alpha = 0.98f; // معامل المرشح التكميلي
    int8_t _gxSign = -1;
    int8_t _gySign = -1;

    // المحركات والمتحكم
    Servo _pitchServo;
    Servo _rollServo;
    PIDAxis _pitchPID;
    PIDAxis _rollPID;

    uint8_t _pitchPin;
    uint8_t _rollPin;
    uint8_t _mpuSda;
    uint8_t _mpuScl;

    static constexpr int PULSE_MIN_US = 500;
    static constexpr int PULSE_MAX_US = 2400;

    int8_t _pitchDir = 1;
    int8_t _rollDir = 1;

    float _pitchCenter = 88.0f;
    float _pitchMin = 43.0f;
    float _pitchMax = 133.0f;
    float _rollCenter = 98.0f;
    float _rollMin = 53.0f;
    float _rollMax = 143.0f;
    float _deadband = 0.3f;

    float _pitchServoAngle = _pitchCenter;
    float _rollServoAngle = _rollCenter;
};