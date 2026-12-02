#include "Stabilizer.h"
#include <math.h>

Stabilizer::Stabilizer(uint8_t pitchPin, uint8_t rollPin, uint8_t mpuSda, uint8_t mpuScl)
    : _pitchPin(pitchPin),
      _rollPin(rollPin),
      _mpuSda(mpuSda),
      _mpuScl(mpuScl) {}

bool Stabilizer::begin(float hz) {
    setUpdateRate(hz);

    // 1. تهيئة ناقل I2C بسرعة 100kHz ومهلة حماية ضد التجمد بسبب ضجيج المحركات
    Wire.begin(_mpuSda, _mpuScl);
    Wire.setClock(100000);
    Wire.setTimeOut(50);

    // 2. الاتصال بحساس MPU-6050 وضبط المدى (±500 deg/s للجايرو، ±8g للتسارع لكشف السقوط)
    byte status = _mpu.begin(1, 2);
    if (status != 0) {
        recoverI2C();
        status = _mpu.begin(1, 2);
        if (status != 0) {
            _mpuData.isValid = false;
            _initialized = false;
            return false;
        }
    }

    // تفعيل مرشح الترددات المنخفضة الداخلي DLPF (~44Hz) لامتصاص اهتزاز محركات MG996R
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1A);
    Wire.write(0x03);
    Wire.endTransmission(true);

    // 3. تخصيص مؤقتات PWM لـ ESP32 وتشغيل المحركين بالتسلسل لتقليل تيار البدء اللحظي
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);

    _pitchServo.setPeriodHertz(50);
    _pitchServo.attach(_pitchPin, PULSE_MIN_US, PULSE_MAX_US);
    _pitchServoAngle = _pitchCenter;
    writeServoFloat(_pitchServo, _pitchServoAngle, _pitchMin, _pitchMax);
    delay(200);

    _rollServo.setPeriodHertz(50);
    _rollServo.attach(_rollPin, PULSE_MIN_US, PULSE_MAX_US);
    _rollServoAngle = _rollCenter;
    writeServoFloat(_rollServo, _rollServoAngle, _rollMin, _rollMax);
    delay(500); // انتظار استقرار القاعدة قبل معايرة الجايروسكوب

    // 4. معايرة الجايروسكوب فقط (تجنب تعديل Acc Offset للحفاظ على دقة الحساس المقلوب)
    _mpu.calcOffsets(true, false);

    // 5. تهيئة الزوايا الابتدائية من التسارع مباشرة منعاً لأي قفزة عند بدء التشغيل
    _mpu.update();
    float ax = _mpu.getAccX();
    float ay = _mpu.getAccY();
    float az = _upsideDown ? -_mpu.getAccZ() : _mpu.getAccZ();

    _rollAngle  = atan2f(ay, az) * RAD_TO_DEG;
    _pitchAngle = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
    _yawAngle   = 0.0f;

    _mpuData.ax = ax;
    _mpuData.ay = ay;
    _mpuData.az = az;
    _mpuData.accMag = sqrtf(ax * ax + ay * ay + az * az);
    _mpuData.roll = _rollAngle;
    _mpuData.pitch = _pitchAngle;
    _mpuData.isValid = true;

    resetIntegrals();
    _lastUpdateUs = micros();
    _lastHealthMs = millis();
    _initialized = true;
    return true;
}

bool Stabilizer::update() {
    if (!_initialized) {
        return false;
    }

    // 1. فحص دوري لصحة I2C ووضع سكون الحساس كل 250ms
    uint32_t nowMs = millis();
    if (nowMs - _lastHealthMs >= HEALTH_CHECK_MS) {
        _lastHealthMs = nowMs;
        if (!checkMPUHealth()) {
            _mpuData.isValid = false;
            recoverI2C();
            if (_mpu.begin(1, 2) == 0) {
                Wire.beginTransmission(MPU_ADDR);
                Wire.write(0x1A);
                Wire.write(0x03);
                Wire.endTransmission(true);
            }
            _lastUpdateUs = micros();
            return false;
        }
    }

    // 2. جدولة غير معطّلة (Non-Blocking) لحلقة التثبيت وفق التردد المحدد
    uint32_t nowUs = micros();
    uint32_t elapsedUs = nowUs - _lastUpdateUs;
    if (elapsedUs < _updateIntervalUs) {
        return false;
    }
    _lastUpdateUs = nowUs;

    float dt = static_cast<float>(elapsedUs) * 1e-6f;
    if (dt <= 0.0f || dt > 0.05f) {
        dt = static_cast<float>(_updateIntervalUs) * 1e-6f;
    }

    // 3. قراءة الحساس وتحديث المرشح التكميلي وهيكل MPUData
    readAndFilterIMU(dt);

    if (!_enabled) {
        return true; // تتوفر قراءة جديدة للـ MPU حتى عند إيقاف التثبيت
    }

    // 4. حساب أقصى تصحيح مسموح لكل محور بناءً على حدوده الميكانيكية
    float pitchUp   = fabsf(_pitchMax - _pitchCenter);
    float pitchDown = fabsf(_pitchCenter - _pitchMin);
    float pitchMaxOut = (pitchUp > pitchDown) ? pitchUp : pitchDown;

    float rollUp   = fabsf(_rollMax - _rollCenter);
    float rollDown = fabsf(_rollCenter - _rollMin);
    float rollMaxOut = (rollUp > rollDown) ? rollUp : rollDown;

    // 5. حساب أوامر PID وتطبيقها على محركي MG996R
    float pitchOut = computePID(_pitchPID, _targetPitch, _pitchAngle, _pitchRate, dt, pitchMaxOut);
    float rollOut  = computePID(_rollPID,  _targetRoll,  _rollAngle,  _rollRate,  dt, rollMaxOut);

    _pitchServoAngle = constrain(_pitchCenter + (_pitchDir * pitchOut), _pitchMin, _pitchMax);
    _rollServoAngle  = constrain(_rollCenter  + (_rollDir  * rollOut),  _rollMin,  _rollMax);

    writeServoFloat(_pitchServo, _pitchServoAngle, _pitchMin, _pitchMax);
    writeServoFloat(_rollServo,  _rollServoAngle,  _rollMin,  _rollMax);

    return true;
}

void Stabilizer::readAndFilterIMU(float dt) {
    _mpu.update();

    float ax = _mpu.getAccX();
    float ay = _mpu.getAccY();
    float az = _upsideDown ? -_mpu.getAccZ() : _mpu.getAccZ();

    _rollRate  = _gxSign * _mpu.getGyroX();
    _pitchRate = _gySign * _mpu.getGyroY();
    float yawRate = _upsideDown ? -_mpu.getGyroZ() : _mpu.getGyroZ();

    // حساب زوايا التسارع حول الصفر مباشرة دون قفزة ±180°
    float accRoll  = atan2f(ay, az) * RAD_TO_DEG;
    float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

    // المرشح التكميلي (Complementary Filter)
    _rollAngle  = _alpha * (_rollAngle  + _rollRate  * dt) + (1.0f - _alpha) * accRoll;
    _pitchAngle = _alpha * (_pitchAngle + _pitchRate * dt) + (1.0f - _alpha) * accPitch;
    _yawAngle  += yawRate * dt;

    // تحديث هيكل البيانات المرسل إلى main.cpp (لتحليل السقوط على الحاسوب)
    _mpuData.ax = ax;
    _mpuData.ay = ay;
    _mpuData.az = az;
    _mpuData.accMag = sqrtf(ax * ax + ay * ay + az * az);
    _mpuData.gx = _rollRate;
    _mpuData.gy = _pitchRate;
    _mpuData.gz = yawRate;
    _mpuData.roll = _rollAngle;
    _mpuData.pitch = _pitchAngle;
    _mpuData.isValid = true;
}

float Stabilizer::computePID(PIDAxis &axis,
                             float target,
                             float current,
                             float gyroRate,
                             float dt,
                             float maxOut) {
    float error = target - current;

    // المنطقة الميتة لمنع طنين محركات MG996R حول نقطة الاستواء
    if (fabsf(error) < _deadband) {
        error = 0.0f;
    }

    // الحد التناسبي (P)
    float pTerm = axis.kp * error;

    // الحد التكاملي (I) يحمل زاوية التعويض الدائمة مع حماية Anti-Windup
    axis.integral += axis.ki * error * dt;
    axis.integral = constrain(axis.integral, -maxOut, maxOut);

    // الحد التفاضلي (D) من الجايروسكوب مباشرة لتخفيف الضجيج ومنع القفزة عند تغيير الهدف
    float dTerm = -axis.kd * gyroRate;

    float output = pTerm + axis.integral + dTerm;
    return constrain(output, -maxOut, maxOut);
}

void Stabilizer::writeServoFloat(Servo &servo, float angleDeg, float minDeg, float maxDeg) {
    float clamped = constrain(angleDeg, minDeg, maxDeg);
    clamped = constrain(clamped, 0.0f, 180.0f);
    int pulseUs = static_cast<int>(
        lroundf(PULSE_MIN_US + (clamped / 180.0f) * (PULSE_MAX_US - PULSE_MIN_US))
    );
    servo.writeMicroseconds(pulseUs);
}

bool Stabilizer::checkMPUHealth() {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x6B); // سجل PWR_MGMT_1
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(MPU_ADDR, static_cast<uint8_t>(1)) != 1) {
        return false;
    }
    uint8_t pwrReg = Wire.read();
    return (pwrReg & 0x40) == 0; // البت 6 = 1 يعني دخول الحساس في وضع السكون
}

void Stabilizer::recoverI2C() {
    Wire.end();
    pinMode(_mpuSda, INPUT_PULLUP);
    pinMode(_mpuScl, OUTPUT);

    // 9 نبضات ساعة لتحرير خط SDA إذا كان معلّقاً من قِبل الحساس
    for (int i = 0; i < 9; i++) {
        digitalWrite(_mpuScl, LOW);
        delayMicroseconds(5);
        digitalWrite(_mpuScl, HIGH);
        delayMicroseconds(5);
    }

    Wire.begin(_mpuSda, _mpuScl);
    Wire.setClock(100000);
    Wire.setTimeOut(50);
}

// ============================================================
//  دوال الضبط والأوامر (Setters)
// ============================================================
void Stabilizer::setUpdateRate(float hz) {
    float clampedHz = constrain(hz, 20.0f, 500.0f);
    _updateIntervalUs = static_cast<uint32_t>(1000000.0f / clampedHz);
}

void Stabilizer::setPitchPID(float kp, float ki, float kd) {
    _pitchPID.kp = (kp >= 0.0f) ? kp : 0.0f;
    _pitchPID.ki = (ki >= 0.0f) ? ki : 0.0f;
    _pitchPID.kd = (kd >= 0.0f) ? kd : 0.0f;
}

void Stabilizer::setRollPID(float kp, float ki, float kd) {
    _rollPID.kp = (kp >= 0.0f) ? kp : 0.0f;
    _rollPID.ki = (ki >= 0.0f) ? ki : 0.0f;
    _rollPID.kd = (kd >= 0.0f) ? kd : 0.0f;
}

void Stabilizer::setTargets(float pitchDeg, float rollDeg) {
    _targetPitch = constrain(pitchDeg, -45.0f, 45.0f);
    _targetRoll  = constrain(rollDeg,  -45.0f, 45.0f);
}

void Stabilizer::adjustTargets(float deltaPitchDeg, float deltaRollDeg) {
    setTargets(_targetPitch + deltaPitchDeg, _targetRoll + deltaRollDeg);
}

void Stabilizer::resetTargets() {
    _targetPitch = 0.0f;
    _targetRoll  = 0.0f;
}

void Stabilizer::setServoCenter(float pitchCenter, float rollCenter) {
    _pitchCenter = constrain(pitchCenter, 0.0f, 180.0f);
    _rollCenter  = constrain(rollCenter,  0.0f, 180.0f);
}

void Stabilizer::setServoLimits(float pitchMin, float pitchMax, float rollMin, float rollMax) {
    _pitchMin = constrain(pitchMin, 0.0f, 180.0f);
    _pitchMax = constrain(pitchMax, _pitchMin, 180.0f);
    _rollMin  = constrain(rollMin,  0.0f, 180.0f);
    _rollMax  = constrain(rollMax,  _rollMin,  180.0f);
}

void Stabilizer::setServoDirection(int8_t pitchDir, int8_t rollDir) {
    _pitchDir = (pitchDir >= 0) ? 1 : -1;
    _rollDir  = (rollDir  >= 0) ? 1 : -1;
}

void Stabilizer::setGyroSigns(int8_t gxSign, int8_t gySign) {
    _gxSign = (gxSign >= 0) ? 1 : -1;
    _gySign = (gySign >= 0) ? 1 : -1;
}

void Stabilizer::setUpsideDown(bool upsideDown) {
    _upsideDown = upsideDown;
}

void Stabilizer::setDeadband(float deadbandDeg) {
    _deadband = (deadbandDeg >= 0.0f) ? deadbandDeg : 0.0f;
}

void Stabilizer::setEnable(bool enable) {
    if (enable && !_enabled && _initialized) {
        // انتقال سلس (Bumpless Transfer) بدءاً من موضع المحركين الحالي
        _pitchPID.integral = (_pitchServoAngle - _pitchCenter) * _pitchDir;
        _rollPID.integral  = (_rollServoAngle  - _rollCenter)  * _rollDir;
    } else if (!enable) {
        resetIntegrals();
    }
    _enabled = enable;
}

void Stabilizer::resetIntegrals() {
    _pitchPID.integral = 0.0f;
    _rollPID.integral  = 0.0f;
}

// ============================================================
//  دوال القراءة (Getters)
// ============================================================
float Stabilizer::getRoll() const { return _rollAngle; }
float Stabilizer::getPitch() const { return _pitchAngle; }
float Stabilizer::getTargetPitch() const { return _targetPitch; }
float Stabilizer::getTargetRoll() const { return _targetRoll; }
float Stabilizer::getPitchServoAngle() const { return _pitchServoAngle; }
float Stabilizer::getRollServoAngle() const { return _rollServoAngle; }
MPUData Stabilizer::getMPUData() const { return _mpuData; }