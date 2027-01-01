#include "Stabilizer.h"
#include <math.h>

namespace {
    // ثوابت الركن والمعايرة والاسترجاع والتحكم (داخلياً فقط)
    constexpr float    PARK_RATE_DPS          = 40.0f;   // أقصى سرعة رجوع للمنتصف (درجة/ث)
    constexpr float    MAX_STAB_SLEW_DPS      = 200.0f;  // ~85% من السرعة المقاسة (236-255 deg/s)
    constexpr float    PARK_TOLERANCE_DEG     = 1.0f;    // مسافة الوصول المعتمدة لـ PARKED
    constexpr float    D_FILTER_ALPHA         = 0.25f;   // مرشح تمرير منخفض للحد التفاضلي (~9Hz عند 200Hz)
    constexpr float    PULSE_HYST_US          = 1.5f;    // عتبة مانعة للرعشة (~0.14°) بدلاً من 4us
    constexpr uint8_t  MPU_DLPF_CFG           = 0x04;    // ~21Hz (تأخير 8.3ms بدلاً من 13.4ms في 0x05)
    constexpr uint16_t CALIB_SAMPLES          = 400;     // ~2 ثانية عند 200Hz
    constexpr float    CALIB_MAX_STDDEV_DPS   = 1.0f;
    constexpr float    CALIB_MAX_MEAN_DPS     = 20.0f;
    constexpr uint32_t I2C_CLOCK_HZ           = 100000;
    constexpr uint16_t I2C_TIMEOUT_MS         = 15;
    constexpr uint32_t RECOVERY_BACKOFF_MS[]  = {250, 1000, 2000, 5000};
    constexpr uint8_t  RECOVERY_BACKOFF_COUNT =
        sizeof(RECOVERY_BACKOFF_MS) / sizeof(RECOVERY_BACKOFF_MS[0]);
}

Stabilizer::Stabilizer(uint8_t pitchPin, uint8_t rollPin, uint8_t mpuSda, uint8_t mpuScl)
    : _pitchPin(pitchPin),
      _rollPin(rollPin),
      _mpuSda(mpuSda),
      _mpuScl(mpuScl) {}

bool Stabilizer::begin(float hz) {
    setUpdateRate(hz);

    _initialized = false;
    _mpuHealthy = false;
    _mpuData.isValid = false;
    _calibrating = false;
    _lastCalibrationOk = false;
    _recoveryCount = 0;
    _recoveryBackoffIdx = 0;
    _state = State::ACTIVE;
    _enabled = true;

    // 1. تهيئة ناقل I2C بسرعة 100kHz ومهلة حماية قصيرة ضد التجمد
    Wire.begin(_mpuSda, _mpuScl);
    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);

    // 2. الاتصال بحساس MPU-6050 وضبط المدى (±500 deg/s للجايرو، ±8g للتسارع)
    byte status = _mpu.begin(1, 2);
    if (status != 0) {
        recoverI2C();
        status = _mpu.begin(1, 2);
        if (status != 0) {
            return false;
        }
    }

    // تفعيل مرشح DLPF (~21Hz) لتقليل التأخير الزمني مع امتصاص اهتزاز MG996R
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1A);
    Wire.write(MPU_DLPF_CFG);
    Wire.endTransmission(true);

    // 3. حجز المؤقت 0 لقنوات 16-bit PWM (يبقى Timer 1 محجوزاً لقسم Tracking)
    ESP32PWM::allocateTimer(0);

    if (_pitchPwm.attached()) _pitchPwm.detachPin(_pitchPin);
    if (_rollPwm.attached())  _rollPwm.detachPin(_rollPin);

    // تشغيل المحركين بالتسلسل لتقليل تيار البدء اللحظي
    _lastPitchPulseUs = -1.0f;
    _lastRollPulseUs  = -1.0f;

    _pitchPwm.attachPin(_pitchPin, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
    _pitchServoAngle = constrain(_pitchCenter, _pitchMin, _pitchMax);
    writeServoFloat(_pitchPwm, _pitchServoAngle, _pitchMin, _pitchMax, _lastPitchPulseUs);
    delay(200);

    _rollPwm.attachPin(_rollPin, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
    _rollServoAngle = constrain(_rollCenter, _rollMin, _rollMax);
    writeServoFloat(_rollPwm, _rollServoAngle, _rollMin, _rollMax, _lastRollPulseUs);
    delay(400); // انتظار استقرار القاعدة قبل معايرة الجايروسكوب

    // 4. معايرة الجايروسكوب وحفظ الإزاحات
    _mpu.calcOffsets(true, false);
    _gyroOffsetX = _mpu.getGyroXoffset();
    _gyroOffsetY = _mpu.getGyroYoffset();
    _gyroOffsetZ = _mpu.getGyroZoffset();

    // 5. تهيئة الزوايا الابتدائية من التسارع مباشرة
    _yawAngle = 0.0f;
    seedAnglesFromAccel();

    resetIntegrals();
    _lastUpdateUs = micros();
    _lastHealthMs = millis();
    _lastRecoveryAttemptMs = _lastHealthMs;
    _mpuHealthy = true;
    _initialized = true;
    return true;
}

bool Stabilizer::update() {
    if (!_initialized) {
        return false;
    }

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

    if (_state == State::PARKING) {
        stepParking(dt);
    }

    uint32_t nowMs = millis();

    if (!_mpuHealthy) {
        uint32_t waitMs = RECOVERY_BACKOFF_MS[_recoveryBackoffIdx];
        if (nowMs - _lastRecoveryAttemptMs >= waitMs) {
            _lastRecoveryAttemptMs = nowMs;
            if (attemptRecovery()) {
                _mpuHealthy = true;
                _recoveryBackoffIdx = 0;
                _recoveryCount++;
                _lastHealthMs = nowMs;
                seedAnglesFromAccel();
                _lastUpdateUs = micros();
                return true;
            }
            if (_recoveryBackoffIdx < RECOVERY_BACKOFF_COUNT - 1) {
                _recoveryBackoffIdx++;
            }
        }
        return false;
    }

    bool healthyNow = true;
    if (nowMs - _lastHealthMs >= HEALTH_CHECK_MS) {
        _lastHealthMs = nowMs;
        healthyNow = checkMPUHealth();
    } else {
        healthyNow = pingMPU();
    }

    if (!healthyNow) {
        handleSensorFailure(nowMs);
        return false;
    }

    readAndFilterIMU(dt);

    if (_calibrating) {
        stepCalibration();
    }

    if (_state == State::ACTIVE && _enabled) {
        runStabilization(dt);
    }

    return true;
}

void Stabilizer::seedAnglesFromAccel() {
    _mpu.update();

    float ax = _mpu.getAccX();
    float ay = _mpu.getAccY();
    float az = _upsideDown ? -_mpu.getAccZ() : _mpu.getAccZ();

    _rollRate  = _gxSign * _mpu.getGyroX();
    _pitchRate = _gySign * _mpu.getGyroY();
    float yawRate = _upsideDown ? -_mpu.getGyroZ() : _mpu.getGyroZ();

    _rollAngle  = atan2f(ay, az) * RAD_TO_DEG;
    _pitchAngle = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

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

void Stabilizer::readAndFilterIMU(float dt) {
    _mpu.update();

    float ax = _mpu.getAccX();
    float ay = _mpu.getAccY();
    float az = _upsideDown ? -_mpu.getAccZ() : _mpu.getAccZ();
    float accMag = sqrtf(ax * ax + ay * ay + az * az);

    if (accMag < 0.1f) {
        _mpuData.isValid = false;
        return;
    }

    _rollRate  = _gxSign * _mpu.getGyroX();
    _pitchRate = _gySign * _mpu.getGyroY();
    float yawRate = _upsideDown ? -_mpu.getGyroZ() : _mpu.getGyroZ();

    _rollAngle  += _rollRate  * dt;
    _pitchAngle += _pitchRate * dt;
    _yawAngle   += yawRate    * dt;

    if (accMag >= 0.85f && accMag <= 1.15f) {
        float accRoll  = atan2f(ay, az) * RAD_TO_DEG;
        float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
        _rollAngle  = _alpha * _rollAngle  + (1.0f - _alpha) * accRoll;
        _pitchAngle = _alpha * _pitchAngle + (1.0f - _alpha) * accPitch;
    }

    _mpuData.ax = ax;
    _mpuData.ay = ay;
    _mpuData.az = az;
    _mpuData.accMag = accMag;
    _mpuData.gx = _rollRate;
    _mpuData.gy = _pitchRate;
    _mpuData.gz = yawRate;
    _mpuData.roll = _rollAngle;
    _mpuData.pitch = _pitchAngle;
    _mpuData.isValid = true;
}

void Stabilizer::runStabilization(float dt) {
    float pLimA = (_pitchMin - _pitchCenter) * _pitchDir;
    float pLimB = (_pitchMax - _pitchCenter) * _pitchDir;
    float pitchMinOut = (pLimA < pLimB) ? pLimA : pLimB;
    float pitchMaxOut = (pLimA < pLimB) ? pLimB : pLimA;

    float rLimA = (_rollMin - _rollCenter) * _rollDir;
    float rLimB = (_rollMax - _rollCenter) * _rollDir;
    float rollMinOut = (rLimA < rLimB) ? rLimA : rLimB;
    float rollMaxOut = (rLimA < rLimB) ? rLimB : rLimA;

    float pitchOut = computePID(_pitchPID, _targetPitch, _pitchAngle, _pitchRate, dt, pitchMinOut, pitchMaxOut);
    float rollOut  = computePID(_rollPID,  _targetRoll,  _rollAngle,  _rollRate,  dt, rollMinOut,  rollMaxOut);

    float targetPitchServo = constrain(_pitchCenter + (_pitchDir * pitchOut), _pitchMin, _pitchMax);
    float targetRollServo  = constrain(_rollCenter  + (_rollDir  * rollOut),  _rollMin,  _rollMax);

    float maxStep = MAX_STAB_SLEW_DPS * dt;
    _pitchServoAngle += constrain(targetPitchServo - _pitchServoAngle, -maxStep, maxStep);
    _rollServoAngle  += constrain(targetRollServo  - _rollServoAngle,  -maxStep, maxStep);

    writeServoFloat(_pitchPwm, _pitchServoAngle, _pitchMin, _pitchMax, _lastPitchPulseUs);
    writeServoFloat(_rollPwm,  _rollServoAngle,  _rollMin,  _rollMax,  _lastRollPulseUs);
}

void Stabilizer::stepParking(float dt) {
    const float maxStep = PARK_RATE_DPS * dt;
    const float pitchTarget = constrain(_pitchCenter, _pitchMin, _pitchMax);
    const float rollTarget  = constrain(_rollCenter,  _rollMin,  _rollMax);

    float pitchDiff = pitchTarget - _pitchServoAngle;
    if (fabsf(pitchDiff) <= maxStep) {
        _pitchServoAngle = pitchTarget;
    } else {
        _pitchServoAngle += (pitchDiff > 0.0f) ? maxStep : -maxStep;
    }

    float rollDiff = rollTarget - _rollServoAngle;
    if (fabsf(rollDiff) <= maxStep) {
        _rollServoAngle = rollTarget;
    } else {
        _rollServoAngle += (rollDiff > 0.0f) ? maxStep : -maxStep;
    }

    bool pitchDone = fabsf(_pitchServoAngle - pitchTarget) <= PARK_TOLERANCE_DEG;
    bool rollDone  = fabsf(_rollServoAngle  - rollTarget)  <= PARK_TOLERANCE_DEG;

    if (pitchDone && rollDone) {
        _pitchServoAngle = pitchTarget;
        _rollServoAngle  = rollTarget;
        _state = State::PARKED;
    }

    writeServoFloat(_pitchPwm, _pitchServoAngle, _pitchMin, _pitchMax, _lastPitchPulseUs);
    writeServoFloat(_rollPwm,  _rollServoAngle,  _rollMin,  _rollMax,  _lastRollPulseUs);
}

void Stabilizer::stepCalibration() {
    float rawG[3] = {
        _mpu.getGyroX() + _mpu.getGyroXoffset(),
        _mpu.getGyroY() + _mpu.getGyroYoffset(),
        _mpu.getGyroZ() + _mpu.getGyroZoffset()
    };

    _calibCount++;
    float invN = 1.0f / static_cast<float>(_calibCount);
    for (int i = 0; i < 3; ++i) {
        float delta = rawG[i] - _calibMean[i];
        _calibMean[i] += delta * invN;
        float delta2 = rawG[i] - _calibMean[i];
        _calibM2[i] += delta * delta2;
    }

    if (_calibCount < CALIB_SAMPLES) {
        return;
    }

    bool ok = true;
    for (int i = 0; i < 3; ++i) {
        float variance = _calibM2[i] / static_cast<float>(CALIB_SAMPLES - 1);
        float stdDev = sqrtf(variance > 0.0f ? variance : 0.0f);
        if (stdDev > CALIB_MAX_STDDEV_DPS || fabsf(_calibMean[i]) > CALIB_MAX_MEAN_DPS) {
            ok = false;
            break;
        }
    }

    if (ok) {
        _gyroOffsetX = _calibMean[0];
        _gyroOffsetY = _calibMean[1];
        _gyroOffsetZ = _calibMean[2];
        _mpu.setGyroOffsets(_gyroOffsetX, _gyroOffsetY, _gyroOffsetZ);
        _lastCalibrationOk = true;
    } else {
        _lastCalibrationOk = false;
    }

    _calibrating = false;
}

float Stabilizer::computePID(PIDAxis &axis,
                             float target,
                             float current,
                             float gyroRate,
                             float dt,
                             float minOut,
                             float maxOut) {
    float error = target - current;

    // منطقة ميتة ناعمة (Soft Deadband)
    if (fabsf(error) <= _deadband) {
        error = 0.0f;
    } else {
        error -= copysignf(_deadband, error);
    }

    float pTerm = axis.kp * error;

    // مرشح تمرير منخفض ناعم على سرعة الجيروسكوب بدلاً من القطع الحاد (1.5 deg/s)
    axis.dFilt = D_FILTER_ALPHA * gyroRate + (1.0f - D_FILTER_ALPHA) * axis.dFilt;
    float dTerm = -axis.kd * axis.dFilt;

    // منع تشبّع التكامل المشروط (Conditional Anti-Windup)
    float preOut = pTerm + axis.integral + dTerm;
    bool satHigh = (preOut >= maxOut) && (error > 0.0f);
    bool satLow  = (preOut <= minOut) && (error < 0.0f);
    if (!satHigh && !satLow) {
        axis.integral = constrain(axis.integral + axis.ki * error * dt, minOut, maxOut);
    }

    float output = pTerm + axis.integral + dTerm;
    return constrain(output, minOut, maxOut);
}

void Stabilizer::writeServoFloat(ESP32PWM &pwm, float angleDeg, float minDeg, float maxDeg, float &lastPulseUs) {
    float clamped = constrain(angleDeg, minDeg, maxDeg);
    clamped = constrain(clamped, 0.0f, 180.0f);

    float pulseUs = PULSE_MIN_US + (clamped / 180.0f) * (PULSE_MAX_US - PULSE_MIN_US);

    if (lastPulseUs >= 0.0f && fabsf(pulseUs - lastPulseUs) < PULSE_HYST_US) {
        return;
    }
    lastPulseUs = pulseUs;

    constexpr float    periodUs = 1000000.0f / static_cast<float>(SERVO_PWM_FREQ_HZ);
    constexpr uint32_t maxDuty  = (1UL << SERVO_PWM_RES_BITS) - 1UL;
    uint32_t duty = static_cast<uint32_t>(lroundf((pulseUs / periodUs) * static_cast<float>(maxDuty)));
    pwm.write(duty);
}

bool Stabilizer::pingMPU() {
    Wire.beginTransmission(MPU_ADDR);
    return (Wire.endTransmission(true) == 0);
}

bool Stabilizer::checkMPUHealth() {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x6B);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(MPU_ADDR, static_cast<uint8_t>(1)) != 1) {
        return false;
    }
    uint8_t pwrReg = Wire.read();
    return (pwrReg & 0x40) == 0;
}

void Stabilizer::recoverI2C() {
    Wire.end();
    pinMode(_mpuSda, INPUT_PULLUP);
    pinMode(_mpuScl, OUTPUT);

    for (int i = 0; i < 9; i++) {
        digitalWrite(_mpuScl, LOW);
        delayMicroseconds(5);
        digitalWrite(_mpuScl, HIGH);
        delayMicroseconds(5);
    }

    Wire.begin(_mpuSda, _mpuScl);
    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);
}

bool Stabilizer::attemptRecovery() {
    recoverI2C();

    if (!pingMPU()) {
        return false;
    }

    if (_mpu.begin(1, 2) != 0) {
        return false;
    }

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1A);
    Wire.write(MPU_DLPF_CFG);
    if (Wire.endTransmission(true) != 0) {
        return false;
    }

    _mpu.setGyroOffsets(_gyroOffsetX, _gyroOffsetY, _gyroOffsetZ);
    return true;
}

void Stabilizer::handleSensorFailure(uint32_t nowMs) {
    _mpuHealthy = false;
    _mpuData.isValid = false;

    if (_calibrating) {
        _calibrating = false;
        _lastCalibrationOk = false;
    }

    if (attemptRecovery()) {
        _mpuHealthy = true;
        _recoveryBackoffIdx = 0;
        _recoveryCount++;
        _lastHealthMs = nowMs;
        seedAnglesFromAccel();
        _lastUpdateUs = micros();
        return;
    }

    _recoveryBackoffIdx = 0;
    _lastRecoveryAttemptMs = millis();
    _lastUpdateUs = micros();
}

// ============================================================
//  دوال التشخيص والمعايرة وإيقاف المحركين
// ============================================================
bool Stabilizer::isHealthy() const {
    return _initialized && _mpuHealthy && _mpuData.isValid;
}

uint32_t Stabilizer::getRecoveryCount() const {
    return _recoveryCount;
}

bool Stabilizer::calibrateGyro() {
    if (!_initialized || !_mpuHealthy || _calibrating) {
        return false;
    }
    if (_state != State::PARKED && _state != State::RELEASED) {
        return false;
    }

    _calibCount = 0;
    for (int i = 0; i < 3; ++i) {
        _calibMean[i] = 0.0f;
        _calibM2[i] = 0.0f;
    }
    _calibrating = true;
    return true;
}

bool Stabilizer::isCalibrating() const {
    return _calibrating;
}

bool Stabilizer::lastCalibrationOk() const {
    return _lastCalibrationOk;
}

void Stabilizer::park() {
    if (!_initialized || _state != State::ACTIVE) {
        return;
    }
    _enabled = false;
    resetIntegrals();
    _state = State::PARKING;
}

bool Stabilizer::isParked() const {
    return _initialized && (_state == State::PARKED || _state == State::RELEASED);
}

bool Stabilizer::release() {
    if (!_initialized || _state != State::PARKED) {
        return false;
    }
    _pitchPwm.detachPin(_pitchPin);
    _rollPwm.detachPin(_rollPin);
    _state = State::RELEASED;
    return true;
}

bool Stabilizer::resume() {
    if (!_initialized) {
        return false;
    }

    _calibrating = false;

    if (_state == State::ACTIVE) {
        return true;
    }

    if (_state == State::RELEASED) {
        _lastPitchPulseUs = -1.0f;
        _lastRollPulseUs  = -1.0f;

        _pitchPwm.attachPin(_pitchPin, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
        _pitchServoAngle = constrain(_pitchCenter, _pitchMin, _pitchMax);
        writeServoFloat(_pitchPwm, _pitchServoAngle, _pitchMin, _pitchMax, _lastPitchPulseUs);

        _rollPwm.attachPin(_rollPin, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
        _rollServoAngle = constrain(_rollCenter, _rollMin, _rollMax);
        writeServoFloat(_rollPwm, _rollServoAngle, _rollMin, _rollMax, _lastRollPulseUs);

        resetIntegrals();
        _enabled = true;
        _state = State::ACTIVE;
        return true;
    }

    _pitchPID.integral = (_pitchServoAngle - _pitchCenter) * _pitchDir;
    _rollPID.integral  = (_rollServoAngle  - _rollCenter)  * _rollDir;
    _pitchPID.dFilt = 0.0f;
    _rollPID.dFilt  = 0.0f;
    _enabled = true;
    _state = State::ACTIVE;
    return true;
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
    if (_state != State::ACTIVE) {
        return;
    }
    if (enable && !_enabled && _initialized) {
        _pitchPID.integral = (_pitchServoAngle - _pitchCenter) * _pitchDir;
        _rollPID.integral  = (_rollServoAngle  - _rollCenter)  * _rollDir;
        _pitchPID.dFilt = 0.0f;
        _rollPID.dFilt  = 0.0f;
    } else if (!enable) {
        resetIntegrals();
    }
    _enabled = enable;
}

void Stabilizer::resetIntegrals() {
    _pitchPID.integral = 0.0f;
    _rollPID.integral  = 0.0f;
    _pitchPID.dFilt    = 0.0f;
    _rollPID.dFilt     = 0.0f;
}

void Stabilizer::printConfig(Print &out) {
    uint8_t dlpf = 0xFF;
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1A);
    if (Wire.endTransmission(false) == 0 &&
        Wire.requestFrom(MPU_ADDR, static_cast<uint8_t>(1)) == 1) {
        dlpf = Wire.read() & 0x07;
    }

    out.println("===== Stabilizer config =====");
    out.printf("loop rate   : %.1f Hz\n", 1000000.0f / _updateIntervalUs);
    out.printf("PWM         : %lu Hz @ %u-bit\n", SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
    out.printf("DLPF_CFG    : 0x%02X\n", dlpf);
    out.printf("centers     : pitch=%.1f deg, roll=%.1f deg\n", _pitchCenter, _rollCenter);
    out.printf("pitch PID   : Kp=%.3f Ki=%.2f Kd=%.4f\n", _pitchPID.kp, _pitchPID.ki, _pitchPID.kd);
    out.printf("roll  PID   : Kp=%.3f Ki=%.2f Kd=%.4f\n", _rollPID.kp, _rollPID.ki, _rollPID.kd);
    out.printf("deadband    : %.2f deg\n", _deadband);
    out.printf("max slew    : %.0f deg/s\n", MAX_STAB_SLEW_DPS);
    out.printf("alpha       : %.3f\n", _alpha);
    out.println("=============================");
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