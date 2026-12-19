#include "Stabilizer.h"
#include <math.h>

namespace {
    // ثوابت الركن والمعايرة والاسترجاع (داخلياً فقط)
    constexpr float    PARK_RATE_DPS          = 40.0f;   // أقصى سرعة رجوع للمنتصف (درجة/ث)
    constexpr float    MAX_STAB_SLEW_DPS      = 180.0f;
    constexpr float    PARK_TOLERANCE_DEG     = 1.0f;    // مسافة الوصول المعتمدة لـ PARKED
    constexpr uint16_t CALIB_SAMPLES          = 400;     // ~2 ثانية عند 200Hz
    constexpr float    CALIB_MAX_STDDEV_DPS   = 1.0f;    // أقصى انحراف معياري مقبول
    constexpr float    CALIB_MAX_MEAN_DPS     = 20.0f;   // أقصى متوسط مقبول أثناء السكون
    constexpr uint32_t I2C_CLOCK_HZ           = 100000;
    constexpr uint16_t I2C_TIMEOUT_MS         = 15;      // يمنع تجاوز محاولة الاسترجاع ~60ms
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

    // 2. الاتصال بحساس MPU-6050 وضبط المدى (±500 deg/s للجايرو، ±8g للتسارع لكشف السقوط)
    byte status = _mpu.begin(1, 2);
    if (status != 0) {
        recoverI2C();
        status = _mpu.begin(1, 2);
        if (status != 0) {
            return false;
        }
    }

    // تفعيل مرشح الترددات المنخفضة الداخلي DLPF (~44Hz) لامتصاص اهتزاز محركات MG996R
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1A);
    Wire.write(0x05); // DLPF ~10Hz (جرّب 0x04 ~21Hz إذا أردت استجابة أسرع قليلاً)
    Wire.endTransmission(true);

    // 3. حجز مؤقت PWM واحد فقط (Timer 0 يكفي لمحركي 50Hz ويترك 1..3 لقسم التتبع)
    ESP32PWM::allocateTimer(0);

    if (_pitchServo.attached()) _pitchServo.detach();
    if (_rollServo.attached())  _rollServo.detach();

    // تشغيل المحركين بالتسلسل لتقليل تيار البدء اللحظي
    _lastPitchPulseUs = -1;
    _lastRollPulseUs  = -1;

    _pitchServo.setPeriodHertz(50);
    _pitchServo.attach(_pitchPin, PULSE_MIN_US, PULSE_MAX_US);
    _pitchServoAngle = constrain(_pitchCenter, _pitchMin, _pitchMax);
    writeServoFloat(_pitchServo, _pitchServoAngle, _pitchMin, _pitchMax, _lastPitchPulseUs);
    delay(200);

    _rollServo.setPeriodHertz(50);
    _rollServo.attach(_rollPin, PULSE_MIN_US, PULSE_MAX_US);
    _rollServoAngle = constrain(_rollCenter, _rollMin, _rollMax);
    writeServoFloat(_rollServo, _rollServoAngle, _rollMin, _rollMax, _lastRollPulseUs);
    delay(400); // انتظار استقرار القاعدة قبل معايرة الجايروسكوب

    // 4. معايرة الجايروسكوب فقط وحفظ الإزاحات لإعادة تطبيقها بعد أي استرجاع لـ I2C
    _mpu.calcOffsets(true, false);
    _gyroOffsetX = _mpu.getGyroXoffset();
    _gyroOffsetY = _mpu.getGyroYoffset();
    _gyroOffsetZ = _mpu.getGyroZoffset();

    // 5. تهيئة الزوايا الابتدائية من التسارع مباشرة منعاً لأي قفزة عند بدء التشغيل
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

    // 1. جدولة غير معطّلة (Non-Blocking) وفق التردد المحدد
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

    // 2. تنفيذ حركة الركن التدريجي (تعمل حتى لو كان الحساس مفصولاً)
    if (_state == State::PARKING) {
        stepParking(dt);
    }

    uint32_t nowMs = millis();

    // 3. في حال فشل الحساس: محاولة الاسترجاع بالتأخير التصاعدي وتثبيت المحركين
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

    // 4. فحص الاستجابة السريع في كل دورة، وفحص سجل السكون كل 250ms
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

    // 5. قراءة الحساس وتحديث المرشح وهيكل MPUData (مستمرة في جميع الحالات حتى RELEASED)
    readAndFilterIMU(dt);

    // 6. خطوة المعايرة غير الحاجبة إن كانت قيد التنفيذ
    if (_calibrating) {
        stepCalibration();
    }

    // 7. حلقة التثبيت تعمل فقط في ACTIVE عندما يكون التفعيل مفعّلاً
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

    // دمج مقياس التسارع فقط عند غياب الصدمات والتسارع الخطي العنيف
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
    // حساب حدود خرج PID الدقيقة لكل محور وفق الاتجاه الميكانيكي (Anti-Windup دقيق)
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

    writeServoFloat(_pitchServo, _pitchServoAngle, _pitchMin, _pitchMax, _lastPitchPulseUs);
    writeServoFloat(_rollServo,  _rollServoAngle,  _rollMin,  _rollMax,  _lastRollPulseUs);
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

    writeServoFloat(_pitchServo, _pitchServoAngle, _pitchMin, _pitchMax, _lastPitchPulseUs);
    writeServoFloat(_rollServo,  _rollServoAngle,  _rollMin,  _rollMax,  _lastRollPulseUs);
}

void Stabilizer::stepCalibration() {
    // استرجاع قراءة الجيروسكوب الخام قبل طرح الإزاحة السابقة (خوارزمية Welford)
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
        // الإزاحات القديمة تبقى كما هي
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

    axis.integral += axis.ki * error * dt;
    axis.integral = constrain(axis.integral, minOut, maxOut);

    if (fabsf(gyroRate) < 1.5f) {
        gyroRate = 0.0f;
    }
    float dTerm = -axis.kd * gyroRate;

    float output = pTerm + axis.integral + dTerm;
    return constrain(output, minOut, maxOut);
}

void Stabilizer::writeServoFloat(Servo &servo, float angleDeg, float minDeg, float maxDeg, int &lastPulseUs) {
    float clamped = constrain(angleDeg, minDeg, maxDeg);
    clamped = constrain(clamped, 0.0f, 180.0f);
    int pulseUs = static_cast<int>(
        lroundf(PULSE_MIN_US + (clamped / 180.0f) * (PULSE_MAX_US - PULSE_MIN_US))
    );

    if (lastPulseUs >= 0 && abs(pulseUs - lastPulseUs) < 4) {
        return;
    }
    lastPulseUs = pulseUs;
    servo.writeMicroseconds(pulseUs);
}

bool Stabilizer::pingMPU() {
    Wire.beginTransmission(MPU_ADDR);
    return (Wire.endTransmission(true) == 0);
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
    Wire.setClock(I2C_CLOCK_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);
}

bool Stabilizer::attemptRecovery() {
    recoverI2C();

    // فحص سريع قبل _mpu.begin لتفادي تراكم مهل الانتظار عند انقطاع السلك
    if (!pingMPU()) {
        return false;
    }

    if (_mpu.begin(1, 2) != 0) {
        return false;
    }

    // إعادة تفعيل مرشح DLPF (~44Hz)
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1A);
    Wire.write(0x05); // DLPF ~10Hz (جرّب 0x04 ~21Hz إذا أردت استجابة أسرع قليلاً)
    if (Wire.endTransmission(true) != 0) {
        return false;
    }

    // إعادة تطبيق إزاحات الجيروسكوب المحفوظة (آخر معايرة ناجحة أو معايرة begin)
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

    // محاولة استرجاع فورية لمرة واحدة للتعامل مع الضجيج اللحظي
    if (attemptRecovery()) {
        _mpuHealthy = true;
        _recoveryBackoffIdx = 0;
        _recoveryCount++;
        _lastHealthMs = nowMs;
        seedAnglesFromAccel();
        _lastUpdateUs = micros();
        return;
    }

    // فشل الاسترجاع: بدء التأخير التصاعدي من 250ms وتثبيت المحركين على آخر وضع
    _recoveryBackoffIdx = 0;
    _lastRecoveryAttemptMs = millis();
    _lastUpdateUs = micros();
}

// ============================================================
//  دوال التشخيص والمعايرة وإيقاف المحركين (الإضافات الجديدة)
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
    _pitchServo.detach();
    _rollServo.detach();
    _state = State::RELEASED;
    return true;
}

bool Stabilizer::resume() {
    if (!_initialized) {
        return false;
    }

    // إلغاء أي معايرة جارية دون تعديل الإزاحات المحفوظة
    _calibrating = false;

    if (_state == State::ACTIVE) {
        return true;
    }

    if (_state == State::RELEASED) {
        _lastPitchPulseUs = -1;
        _lastRollPulseUs  = -1;

        _pitchServo.setPeriodHertz(50);
        _pitchServo.attach(_pitchPin, PULSE_MIN_US, PULSE_MAX_US);
        _pitchServoAngle = constrain(_pitchCenter, _pitchMin, _pitchMax);
        writeServoFloat(_pitchServo, _pitchServoAngle, _pitchMin, _pitchMax, _lastPitchPulseUs);

        _rollServo.setPeriodHertz(50);
        _rollServo.attach(_rollPin, PULSE_MIN_US, PULSE_MAX_US);
        _rollServoAngle = constrain(_rollCenter, _rollMin, _rollMax);
        writeServoFloat(_rollServo, _rollServoAngle, _rollMin, _rollMax, _lastRollPulseUs);

        resetIntegrals();
        _enabled = true;
        _state = State::ACTIVE;
        return true;
    }

    // من PARKING أو PARKED: انتقال سلس من زاويتي المحركين الحاليتين بدون قفزة
    _pitchPID.integral = (_pitchServoAngle - _pitchCenter) * _pitchDir;
    _rollPID.integral  = (_rollServoAngle  - _rollCenter)  * _rollDir;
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


void Stabilizer::printConfig(Print &out) {
    // قراءة سجل DLPF من الحساس نفسه (0x1A)
    uint8_t dlpf = 0xFF;
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1A);
    if (Wire.endTransmission(false) == 0 &&
        Wire.requestFrom(MPU_ADDR, static_cast<uint8_t>(1)) == 1) {
        dlpf = Wire.read() & 0x07;
    }

    out.println("===== Stabilizer config =====");
    out.printf("loop rate   : %.1f Hz\n", 1000000.0f / _updateIntervalUs);
    out.printf("DLPF_CFG    : 0x%02X\n", dlpf);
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