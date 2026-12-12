#include "Tracking.h"
#include <math.h>

Tracking::Tracking(uint8_t stepPin1,
                   uint8_t stepPin2,
                   uint8_t stepPin3,
                   uint8_t stepPin4,
                   uint8_t tiltServoPin)
    : _stepPin1(stepPin1),
      _stepPin2(stepPin2),
      _stepPin3(stepPin3),
      _stepPin4(stepPin4),
      _tiltServoPin(tiltServoPin),
      // ترتيب أرجل ULN2003 مع AccelStepper يجب أن يكون (IN1, IN3, IN2, IN4)
      // وتمرير false يمنع تفعيل الأرجل قبل استدعاء begin()
      _stepper(AccelStepper::HALF4WIRE, stepPin1, stepPin3, stepPin2, stepPin4, false) {}

void Tracking::begin() {
    // تهيئة أرجل المحرك الخطوي وإطفاء الملفات عند البداية
    _stepper.enableOutputs();
    _stepper.disableOutputs();
    _coilsEnergized = false;

    _stepsPerDeg = _stepsPerRev / 360.0f;
    setYawSpeed(_yawSpeed);
    setYawAcceleration(_yawAcceleration);

    _stepper.setCurrentPosition(0);
    _yawCenter      = 0.0f;
    _yawAngle       = 0.0f;
    _yawTargetAngle = 0.0f;
    _lastMoveMs     = millis();

    // حجز المؤقت 1 لـ MG90S لتجنب التعارض مع المؤقت 0 المستخدم في Stabilizer
    ESP32PWM::allocateTimer(1);
    _tiltServo.setPeriodHertz(50);
    _tiltServo.attach(_tiltServoPin, PULSE_MIN_US, PULSE_MAX_US);

    _initialized = true;
    setTiltAngle(_tiltCenter);
}

void Tracking::update() {
    if (!_initialized) return;

    _stepper.run();
    _yawAngle = stepsToDegrees(_stepper.currentPosition());

    if (_stepper.isRunning()) {
        _lastMoveMs = millis();
    } else if (_coilsEnergized && _autoRelease && (millis() - _lastMoveMs >= _releaseDelayMs)) {
        releaseStepper();
    }
}

void Tracking::setYawCenter() {
    _stepper.setCurrentPosition(0);
    _yawCenter      = 0.0f;
    _yawAngle       = 0.0f;
    _yawTargetAngle = 0.0f;
}

void Tracking::setYawLimits(float min, float max) {
    if (!isfinite(min) || !isfinite(max)) return;
    if (min > max) {
        float tmp = min;
        min = max;
        max = tmp;
    }
    _yawMin    = min;
    _yawMax    = max;
    _yawCenter = clampFloat(_yawCenter, _yawMin, _yawMax);
}

void Tracking::setYawDirection(int8_t dir) {
    _yawDir = (dir >= 0) ? 1 : -1;
}

void Tracking::setStepsPerRevolution(float stepsPerRev) {
    if (!isfinite(stepsPerRev) || stepsPerRev < 100.0f) return;
    _stepsPerRev = stepsPerRev;
    _stepsPerDeg = _stepsPerRev / 360.0f;
    setYawSpeed(_yawSpeed);
    setYawAcceleration(_yawAcceleration);
}

void Tracking::setTiltCenter(float center) {
    if (!isfinite(center)) return;
    _tiltCenter = clampFloat(center, _tiltMin, _tiltMax);
}

void Tracking::setTiltLimits(float min, float max) {
    if (!isfinite(min) || !isfinite(max)) return;
    min = clampFloat(min, 0.0f, 180.0f);
    max = clampFloat(max, 0.0f, 180.0f);
    if (min > max) {
        float tmp = min;
        min = max;
        max = tmp;
    }
    _tiltMin    = min;
    _tiltMax    = max;
    _tiltCenter = clampFloat(_tiltCenter, _tiltMin, _tiltMax);

    if (_initialized) {
        setTiltAngle(_tiltAngle);
    }
}

void Tracking::setYawAngle(float angle) {
    if (!_initialized || !isfinite(angle)) return;

    float clamped    = clampFloat(angle, _yawMin, _yawMax);
    long targetSteps = degreesToSteps(clamped);
    _yawTargetAngle  = clamped;

    if (targetSteps != _stepper.currentPosition()) {
        if (!_coilsEnergized) {
            _stepper.enableOutputs();
            _coilsEnergized = true;
        }
        _lastMoveMs = millis();
    }
    _stepper.moveTo(targetSteps);
}

void Tracking::setTiltAngle(float angle) {
    if (!_initialized || !isfinite(angle)) return;

    _tiltAngle = clampFloat(angle, _tiltMin, _tiltMax);
    writeTiltServo(_tiltAngle);
}

void Tracking::rotateYaw(float degrees) {
    if (!isfinite(degrees)) return;
    setYawAngle(_yawTargetAngle + degrees);
}

void Tracking::rotateTilt(float degrees) {
    if (!isfinite(degrees)) return;
    setTiltAngle(_tiltAngle + degrees);
}

void Tracking::centerYaw() {
    setYawAngle(_yawCenter);
}

void Tracking::centerTilt() {
    setTiltAngle(_tiltCenter);
}

void Tracking::goHome() {
    centerYaw();
    centerTilt();
}

void Tracking::stopYaw() {
    if (!_initialized) return;
    _stepper.stop();
    _yawTargetAngle = stepsToDegrees(_stepper.targetPosition());
}

void Tracking::emergencyStop() {
    if (!_initialized) return;
    _stepper.setCurrentPosition(_stepper.currentPosition());
    _yawAngle       = stepsToDegrees(_stepper.currentPosition());
    _yawTargetAngle = _yawAngle;
}

void Tracking::releaseStepper() {
    _stepper.disableOutputs();
    _coilsEnergized = false;
}

void Tracking::setAutoRelease(bool enable, uint32_t delayMs) {
    _autoRelease    = enable;
    _releaseDelayMs = delayMs;
}

void Tracking::setYawSpeed(float speed) {
    if (!isfinite(speed)) return;
    _yawSpeed = clampFloat(speed, MIN_YAW_SPEED_DPS, MAX_YAW_SPEED_DPS);
    _stepper.setMaxSpeed(_yawSpeed * _stepsPerDeg);
}

void Tracking::setYawAcceleration(float acceleration) {
    if (!isfinite(acceleration)) return;
    _yawAcceleration = clampFloat(acceleration, MIN_YAW_ACCEL_DPS2, MAX_YAW_ACCEL_DPS2);
    _stepper.setAcceleration(_yawAcceleration * _stepsPerDeg);
}

float Tracking::getYawAngle() const {
    return _yawAngle;
}

float Tracking::getYawTarget() const {
    return _yawTargetAngle;
}

long Tracking::getYawSteps() const {
    return _stepper.currentPosition();
}

bool Tracking::isYawMoving() const {
    return _stepper.isRunning();
}

float Tracking::getTiltAngle() const {
    return _tiltAngle;
}

long Tracking::degreesToSteps(float degrees) const {
    return lroundf(degrees * _stepsPerDeg) * _yawDir;
}

float Tracking::stepsToDegrees(long steps) const {
    return static_cast<float>(steps * _yawDir) / _stepsPerDeg;
}

void Tracking::writeTiltServo(float angleDeg) {
    float clamped = clampFloat(angleDeg, _tiltMin, _tiltMax);
    int pulseUs   = static_cast<int>(lroundf(
        PULSE_MIN_US + (clamped / 180.0f) * (PULSE_MAX_US - PULSE_MIN_US)
    ));
    _tiltServo.writeMicroseconds(pulseUs);
}

float Tracking::clampFloat(float val, float minVal, float maxVal) {
    if (val < minVal) return minVal;
    if (val > maxVal) return maxVal;
    return val;
}