#include "Tracking.h"
#include <math.h>

Tracking::Tracking()
  : _stepper(AccelStepper::HALF4WIRE,
             TrackCfg::PAN_IN1,
             TrackCfg::PAN_IN3,
             TrackCfg::PAN_IN2,
             TrackCfg::PAN_IN4) {}

void Tracking::begin() {
  _maxPanSteps = lroundf(TrackCfg::PAN_LIMIT_DEG * TrackCfg::STEPS_PER_DEG);

  _stepper.setMaxSpeed(TrackCfg::PAN_MAX_SPEED_DEG_S * TrackCfg::STEPS_PER_DEG);
  _stepper.setCurrentPosition(0);
  _stepper.setSpeed(0.0f);
  _coilsEnabled = true;
  disableCoils(); // Start cool until first motion command

  attachTilt();
  setTiltAngle(0.0f);

  _lastRampUs   = micros();
  _lastVelCmdMs = millis();
  _idleStartMs  = 0;
  _mode         = TrackMode::VELOCITY;
  _sleepPhase   = SleepPhase::NONE;
}

void Tracking::attachTilt() {
  if (_tiltAttached) return;
  _tiltServo.setPeriodHertz(50);
  _tiltServo.attach(TrackCfg::TILT_PIN, TrackCfg::SERVO_MIN_US, TrackCfg::SERVO_MAX_US);
  _tiltAttached = true;
}

void Tracking::detachTilt() {
  if (!_tiltAttached) return;
  _tiltServo.detach();
  _tiltAttached = false;
}

void Tracking::setTiltAngle(float angleDeg) {
  attachTilt();
  angleDeg = constrain(angleDeg, TrackCfg::TILT_MIN_DEG, TrackCfg::TILT_MAX_DEG);
  _currentTiltDeg = angleDeg;

  int targetUs = static_cast<int>(lroundf(TrackCfg::SERVO_CENTER_US + angleDeg * TrackCfg::US_PER_DEG));
  int minSafeUs = TrackCfg::SERVO_CENTER_US + static_cast<int>(TrackCfg::TILT_MIN_DEG * TrackCfg::US_PER_DEG);
  int maxSafeUs = TrackCfg::SERVO_CENTER_US + static_cast<int>(TrackCfg::TILT_MAX_DEG * TrackCfg::US_PER_DEG);
  targetUs = constrain(targetUs, minSafeUs, maxSafeUs);

  _tiltServo.writeMicroseconds(targetUs);
}

void Tracking::enableCoils() {
  if (_coilsEnabled) return;
  _stepper.enableOutputs();
  _coilsEnabled = true;
}

void Tracking::disableCoils() {
  if (!_coilsEnabled) return;
  _stepper.disableOutputs();
  _coilsEnabled = false;
}

void Tracking::wakeUp() {
  if (_sleepPhase != SleepPhase::NONE) {
    _sleepPhase = SleepPhase::NONE;
  }
  attachTilt();
}

void Tracking::setVelocity(float panDegS, float tiltDeg) {
  wakeUp();
  _mode = TrackMode::VELOCITY;
  _targetPanSpeedDeg = constrain(panDegS, -TrackCfg::PAN_MAX_SPEED_DEG_S, TrackCfg::PAN_MAX_SPEED_DEG_S);
  _lastVelCmdMs = millis();
  _panArrived = false;
  setTiltAngle(tiltDeg);
}

void Tracking::setPosition(float panDeg, float tiltDeg, float maxSpeedDegS) {
  wakeUp();
  _mode = TrackMode::POSITION;
  _targetPanDeg = constrain(panDeg, -TrackCfg::PAN_LIMIT_DEG, TrackCfg::PAN_LIMIT_DEG);
  _targetPanSteps = constrain(lroundf(_targetPanDeg * TrackCfg::STEPS_PER_DEG), -_maxPanSteps, _maxPanSteps);
  _posSpeedDegS = constrain(maxSpeedDegS, 5.0f, TrackCfg::PAN_MAX_SPEED_DEG_S);
  _panArrived = (_stepper.currentPosition() == _targetPanSteps);
  setTiltAngle(tiltDeg);
}

void Tracking::goHome() {
  wakeUp();
  _mode = TrackMode::HOMING;
  _targetPanDeg = 0.0f;
  _targetPanSteps = 0;
  _posSpeedDegS = TrackCfg::PAN_DEFAULT_POS_SPD;
  _panArrived = (_stepper.currentPosition() == 0);
  setTiltAngle(0.0f);
}

void Tracking::zeroHere() {
  // Re-define current physical angle as 0 deg (12 o'clock) without moving
  _currentPanSpeedDeg = 0.0f;
  _targetPanSpeedDeg = 0.0f;
  _targetPanDeg = 0.0f;
  _targetPanSteps = 0;
  _limitFlag = 0;
  _panArrived = true;

  _stepper.setSpeed(0.0f);
  _stepper.setCurrentPosition(0);
}

void Tracking::stop() {
  wakeUp();
  _mode = TrackMode::VELOCITY;
  _targetPanSpeedDeg = 0.0f;
  _lastVelCmdMs = millis();
}

void Tracking::sleep() {
  if (_mode == TrackMode::SLEEPING && _sleepPhase == SleepPhase::ASLEEP) {
    return;
  }
  attachTilt();
  setTiltAngle(0.0f);

  _mode = TrackMode::SLEEPING;
  _sleepPhase = SleepPhase::RETURNING;
  _sleepStartMs = millis();

  _targetPanDeg = 0.0f;
  _targetPanSteps = 0;
  _posSpeedDegS = TrackCfg::PAN_DEFAULT_POS_SPD;
  _panArrived = (_stepper.currentPosition() == 0);
}

void Tracking::updatePanRamp() {
  unsigned long nowUs = micros();
  if (nowUs - _lastRampUs < TrackCfg::RAMP_INTERVAL_US) return;

  float dt = (nowUs - _lastRampUs) * 1e-6f;
  if (dt > 0.1f) dt = 0.01f;
  _lastRampUs = nowUs;

  // If fully asleep, keep everything off
  if (_mode == TrackMode::SLEEPING && _sleepPhase == SleepPhase::ASLEEP) {
    _currentPanSpeedDeg = 0.0f;
    _stepper.setSpeed(0.0f);
    return;
  }

  long curSteps = _stepper.currentPosition();
  float curDeg = static_cast<float>(curSteps) / TrackCfg::STEPS_PER_DEG;

  // Update wire limit flag
  if (curSteps >= _maxPanSteps) {
    _limitFlag = 1;
  } else if (curSteps <= -_maxPanSteps) {
    _limitFlag = -1;
  } else {
    _limitFlag = 0;
  }

  // 1) Compute desired speed based on active mode
  float desired = 0.0f;
  constexpr float BRAKE_ACCEL = TrackCfg::PAN_MAX_ACCEL_DEG_S2 * 0.85f; // Conservative for zero overshoot

  if (_mode == TrackMode::VELOCITY) {
    bool cmdAlive = (millis() - _lastVelCmdMs) <= TrackCfg::VEL_TIMEOUT_MS;
    desired = cmdAlive ? _targetPanSpeedDeg : 0.0f;
  } else {
    // POSITION, HOMING, or SLEEPING(RETURNING)
    long errSteps = _targetPanSteps - curSteps;
    if (errSteps == 0) {
      desired = 0.0f;
      _currentPanSpeedDeg = 0.0f;
      _panArrived = true;
    } else {
      float errDeg = static_cast<float>(errSteps) / TrackCfg::STEPS_PER_DEG;
      float absErr = fabsf(errDeg);
      float sign = (errDeg > 0.0f) ? 1.0f : -1.0f;

      // Smooth braking curve v = sqrt(2 * a * |e|)
      float vBrk = sqrtf(2.0f * BRAKE_ACCEL * absErr);
      float vMag = fminf(_posSpeedDegS, vBrk);
      if (vMag < 4.0f) vMag = 4.0f; // Minimum creep speed to hit exact target step
      desired = sign * vMag;
      _panArrived = false;
    }
  }

  // 2) Soft braking before hitting +/-170 deg wire limits
  float distPos = TrackCfg::PAN_LIMIT_DEG - curDeg;
  float distNeg = TrackCfg::PAN_LIMIT_DEG + curDeg;
  float vMaxPos = (distPos <= 0.0f) ? 0.0f : sqrtf(2.0f * BRAKE_ACCEL * distPos);
  float vMaxNeg = (distNeg <= 0.0f) ? 0.0f : sqrtf(2.0f * BRAKE_ACCEL * distNeg);

  if (desired >  vMaxPos) desired =  vMaxPos;
  if (desired < -vMaxNeg) desired = -vMaxNeg;

  // 3) Smooth acceleration ramp
  float maxDelta = TrackCfg::PAN_MAX_ACCEL_DEG_S2 * dt;
  float diff = desired - _currentPanSpeedDeg;
  if (diff >  maxDelta) diff =  maxDelta;
  if (diff < -maxDelta) diff = -maxDelta;
  _currentPanSpeedDeg += diff;

  if (fabsf(_currentPanSpeedDeg) < 0.1f && fabsf(desired) < 0.05f) {
    _currentPanSpeedDeg = 0.0f;
  }

  // 4) Hard boundary clamp (never step past +/-170 deg)
  if ((curSteps >= _maxPanSteps && _currentPanSpeedDeg > 0.0f) ||
      (curSteps <= -_maxPanSteps && _currentPanSpeedDeg < 0.0f)) {
    _currentPanSpeedDeg = 0.0f;
  }

  // 5) Coil power management (cool motor when stationary)
  if (fabsf(_currentPanSpeedDeg) > 0.0f) {
    enableCoils();
    _idleStartMs = 0;
    _stepper.setSpeed(_currentPanSpeedDeg * TrackCfg::STEPS_PER_DEG);
  } else {
    _stepper.setSpeed(0.0f);
    if (_coilsEnabled) {
      if (_idleStartMs == 0) {
        _idleStartMs = millis();
      } else if (millis() - _idleStartMs >= TrackCfg::IDLE_COIL_OFF_MS) {
        disableCoils();
      }
    }
  }

  // 6) Finalize SLEEP once Pan reached 0 and Tilt settled at 0
  if (_mode == TrackMode::SLEEPING && _sleepPhase == SleepPhase::RETURNING) {
    bool tiltSettled = (millis() - _sleepStartMs) >= TrackCfg::SERVO_SLEEP_SETTLE_MS;
    if (_panArrived && tiltSettled) {
      disableCoils();
      detachTilt();
      _sleepPhase = SleepPhase::ASLEEP;
    }
  }
}

void Tracking::update() {
  updatePanRamp();

  if (_mode == TrackMode::SLEEPING && _sleepPhase == SleepPhase::ASLEEP) {
    return;
  }

  // Exact-step stop guard between 10ms ramp ticks
  long curSteps = _stepper.currentPosition();
  if (_mode != TrackMode::VELOCITY && curSteps == _targetPanSteps) {
    _currentPanSpeedDeg = 0.0f;
    _stepper.setSpeed(0.0f);
    _panArrived = true;
    return;
  }

  // Hard wire-limit guard on every single step
  if ((curSteps >= _maxPanSteps && _currentPanSpeedDeg > 0.0f) ||
      (curSteps <= -_maxPanSteps && _currentPanSpeedDeg < 0.0f)) {
    _currentPanSpeedDeg = 0.0f;
    _stepper.setSpeed(0.0f);
    return;
  }

  _stepper.runSpeed();
}

TrackingTelemetry Tracking::getTelemetry() {
  TrackingTelemetry tel;
  tel.panDeg    = static_cast<float>(_stepper.currentPosition()) / TrackCfg::STEPS_PER_DEG;
  tel.tiltDeg   = _currentTiltDeg;
  tel.limitFlag = _limitFlag;
  tel.sleeping  = (_mode == TrackMode::SLEEPING && _sleepPhase == SleepPhase::ASLEEP);
  tel.coilsOn   = _coilsEnabled;
  tel.busy      = (fabsf(_currentPanSpeedDeg) > 0.05f) ||
                  (_mode != TrackMode::VELOCITY && !_panArrived) ||
                  (_mode == TrackMode::SLEEPING && _sleepPhase == SleepPhase::RETURNING);
  return tel;
}