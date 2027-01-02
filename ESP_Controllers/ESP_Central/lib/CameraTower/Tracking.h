#pragma once

#include <Arduino.h>
#include <AccelStepper.h>
#include <ESP32Servo.h>

// ==============================================================================
// Hardware Pins & Safe Limits (Falcon Eye — Mode A/B/C/D)
// ==============================================================================
namespace TrackCfg {
  // Pan Stepper: 28BYJ-48 + ULN2003 (AccelStepper order: IN1, IN3, IN2, IN4)
  constexpr uint8_t PAN_IN1 = 16;
  constexpr uint8_t PAN_IN2 = 17;
  constexpr uint8_t PAN_IN3 = 18;
  constexpr uint8_t PAN_IN4 = 19;

  constexpr float STEPS_PER_REV        = 4096.0f;
  constexpr float STEPS_PER_DEG        = STEPS_PER_REV / 360.0f;
  constexpr float PAN_MAX_SPEED_DEG_S  = 80.0f;   // Validated 80% safe limit
  constexpr float PAN_MAX_ACCEL_DEG_S2 = 120.0f;  // Validated 80% safe limit
  constexpr float PAN_DEFAULT_POS_SPD  = 60.0f;   // Default speed for POS/HOME
  constexpr float PAN_LIMIT_DEG        = 170.0f;  // Wire-protection limit (+/-170 deg)

  // Tilt Servo: MG90S
  constexpr uint8_t TILT_PIN           = 27;
  constexpr int     SERVO_MIN_US       = 600;
  constexpr int     SERVO_MAX_US       = 2400;
  constexpr int     SERVO_CENTER_US    = 1500;
  constexpr float   US_PER_DEG         = 10.0f;   // 1800 us / 180 deg
  constexpr float   TILT_MIN_DEG       = -80.0f;  // Adjust if mount restricts tilt
  constexpr float   TILT_MAX_DEG       =  80.0f;

  // Timing, Watchdog & Power Saving
  constexpr unsigned long VEL_TIMEOUT_MS        = 500;   // Auto-brake if Python stops
  constexpr unsigned long RAMP_INTERVAL_US      = 10000; // 100 Hz smooth ramp
  constexpr unsigned long IDLE_COIL_OFF_MS      = 1500;  // Power down coils when idle
  constexpr unsigned long SERVO_SLEEP_SETTLE_MS = 500;   // Wait for MG90S to reach 0 deg
}

enum class TrackMode : uint8_t {
  VELOCITY = 0,
  POSITION = 1,
  HOMING   = 2,
  SLEEPING = 3
};

struct TrackingTelemetry {
  float  panDeg;
  float  tiltDeg;
  int8_t limitFlag; // -1 = at -170 deg, 0 = normal, +1 = at +170 deg
  bool   busy;      // true while moving or returning to sleep
  bool   sleeping;  // true when asleep (coils off + servo detached)
  bool   coilsOn;   // true when stepper coils are energized
};

class Tracking {
public:
  Tracking();

  // Call once in setup()
  void begin();

  // Call as fast as possible in Core 1 loop() (non-blocking)
  void update();

  // General motion commands usable by all modes (A, B, C, D)
  void setVelocity(float panDegS, float tiltDeg);
  void setPosition(float panDeg, float tiltDeg, float maxSpeedDegS = TrackCfg::PAN_DEFAULT_POS_SPD);
  void goHome();
  void zeroHere();
  void stop();
  void sleep();

  TrackingTelemetry getTelemetry();

private:
  enum class SleepPhase : uint8_t {
    NONE = 0,
    RETURNING = 1,
    ASLEEP = 2
  };

  AccelStepper _stepper;
  Servo        _tiltServo;

  TrackMode  _mode       = TrackMode::VELOCITY;
  SleepPhase _sleepPhase = SleepPhase::NONE;

  // Pan state
  float _targetPanSpeedDeg  = 0.0f;
  float _currentPanSpeedDeg = 0.0f;
  float _targetPanDeg       = 0.0f;
  float _posSpeedDegS       = TrackCfg::PAN_DEFAULT_POS_SPD;
  long  _targetPanSteps     = 0;
  long  _maxPanSteps        = 0;
  bool  _panArrived         = true;
  int8_t _limitFlag         = 0;

  // Tilt state
  float _currentTiltDeg = 0.0f;
  bool  _tiltAttached   = false;
  bool  _coilsEnabled   = false;

  // Timers
  unsigned long _lastVelCmdMs     = 0;
  unsigned long _lastRampUs       = 0;
  unsigned long _idleStartMs      = 0;
  unsigned long _sleepStartMs     = 0;

  // Internal helpers
  void attachTilt();
  void detachTilt();
  void setTiltAngle(float angleDeg);
  void enableCoils();
  void disableCoils();
  void wakeUp();
  void updatePanRamp();
};