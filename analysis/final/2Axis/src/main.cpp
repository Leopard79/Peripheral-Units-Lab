#include <Arduino.h>
#include <AccelStepper.h>
#include <ESP32Servo.h>

// ==============================================================================
// 1. Hardware Pins & Limits (Falcon Eye: Pan 28BYJ-48 + Tilt MG90S)
// ==============================================================================
// Pan Stepper (28BYJ-48 + ULN2003) — AccelStepper pin order: IN1, IN3, IN2, IN4
constexpr uint8_t PAN_IN1 = 16;
constexpr uint8_t PAN_IN2 = 17;
constexpr uint8_t PAN_IN3 = 18;
constexpr uint8_t PAN_IN4 = 19;

constexpr float STEPS_PER_REV      = 4096.0f;
constexpr float STEPS_PER_DEG      = STEPS_PER_REV / 360.0f;
constexpr float PAN_MAX_SPEED_DEG  = 80.0f;
constexpr float PAN_MAX_ACCEL_DEG  = 120.0f;

// Tilt Servo (MG90S)
constexpr uint8_t TILT_PIN         = 27;
constexpr int     SERVO_MIN_US     = 600;
constexpr int     SERVO_MAX_US     = 2400;
constexpr int     SERVO_CENTER_US  = 1500;
constexpr float   US_PER_DEG       = 10.0f;   // 1800 us / 180 deg
constexpr float   TILT_MIN_DEG     = -80.0f;  // Adjust to e.g. -45..+45 if mechanically constrained
constexpr float   TILT_MAX_DEG     =  80.0f;

// Timing & Safety
constexpr unsigned long CMD_TIMEOUT_MS   = 500;
constexpr unsigned long RAMP_INTERVAL_US = 10000; // 100 Hz ramp update

// ==============================================================================
// 2. Objects & State
// ==============================================================================
AccelStepper stepperPan(AccelStepper::HALF4WIRE, PAN_IN1, PAN_IN3, PAN_IN2, PAN_IN4);
Servo tiltServo;

float targetPanSpeedDeg  = 0.0f;
float currentPanSpeedDeg = 0.0f;
float currentTiltDeg     = 0.0f;

unsigned long lastCmdMillis  = 0;
unsigned long lastRampMicros = 0;

char rxBuf[48];
uint8_t rxIdx = 0;

// ==============================================================================
// 3. Actuators & Non-Blocking Serial Parser
// ==============================================================================
void setTiltAngle(float angleDeg) {
  angleDeg = constrain(angleDeg, TILT_MIN_DEG, TILT_MAX_DEG);
  currentTiltDeg = angleDeg;
  int targetUs = static_cast<int>(lroundf(SERVO_CENTER_US + angleDeg * US_PER_DEG));
  int minSafeUs = SERVO_CENTER_US + static_cast<int>(TILT_MIN_DEG * US_PER_DEG);
  int maxSafeUs = SERVO_CENTER_US + static_cast<int>(TILT_MAX_DEG * US_PER_DEG);
  targetUs = constrain(targetUs, minSafeUs, maxSafeUs);
  tiltServo.writeMicroseconds(targetUs);
}

void processSerialLine(char* line) {
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  // 'C' command: stop Pan smoothly and center Tilt
  if (*line == 'C' || *line == 'c') {
    targetPanSpeedDeg = 0.0f;
    setTiltAngle(0.0f);
    lastCmdMillis = millis();
    return;
  }

  // Expected format: "<pan_speed_deg_s>,<tilt_offset_deg>"
  char* endPtr1 = nullptr;
  float panVal = strtof(line, &endPtr1);
  if (endPtr1 == line) return;

  while (*endPtr1 == ' ' || *endPtr1 == '\t') endPtr1++;
  if (*endPtr1 != ',') return;
  endPtr1++;

  char* endPtr2 = nullptr;
  float tiltVal = strtof(endPtr1, &endPtr2);
  if (endPtr2 == endPtr1) return;

  targetPanSpeedDeg = constrain(panVal, -PAN_MAX_SPEED_DEG, PAN_MAX_SPEED_DEG);
  setTiltAngle(tiltVal);
  lastCmdMillis = millis();
}

void readSerialNonBlocking() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (rxIdx > 0) {
        rxBuf[rxIdx] = '\0';
        processSerialLine(rxBuf);
        rxIdx = 0;
      }
    } else if (rxIdx < sizeof(rxBuf) - 1) {
      rxBuf[rxIdx++] = c;
    } else {
      rxIdx = 0; // Overflow guard
    }
  }
}

void updatePanRamp() {
  unsigned long nowUs = micros();
  if (nowUs - lastRampMicros < RAMP_INTERVAL_US) return;

  float dt = (nowUs - lastRampMicros) * 1e-6f;
  lastRampMicros = nowUs;

  float desired = (millis() - lastCmdMillis <= CMD_TIMEOUT_MS) ? targetPanSpeedDeg : 0.0f;
  float maxDelta = PAN_MAX_ACCEL_DEG * dt;
  float diff = desired - currentPanSpeedDeg;
  if (diff > maxDelta)  diff = maxDelta;
  if (diff < -maxDelta) diff = -maxDelta;
  currentPanSpeedDeg += diff;

  if (fabsf(currentPanSpeedDeg) < 0.05f && desired == 0.0f) {
    currentPanSpeedDeg = 0.0f;
  }

  stepperPan.setSpeed(currentPanSpeedDeg * STEPS_PER_DEG);
}

// ==============================================================================
// 4. Setup & Loop
// ==============================================================================
void setup() {
  Serial.begin(115200);

  stepperPan.setMaxSpeed(PAN_MAX_SPEED_DEG * STEPS_PER_DEG);
  stepperPan.setSpeed(0.0f);

  ESP32PWM::allocateTimer(0);
  tiltServo.setPeriodHertz(50);
  tiltServo.attach(TILT_PIN, SERVO_MIN_US, SERVO_MAX_US);
  setTiltAngle(0.0f);

  lastRampMicros = micros();
  lastCmdMillis  = millis();
  Serial.println("FALCON_EYE_DUAL_AXIS_READY");
}

void loop() {
  readSerialNonBlocking();
  updatePanRamp();
  stepperPan.runSpeed();
}