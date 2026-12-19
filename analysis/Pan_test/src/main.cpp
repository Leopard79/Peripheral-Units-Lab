#include <Arduino.h>
#include <AccelStepper.h>

// ==============================================================================
// 1. دبابيس ومعاملات محرك الستيبر 28BYJ-48 + ULN2003
// ==============================================================================
// ترتيب الدبابيس المطلوب داخل AccelStepper هو: IN1, IN3, IN2, IN4
constexpr uint8_t PAN_IN1 = 16;
constexpr uint8_t PAN_IN2 = 17;
constexpr uint8_t PAN_IN3 = 18;
constexpr uint8_t PAN_IN4 = 19;

// 4096 نصف خطوة للدورة الكاملة (عدّلها إلى ~4076 إن كان ترسك 63.7:1)
constexpr float STEPS_PER_REV = 4096.0f;
constexpr float STEPS_PER_DEG = STEPS_PER_REV / 360.0f;

// حدود السرعة والتسارع (مطابقة لمحاكاة Simulink)
constexpr float MAX_SPEED_DEG_S  = 80.0f;
constexpr float MAX_ACCEL_DEG_S2 = 120.0f;

// مهلة أمان للتوقف التدريجي إذا توقف بايثون عن الإرسال
constexpr unsigned long CMD_TIMEOUT_MS   = 500;
constexpr unsigned long RAMP_INTERVAL_US = 10000; // تحديث كل 10ms (100Hz)

// ==============================================================================
// 2. الكائنات والمتغيرات
// ==============================================================================
AccelStepper stepperPan(AccelStepper::HALF4WIRE, PAN_IN1, PAN_IN3, PAN_IN2, PAN_IN4);

float targetPanSpeedDeg  = 0.0f;
float currentPanSpeedDeg = 0.0f;

unsigned long lastCmdMillis  = 0;
unsigned long lastRampMicros = 0;

char rxBuf[32];
uint8_t rxIdx = 0;

// ==============================================================================
// 3. استقبال السرعة من بايثون بدون حظر
// ==============================================================================
void processSerialLine(const char* line) {
  char* endPtr = nullptr;
  float val = strtof(line, &endPtr);
  if (endPtr != line) {
    lastCmdMillis = millis();
    targetPanSpeedDeg = constrain(val, -MAX_SPEED_DEG_S, MAX_SPEED_DEG_S);
  }
}

void readSerialNonBlocking() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      rxBuf[rxIdx] = '\0';
      if (rxIdx > 0) {
        processSerialLine(rxBuf);
      }
      rxIdx = 0;
    } else if (c != '\r' && rxIdx < sizeof(rxBuf) - 1) {
      rxBuf[rxIdx++] = c;
    }
  }
}

// ==============================================================================
// 4. تحديث التسارع وسرعة الستيبر
// ==============================================================================
void updatePanRamp() {
  unsigned long nowUs = micros();
  if (nowUs - lastRampMicros < RAMP_INTERVAL_US) return;

  float dt = (nowUs - lastRampMicros) * 1e-6f;
  lastRampMicros = nowUs;

  float desired = (millis() - lastCmdMillis <= CMD_TIMEOUT_MS) ? targetPanSpeedDeg : 0.0f;

  float maxDelta = MAX_ACCEL_DEG_S2 * dt;
  float diff = desired - currentPanSpeedDeg;
  if (diff > maxDelta) diff = maxDelta;
  if (diff < -maxDelta) diff = -maxDelta;
  currentPanSpeedDeg += diff;

  if (fabsf(currentPanSpeedDeg) < 0.05f && desired == 0.0f) {
    currentPanSpeedDeg = 0.0f;
  }

  stepperPan.setSpeed(currentPanSpeedDeg * STEPS_PER_DEG);
}

// ==============================================================================
// 5. setup و loop
// ==============================================================================
void setup() {
  Serial.begin(115200);
  stepperPan.setMaxSpeed(MAX_SPEED_DEG_S * STEPS_PER_DEG);
  stepperPan.setSpeed(0.0f);

  lastRampMicros = micros();
  lastCmdMillis  = millis();
}

void loop() {
  readSerialNonBlocking();
  updatePanRamp();
  stepperPan.runSpeed();
}