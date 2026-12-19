#include <Arduino.h>
#include <ESP32Servo.h>

// ================= إعدادات محور Tilt (MG90S) =================
constexpr int   SERVO_PIN       = 27;      // دبوس إشارة السيرفو في ESP32
constexpr int   SERVO_MIN_US    = 600;     // الحد الفيزيائي الأدنى (-90°)
constexpr int   SERVO_MAX_US    = 2400;    // الحد الفيزيائي الأقصى (+90°)
constexpr int   SERVO_CENTER_US = 1500;    // المنتصف (0° إزاحة = 90° فعلياً)
constexpr float US_PER_DEG      = 10.0f;   // 1800 us / 180 deg

// الحدود الميكانيكية الآمنة حول المنتصف (±80° = من 10° إلى 170° فعلياً)
constexpr float MIN_ANGLE_DEG   = -80.0f;
constexpr float MAX_ANGLE_DEG   =  80.0f;
// =============================================================

Servo tiltServo;
char rxBuf[32];
uint8_t rxIdx = 0;
float currentAngleDeg = 0.0f;

void setTiltAngle(float angleDeg) {
  if (angleDeg > MAX_ANGLE_DEG) angleDeg = MAX_ANGLE_DEG;
  if (angleDeg < MIN_ANGLE_DEG) angleDeg = MIN_ANGLE_DEG;

  currentAngleDeg = angleDeg;
  int targetUs = (int)lroundf(SERVO_CENTER_US + angleDeg * US_PER_DEG);
  targetUs = constrain(targetUs,
                       SERVO_CENTER_US + (int)(MIN_ANGLE_DEG * US_PER_DEG),
                       SERVO_CENTER_US + (int)(MAX_ANGLE_DEG * US_PER_DEG));
  tiltServo.writeMicroseconds(targetUs);
}

void processLine(char* line) {
  // تخطّي الفراغات الابتدائية
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  // دعم الصيغتين: "12.50" أو "S 12.50"
  if (*line == 'S' || *line == 's') {
    line++;
    while (*line == ' ' || *line == '\t') line++;
  }

  char* endPtr = nullptr;
  float angleDeg = strtof(line, &endPtr);
  if (endPtr != line) {
    setTiltAngle(angleDeg);
  }
}

void setup() {
  Serial.begin(115200);
  ESP32PWM::allocateTimer(0);
  tiltServo.setPeriodHertz(50);
  tiltServo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);

  // توسيط السيرفو عند الإقلاع
  setTiltAngle(0.0f);
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxIdx > 0) {
        rxBuf[rxIdx] = '\0';
        processLine(rxBuf);
        rxIdx = 0;
      }
    } else if (rxIdx < sizeof(rxBuf) - 1) {
      rxBuf[rxIdx++] = c;
    }
  }
}