#include <Arduino.h>
#include <AccelStepper.h>

#define IN1 16
#define IN2 17
#define IN3 18
#define IN4 19

constexpr float STEPS_PER_REV = 4096.0f;
constexpr float STEPS_PER_DEG = STEPS_PER_REV / 360.0f;

// القيم المعتمدة من اختباراتك الميكانيكية (مع هامش أمان 80%)
constexpr float MAX_SPEED_DEG = 80.0f;
constexpr float ACCEL_DEG     = 120.0f;
constexpr float STEP_DEG      = 10.0f; // زاوية الخطوة للاختبار

AccelStepper stepper(AccelStepper::HALF4WIRE, IN1, IN3, IN2, IN4);

void setup() {
    Serial.begin(115200);
    stepper.setMaxSpeed(MAX_SPEED_DEG * STEPS_PER_DEG);
    stepper.setAcceleration(ACCEL_DEG * STEPS_PER_DEG);
    stepper.setCurrentPosition(0);
}

void loop() {
    if (Serial.available() > 0) {
        char cmd = toupper(Serial.read());
        if (cmd == 'M') {
            // خطوة ثابتة إلى +10 درجات (تمنع التفاف السلك حتى لو ضغطتها مرتين)
            stepper.moveTo(lroundf(STEP_DEG * STEPS_PER_DEG));
        } else if (cmd == 'B') {
            // العودة إلى الصفر (مفيد لإعادة التجربة وقياس الـ Backlash)
            stepper.moveTo(0);
        }
    }
    stepper.run();
}