#include <Arduino.h>
#include <ESP32Servo.h>

#define TILT_PIN 27
#define PanPin 21
#define TiltPin 22

constexpr int   MIN_US         = 600;   // يوافق 0° ميكانيكياً
constexpr int   MAX_US         = 2400;  // يوافق 180° ميكانيكياً
constexpr float US_PER_DEG     = 10.0f; // 10 us لكل درجة

// زاوية الارتكاز المعتمدة عند 2200 us (600 + 160*10 = 2200 us)
float homeServoDeg = 160.0f;

// حدود أمان تسمح بالحركة من 2200 us حتى 2350 us (+15°) أو للاسفل حتى 750 us
constexpr float MIN_SAFE_ABS_DEG = 15.0f;
constexpr float MAX_SAFE_ABS_DEG = 175.0f;

Servo tiltServo;
Servo PanServo;
Servo TiltServo;

void moveRelativeTilt(float relDeg) {
    float targetAbsDeg = constrain(homeServoDeg + relDeg, MIN_SAFE_ABS_DEG, MAX_SAFE_ABS_DEG);
    int targetUs = lroundf(MIN_US + targetAbsDeg * US_PER_DEG);
    tiltServo.writeMicroseconds(targetUs);
    Serial.printf("[OK] Rel: %+.2f deg | Abs: %.2f deg (%d us)\n", relDeg, targetAbsDeg, targetUs);
}

void setup() {
    Serial.begin(115200);
    tiltServo.setPeriodHertz(50);
    tiltServo.attach(TILT_PIN, MIN_US, MAX_US);
    PanServo.attach(PanPin);
    TiltServo.attach(TiltPin);
    //PanServo.write(0);
    TiltServo.write(0);
    delay(1000);
    //PanServo.write(180);
    TiltServo.write(180);
    delay(1000);
    //PanServo.write(90);
    TiltServo.write(90);
    moveRelativeTilt(0.0f); // يتموضع عند 2200 us تماماً
    delay(400);
    Serial.println("Tilt Ready at 2200 us (160 deg). Send: 10, 0, 2, 1, 0.5");
}

void loop() {
    // if (Serial.available() > 0) {
    //     String cmd = Serial.readStringUntil('\n');
    //     cmd.trim();
    //     if (cmd.length() == 0) return;

    //     char first = toupper(cmd.charAt(0));
    //     if (first == 'C') {
    //         moveRelativeTilt(0.0f);
    //     } else if (first == 'H') {
    //         homeServoDeg = constrain(cmd.substring(1).toFloat(), 20.0f, 170.0f);
    //         moveRelativeTilt(0.0f);
    //     } else if (first == 'S') {
    //         moveRelativeTilt(cmd.substring(1).toFloat());
    //     } else if (isDigit(first) || first == '-' || first == '+') {
    //         moveRelativeTilt(cmd.toFloat());
    //     }
    // }

}