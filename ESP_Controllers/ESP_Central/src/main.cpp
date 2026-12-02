#include <Arduino.h>
#include <ctype.h>
#include <stdio.h>
#include "Stabilizer.h"
#include "Tracking.h"

const int PITCH_SERVO = 26;
const int ROLL_SERVO = 25;
const int I2C_SDA = 21;
const int I2C_SCL = 22;

//const int TILT_SERVO = 27;
//const int STEP_IN2 = 17;
//const int STEP_IN3 = 18;
//const int STEP_IN4 = 19;
//const int STEP_IN1 = 16;

Stabilizer gimbal(PITCH_SERVO, ROLL_SERVO, I2C_SDA, I2C_SCL);

char serialBuf[64];
uint8_t serialIdx = 0;

void processSerialLine(const char* line) {
    // تجاهل المسافات في بداية السطر
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (*line == '\0') {
        return;
    }

    char cmd = static_cast<char>(toupper(static_cast<unsigned char>(*line)));
    float kp = 0.0f, ki = 0.0f, kd = 0.0f;

    if (cmd == 'P' || cmd == 'R' || cmd == 'B') {
        if (sscanf(line + 1, "%f %f %f", &kp, &ki, &kd) == 3) {
            if (cmd == 'P') {
                gimbal.setPitchPID(kp, ki, kd);
                Serial.printf("[OK] Pitch PID -> Kp=%.3f, Ki=%.3f, Kd=%.4f\n", kp, ki, kd);
            } else if (cmd == 'R') {
                gimbal.setRollPID(kp, ki, kd);
                Serial.printf("[OK] Roll PID  -> Kp=%.3f, Ki=%.3f, Kd=%.4f\n", kp, ki, kd);
            } else { // 'B' للمحورين معاً
                gimbal.setPitchPID(kp, ki, kd);
                gimbal.setRollPID(kp, ki, kd);
                Serial.printf("[OK] Both PID  -> Kp=%.3f, Ki=%.3f, Kd=%.4f\n", kp, ki, kd);
            }
        } else {
            Serial.println("[خطأ] الصيغة: P kp ki kd | R kp ki kd | B kp ki kd");
        }
    } else if (cmd == 'Z') {
        gimbal.resetIntegrals();
        Serial.println("[OK] تم تصفير الحد التكاملي للمحورين.");
    } else {
        Serial.println("[خطأ] أمر غير معروف. استخدم: P أو R أو B أو Z");
    }
}

void handleSerialInput() {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());

        if (c == '\n' || c == '\r') {
            if (serialIdx > 0) {
                serialBuf[serialIdx] = '\0';
                processSerialLine(serialBuf);
                serialIdx = 0;
            }
        } else if (serialIdx < sizeof(serialBuf) - 1) {
            serialBuf[serialIdx++] = c;
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);

    Serial.println("جاري تهيئة النظام ومعايرة الحساس... اترك القاعدة ثابتة.");
    if (!gimbal.begin()) {
        Serial.println("خطأ: تعذر الاتصال بحساس MPU-6050!");
        while (true) {
            delay(1000);
        }
    }

    Serial.println("النظام يعمل. الأوامر المتاحة:");
    Serial.println("  P kp ki kd  -> تعديل Pitch فقط (مثال: P 1.2 4.5 0.02)");
    Serial.println("  R kp ki kd  -> تعديل Roll فقط  (مثال: R 1.0 3.8 0.015)");
    Serial.println("  B kp ki kd  -> تعديل المحورين معاً (مثال: B 1.0 4.0 0.02)");
    Serial.println("  Z           -> تصفير التكامل عند الحاجة");
}

void loop() {
    handleSerialInput();
    gimbal.update();
}
