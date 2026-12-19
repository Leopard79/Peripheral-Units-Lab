#include <Arduino.h>
#include <ctype.h>
#include <stdio.h>
#include "Stabilizer.h"
#include "Tracking.h"

constexpr uint8_t PITCH_SERVO = 26;
constexpr uint8_t ROLL_SERVO  = 25;
constexpr uint8_t I2C_SDA     = 21;
constexpr uint8_t I2C_SCL     = 22;

constexpr uint8_t TILT_SERVO  = 27;
constexpr uint8_t STEP_IN1    = 16;
constexpr uint8_t STEP_IN2    = 17;
constexpr uint8_t STEP_IN3    = 18;
constexpr uint8_t STEP_IN4    = 19;


Stabilizer stab(PITCH_SERVO, ROLL_SERVO, I2C_SDA, I2C_SCL);

// حفظ آخر قيم PID مطبّقة لطباعتها عند الطلب
float pKp = 0.0f, pKi = 0.0f, pKd = 0.0f;
float rKp = 0.0f, rKi = 0.0f, rKd = 0.0f;
float deadbandDeg = 0.0f;

// مخزن قراءة السيريال بدون تعطيل الحلقة
char serialBuf[64];
uint8_t serialIdx = 0;

uint32_t lastPrintMs = 0;
bool liveLog = true;

void printHelp() {
    Serial.println("\n--- PID Tuning Commands ---");
    Serial.println("  P kp ki kd  -> Pitch PID   (ex: P 0.30 2.50 0.005)");
    Serial.println("  R kp ki kd  -> Roll PID    (ex: R 0.30 2.50 0.005)");
    Serial.println("  B kp ki kd  -> Both PID    (ex: B 0.25 2.00 0.000)");
    Serial.println("  D deg       -> Deadband    (ex: D 0.8)");
    Serial.println("  E 1 / E 0   -> Enable / Disable stabilization");
    Serial.println("  Z           -> Reset PID integrals");
    Serial.println("  S           -> Show current PID & Deadband values");
    Serial.println("  L           -> Toggle live angle log");
    Serial.println("  H           -> Show this help");
    Serial.println("---------------------------");
}

void printCurrentValues() {
    Serial.printf("[CFG] Pitch PID: Kp=%.3f Ki=%.3f Kd=%.4f\n", pKp, pKi, pKd);
    Serial.printf("[CFG] Roll  PID: Kp=%.3f Ki=%.3f Kd=%.4f\n", rKp, rKi, rKd);
    Serial.printf("[CFG] Deadband : %.2f deg | Healthy:%d | Rec:%lu\n",
                  deadbandDeg,
                  stab.isHealthy() ? 1 : 0,
                  static_cast<unsigned long>(stab.getRecoveryCount()));
}

void processSerialLine(const char* line) {
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (*line == '\0') {
        return;
    }

    char cmd = static_cast<char>(toupper(static_cast<unsigned char>(*line)));
    float v1 = 0.0f, v2 = 0.0f, v3 = 0.0f;

    switch (cmd) {
        case 'P':
            if (sscanf(line + 1, "%f %f %f", &v1, &v2, &v3) == 3) {
                pKp = v1; pKi = v2; pKd = v3;
                stab.setPitchPID(pKp, pKi, pKd);
                Serial.printf("[OK] Pitch PID -> Kp=%.3f, Ki=%.3f, Kd=%.4f\n", pKp, pKi, pKd);
            } else {
                Serial.println("[ERR] Usage: P kp ki kd");
            }
            break;

        case 'R':
            if (sscanf(line + 1, "%f %f %f", &v1, &v2, &v3) == 3) {
                rKp = v1; rKi = v2; rKd = v3;
                stab.setRollPID(rKp, rKi, rKd);
                Serial.printf("[OK] Roll PID  -> Kp=%.3f, Ki=%.3f, Kd=%.4f\n", rKp, rKi, rKd);
            } else {
                Serial.println("[ERR] Usage: R kp ki kd");
            }
            break;

        case 'B':
            if (sscanf(line + 1, "%f %f %f", &v1, &v2, &v3) == 3) {
                pKp = rKp = v1;
                pKi = rKi = v2;
                pKd = rKd = v3;
                stab.setPitchPID(pKp, pKi, pKd);
                stab.setRollPID(rKp, rKi, rKd);
                Serial.printf("[OK] Both PID  -> Kp=%.3f, Ki=%.3f, Kd=%.4f\n", v1, v2, v3);
            } else {
                Serial.println("[ERR] Usage: B kp ki kd");
            }
            break;

        case 'D':
            if (sscanf(line + 1, "%f", &v1) == 1) {
                deadbandDeg = (v1 >= 0.0f) ? v1 : 0.0f;
                stab.setDeadband(deadbandDeg);
                Serial.printf("[OK] Deadband -> %.2f deg\n", deadbandDeg);
            } else {
                Serial.println("[ERR] Usage: D deg");
            }
            break;

        case 'E': {
            int en = 0;
            if (sscanf(line + 1, "%d", &en) == 1) {
                stab.setEnable(en != 0);
                Serial.printf("[OK] Stabilization %s\n", (en != 0) ? "ENABLED" : "DISABLED");
            } else {
                Serial.println("[ERR] Usage: E 1 or E 0");
            }
            break;
        }

        case 'Z':
            stab.resetIntegrals();
            Serial.println("[OK] Integrals reset.");
            break;

        case 'S':
            printCurrentValues();
            break;

        case 'L':
            liveLog = !liveLog;
            Serial.printf("[OK] Live log %s\n", liveLog ? "ON" : "OFF");
            break;

        case 'H':
            printHelp();
            break;

        default:
            Serial.println("[ERR] Unknown command. Send 'H' for help.");
            break;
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
    delay(300);
    stab.printConfig(Serial);
    // إعدادات ابتدائية هادئة قبل begin()
    //stab.setPitchPID(pKp, pKi, pKd);
    //stab.setRollPID(rKp, rKi, rKd);
    //stab.setDeadband(deadbandDeg);

    Serial.println("Initializing Stabilizer... Keep platform still.");
    if (!stab.begin(200.0f)) {
        Serial.println("[ERROR] begin() failed! Check MPU-6050 wiring.");
        while (true) {
            delay(1000);
        }
    }

    Serial.println("[OK] Stabilizer running.");
    printCurrentValues();
    printHelp();
}

void loop() {
    handleSerialInput();
    stab.update();

    uint32_t nowMs = millis();
    if (liveLog && (nowMs - lastPrintMs >= 250)) {
        lastPrintMs = nowMs;
        Serial.printf("Roll:%6.2f (S:%5.1f) | Pitch:%6.2f (S:%5.1f) | Rec:%lu\n",
                      stab.getRoll(),
                      stab.getRollServoAngle(),
                      stab.getPitch(),
                      stab.getPitchServoAngle(),
                      static_cast<unsigned long>(stab.getRecoveryCount()));
    }
}