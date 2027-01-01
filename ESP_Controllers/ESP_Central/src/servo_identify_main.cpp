// servo_identify_main.cpp -> Modified for Closed-Loop Stabilization Testing
// Serial Monitor: 115200 baud, Newline (NL)

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "Stabilizer.h"

// ===== نفس توصيلات وإعدادات النظام =====
constexpr uint8_t PITCH_PIN = 26;
constexpr uint8_t ROLL_PIN  = 25;
constexpr uint8_t I2C_SDA   = 21;
constexpr uint8_t I2C_SCL   = 22;

constexpr float PITCH_CENTER = 88.0f, PITCH_MIN = 43.0f, PITCH_MAX = 133.0f;
constexpr float ROLL_CENTER  = 98.0f, ROLL_MIN  = 53.0f, ROLL_MAX  = 143.0f;

constexpr int8_t GX_SIGN     = -1;
constexpr int8_t GY_SIGN     = -1;
constexpr bool   UPSIDE_DOWN = true;
constexpr int8_t PITCH_DIR   = 1;
constexpr int8_t ROLL_DIR    = 1;

constexpr float LOOP_HZ      = 200.0f;

// القيم المحسوبة من تحليل النظام (مع 16-bit PWM و DLPF 0x04)
constexpr float INIT_P_KP = 0.60f, INIT_P_KI = 12.50f, INIT_P_KD = 0.008f;
constexpr float INIT_R_KP = 0.85f, INIT_R_KI = 13.50f, INIT_R_KD = 0.006f;
constexpr float INIT_DB   = 0.35f;

Stabilizer stab(PITCH_PIN, ROLL_PIN, I2C_SDA, I2C_SCL);

// ===== حالة البث والاختبارات الآلية =====
enum class StreamMode : uint8_t { NONE = 0, TEXT, PLOT };
StreamMode streamMode = StreamMode::NONE;
uint32_t lastPrintMs  = 0;
bool stabActive       = false;
bool pendingCalib     = false;

// حالة اختبار الخطوة المغلقة (STEP)
struct StepTest {
    bool     active    = false;
    bool     isRoll    = false;
    float    targetDeg = 0.0f;
    uint32_t startMs   = 0;
    float    peakVal   = 0.0f;
    uint32_t settleMs  = 0;
    double   ssSum     = 0.0;
    uint32_t ssCount   = 0;
} stepTest;

// حالة اختبار قياس الأداء (METRIC)
struct MetricTest {
    bool     active     = false;
    uint32_t startMs    = 0;
    uint32_t durationMs = 5000;
    uint32_t count      = 0;
    double   sumSqP     = 0.0, sumSqR = 0.0;
    float    maxAbsP    = 0.0f, maxAbsR = 0.0f;
    float    minP       =  1e6f, maxP = -1e6f;
    float    minR       =  1e6f, maxR = -1e6f;
} metricTest;

void printHelp() {
    Serial.println("\n========= اوامر اختبار التوازن =========");
    Serial.println("ON                  : تفعيل التوازن");
    Serial.println("OFF                 : ايقاف التوازن (تثبيت الموضع)");
    Serial.println("X                   : ركن تدريجي للمنتصف (Park)");
    Serial.println("REL                 : فصل تغذية المحركات بعد الركن");
    Serial.println("CAL                 : ركن + معايرة الجيروسكوب");
    Serial.println("P <kp> <ki> <kd>    : تعديل PID لمحور Pitch");
    Serial.println("R <kp> <ki> <kd>    : تعديل PID لمحور Roll");
    Serial.println("DB <deg>            : تعديل المنطقة الميتة (Deadband)");
    Serial.println("CTR <pDeg> <rDeg>   : تعديل مركزي السيرفو والانتقال لهما");
    Serial.println("DIR <pDir> <rDir>   : عكس اتجاه المحركات (+1 او -1)");
    Serial.println("T <pDeg> <rDeg>     : تعيين زاوية هدف مخصصة (T 0 0 للافق)");
    Serial.println("STEP P|R <deg>      : اختبار خطوة مغلقة وقياس التجاوز والاستقرار");
    Serial.println("METRIC [sec]        : قياس RMS و Peak و Jitter لمدة 5 ثوانٍ");
    Serial.println("LIVE                : تشغيل/ايقاف عرض القراءات الحية (نصي)");
    Serial.println("PLOT                : تشغيل/ايقاف بث Serial Plotter");
    Serial.println("CFG                 : طباعة الاعدادات الحالية");
    Serial.println("H                   : طباعة هذه القائمة");
    Serial.println("========================================\n");
}

void enableStabilization() {
    if (stab.isParked()) {
        stab.resume();
    } else {
        stab.setEnable(true);
    }
    stabActive = true;
    Serial.println("[OK] Stabilization ON");
}

void disableStabilization() {
    stepTest.active = false;
    stab.resetTargets();
    stab.setEnable(false);
    stabActive = false;
    Serial.println("[OK] Stabilization OFF");
}

void updateAutomatedTests() {
    uint32_t nowMs = millis();

    // 1) إكمال المعايرة المعلّقة بمجرد انتهاء الركن
    if (pendingCalib && stab.isParked()) {
        pendingCalib = false;
        if (stab.calibrateGyro()) {
            Serial.println("[CAL] Keep platform completely still (~2s)...");
        } else {
            Serial.println("[ERR] Failed to start calibration");
        }
    }

    static bool wasCalibrating = false;
    if (wasCalibrating && !stab.isCalibrating()) {
        Serial.printf("[CAL] %s\n", stab.lastCalibrationOk() ? "DONE (OK)" : "FAILED (platform moved)");
    }
    wasCalibrating = stab.isCalibrating();

    // 2) اختبار الخطوة المغلقة (لمدة ثانيتين ثم العودة للصفر)
    if (stepTest.active) {
        uint32_t elapsed = nowMs - stepTest.startMs;
        float val = stepTest.isRoll ? stab.getRoll() : stab.getPitch();
        float sgn = (stepTest.targetDeg >= 0.0f) ? 1.0f : -1.0f;

        if (val * sgn > stepTest.peakVal * sgn) {
            stepTest.peakVal = val;
        }
        if (fabsf(val - stepTest.targetDeg) > 1.0f) {
            stepTest.settleMs = elapsed;
        }
        if (elapsed >= 1500) {
            stepTest.ssSum += val;
            stepTest.ssCount++;
        }

        if (elapsed >= 2000) {
            float ssMean = (stepTest.ssCount > 0)
                               ? static_cast<float>(stepTest.ssSum / stepTest.ssCount)
                               : val;
            float osDeg = fmaxf(0.0f, (stepTest.peakVal - stepTest.targetDeg) * sgn);
            float osPct = (fabsf(stepTest.targetDeg) > 0.1f)
                              ? (osDeg / fabsf(stepTest.targetDeg)) * 100.0f
                              : 0.0f;
            float ssErr = stepTest.targetDeg - ssMean;

            Serial.printf("[STEP %s %.1f deg] Peak=%.2f deg | Overshoot=%.1f%% (%.2f deg) | Settle(<1 deg)=%lu ms | SS_Err=%+.2f deg\n",
                          stepTest.isRoll ? "ROLL" : "PITCH",
                          stepTest.targetDeg,
                          stepTest.peakVal,
                          osPct, osDeg,
                          static_cast<unsigned long>(stepTest.settleMs),
                          ssErr);

            stab.resetTargets();
            stepTest.active = false;
        }
    }

    // 3) قياس دقة التوازن والاهتزاز (METRIC)
    if (metricTest.active) {
        float ep = stab.getTargetPitch() - stab.getPitch();
        float er = stab.getTargetRoll()  - stab.getRoll();

        metricTest.sumSqP += static_cast<double>(ep) * ep;
        metricTest.sumSqR += static_cast<double>(er) * er;
        if (fabsf(ep) > metricTest.maxAbsP) metricTest.maxAbsP = fabsf(ep);
        if (fabsf(er) > metricTest.maxAbsR) metricTest.maxAbsR = fabsf(er);
        if (ep < metricTest.minP) metricTest.minP = ep;
        if (ep > metricTest.maxP) metricTest.maxP = ep;
        if (er < metricTest.minR) metricTest.minR = er;
        if (er > metricTest.maxR) metricTest.maxR = er;
        metricTest.count++;

        if (nowMs - metricTest.startMs >= metricTest.durationMs) {
            float rmsP = sqrtf(static_cast<float>(metricTest.sumSqP / metricTest.count));
            float rmsR = sqrtf(static_cast<float>(metricTest.sumSqR / metricTest.count));
            float p2pP = metricTest.maxP - metricTest.minP;
            float p2pR = metricTest.maxR - metricTest.minR;

            Serial.println("----- Stabilization Metric Report -----");
            Serial.printf("Pitch : RMS=%.3f deg | Peak=%.2f deg | Jitter(P2P)=%.2f deg\n",
                          rmsP, metricTest.maxAbsP, p2pP);
            Serial.printf("Roll  : RMS=%.3f deg | Peak=%.2f deg | Jitter(P2P)=%.2f deg\n",
                          rmsR, metricTest.maxAbsR, p2pR);
            Serial.printf("Health: %s | I2C Recoveries=%lu\n",
                          stab.isHealthy() ? "OK" : "FAULT",
                          static_cast<unsigned long>(stab.getRecoveryCount()));
            Serial.println("---------------------------------------");
            metricTest.active = false;
        }
    }
}

void processLine(const char *line) {
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    char cmd[16] = {0};
    int i = 0;
    while (line[i] && !isspace(static_cast<unsigned char>(line[i])) && i < 15) {
        cmd[i] = static_cast<char>(toupper(static_cast<unsigned char>(line[i])));
        i++;
    }
    const char *args = line + i;

    if (strcmp(cmd, "H") == 0 || strcmp(cmd, "HELP") == 0) {
        printHelp();
    } else if (strcmp(cmd, "ON") == 0) {
        enableStabilization();
    } else if (strcmp(cmd, "OFF") == 0) {
        disableStabilization();
    } else if (strcmp(cmd, "X") == 0 || strcmp(cmd, "PARK") == 0) {
        stepTest.active = false;
        stab.resetTargets();
        stab.park();
        stabActive = false;
        Serial.println("[OK] Parking both servos to center...");
    } else if (strcmp(cmd, "REL") == 0) {
        if (stab.release()) {
            stabActive = false;
            Serial.println("[OK] Servos released");
        } else {
            Serial.println("[ERR] Send X (park) first and wait until parked");
        }
    } else if (strcmp(cmd, "CAL") == 0) {
        if (stab.isParked()) {
            if (stab.calibrateGyro()) {
                Serial.println("[CAL] Keep platform completely still (~2s)...");
            }
        } else {
            stepTest.active = false;
            stab.park();
            stabActive = false;
            pendingCalib = true;
            Serial.println("[CAL] Parking first, then calibrating gyro...");
        }
    } else if (strcmp(cmd, "P") == 0) {
        float kp, ki, kd;
        if (sscanf(args, "%f %f %f", &kp, &ki, &kd) == 3) {
            stab.setPitchPID(kp, ki, kd);
            Serial.printf("[OK] Pitch PID: Kp=%.3f Ki=%.2f Kd=%.4f\n", kp, ki, kd);
        } else {
            Serial.println("[ERR] Usage: P <kp> <ki> <kd>");
        }
    } else if (strcmp(cmd, "R") == 0) {
        float kp, ki, kd;
        if (sscanf(args, "%f %f %f", &kp, &ki, &kd) == 3) {
            stab.setRollPID(kp, ki, kd);
            Serial.printf("[OK] Roll PID: Kp=%.3f Ki=%.2f Kd=%.4f\n", kp, ki, kd);
        } else {
            Serial.println("[ERR] Usage: R <kp> <ki> <kd>");
        }
    } else if (strcmp(cmd, "DB") == 0) {
        float db;
        if (sscanf(args, "%f", &db) == 1) {
            stab.setDeadband(db);
            Serial.printf("[OK] Deadband = %.2f deg\n", db);
        } else {
            Serial.println("[ERR] Usage: DB <deg>");
        }
    } else if (strcmp(cmd, "CTR") == 0) {
        float pc, rc;
        if (sscanf(args, "%f %f", &pc, &rc) == 2) {
            stab.setServoCenter(pc, rc);
            // الانتقال السلس للمركزين الجديدين إذا كان التوازن متوقفاً
            if (!stabActive) {
                if (stab.isParked()) stab.resume();
                stab.park();
            }
            Serial.printf("[OK] Centers set: Pitch=%.1f, Roll=%.1f\n", pc, rc);
        } else {
            Serial.println("[ERR] Usage: CTR <pitchCenter> <rollCenter>");
        }
    } else if (strcmp(cmd, "DIR") == 0) {
        int pd, rd;
        if (sscanf(args, "%d %d", &pd, &rd) == 2) {
            stab.setServoDirection(static_cast<int8_t>(pd), static_cast<int8_t>(rd));
            stab.resetIntegrals();
            Serial.printf("[OK] Directions set: Pitch=%+d, Roll=%+d\n", (pd >= 0 ? 1 : -1), (rd >= 0 ? 1 : -1));
        } else {
            Serial.println("[ERR] Usage: DIR <+1|-1> <+1|-1>");
        }
    } else if (strcmp(cmd, "T") == 0) {
        float tp, tr;
        if (sscanf(args, "%f %f", &tp, &tr) == 2) {
            stab.setTargets(tp, tr);
            Serial.printf("[OK] Targets: Pitch=%.1f deg, Roll=%.1f deg\n", tp, tr);
        } else {
            Serial.println("[ERR] Usage: T <pitchDeg> <rollDeg>");
        }
    } else if (strcmp(cmd, "STEP") == 0) {
        char ax = 0;
        float deg = 0.0f;
        if (sscanf(args, " %c %f", &ax, &deg) == 2) {
            ax = static_cast<char>(toupper(static_cast<unsigned char>(ax)));
            if ((ax == 'P' || ax == 'R') && fabsf(deg) >= 1.0f && fabsf(deg) <= 25.0f) {
                if (!stabActive) enableStabilization();
                stepTest = StepTest{};
                stepTest.active    = true;
                stepTest.isRoll    = (ax == 'R');
                stepTest.targetDeg = deg;
                stepTest.startMs   = millis();
                stepTest.peakVal   = stepTest.isRoll ? stab.getRoll() : stab.getPitch();
                stab.setTargets(stepTest.isRoll ? 0.0f : deg,
                                stepTest.isRoll ? deg  : 0.0f);
                Serial.printf("[STEP] Running %s step to %+.1f deg (2 s)...\n",
                              stepTest.isRoll ? "ROLL" : "PITCH", deg);
            } else {
                Serial.println("[ERR] Usage: STEP P|R <deg> (1..25 deg)");
            }
        } else {
            Serial.println("[ERR] Usage: STEP P|R <deg>");
        }
    } else if (strcmp(cmd, "METRIC") == 0) {
        float sec = 5.0f;
        sscanf(args, "%f", &sec);
        sec = constrain(sec, 1.0f, 30.0f);
        metricTest = MetricTest{};
        metricTest.active     = true;
        metricTest.startMs    = millis();
        metricTest.durationMs = static_cast<uint32_t>(sec * 1000.0f);
        Serial.printf("[METRIC] Measuring for %.1f s...\n", sec);
    } else if (strcmp(cmd, "LIVE") == 0) {
        streamMode = (streamMode == StreamMode::TEXT) ? StreamMode::NONE : StreamMode::TEXT;
        Serial.printf("[OK] LIVE telemetry %s\n", streamMode == StreamMode::TEXT ? "ON" : "OFF");
    } else if (strcmp(cmd, "PLOT") == 0) {
        streamMode = (streamMode == StreamMode::PLOT) ? StreamMode::NONE : StreamMode::PLOT;
        if (streamMode == StreamMode::PLOT) {
            Serial.println("pitch,roll,targetP,targetR,srvP,srvR");
        }
    } else if (strcmp(cmd, "CFG") == 0) {
        stab.printConfig(Serial);
    } else {
        Serial.printf("[ERR] Unknown command: %s (send H for help)\n", cmd);
    }
}

char serialBuf[64];
uint8_t serialIdx = 0;

void setup() {
    Serial.begin(115200);
    delay(300);

    // تمرير إعدادات العتاد قبل begin()
    stab.setUpsideDown(UPSIDE_DOWN);
    stab.setGyroSigns(GX_SIGN, GY_SIGN);
    stab.setServoDirection(PITCH_DIR, ROLL_DIR);
    stab.setServoCenter(PITCH_CENTER, ROLL_CENTER);
    stab.setServoLimits(PITCH_MIN, PITCH_MAX, ROLL_MIN, ROLL_MAX);
    stab.setPitchPID(INIT_P_KP, INIT_P_KI, INIT_P_KD);
    stab.setRollPID(INIT_R_KP, INIT_R_KI, INIT_R_KD);
    stab.setDeadband(INIT_DB);

    Serial.println("[INIT] Starting Stabilizer & calibrating MPU-6050 (keep still)...");
    if (!stab.begin(LOOP_HZ)) {
        Serial.println("[ERR] MPU-6050 not found! Check wiring (SDA=21, SCL=22).");
        while (true) delay(1000);
    }

    // بدء التشغيل في وضع آمن (مُعطّل) للتحقق من الزوايا قبل تفعيل الحلقة المغلقة
    stab.setEnable(false);
    stabActive = false;

    stab.printConfig(Serial);
    Serial.printf("[READY] Current angle: Pitch=%+.2f deg, Roll=%+.2f deg\n",
                  stab.getPitch(), stab.getRoll());
    printHelp();
    Serial.println("--> Send 'ON' to start stabilization, or 'LIVE' to inspect angles first.");
}

void loop() {
    // 1. تحديث حلقة التوازن غير الحاجبة (200 Hz)
    if (stab.update()) {
        updateAutomatedTests();

        uint32_t nowMs = millis();
        if (streamMode == StreamMode::TEXT && (nowMs - lastPrintMs >= 100)) {
            lastPrintMs = nowMs;
            Serial.printf("P:%+6.2f (T:%+4.1f S:%5.1f) | R:%+6.2f (T:%+4.1f S:%5.1f) | %s\n",
                          stab.getPitch(), stab.getTargetPitch(), stab.getPitchServoAngle(),
                          stab.getRoll(),  stab.getTargetRoll(),  stab.getRollServoAngle(),
                          stabActive ? "ON" : "OFF");
        } else if (streamMode == StreamMode::PLOT && (nowMs - lastPrintMs >= 20)) {
            lastPrintMs = nowMs;
            Serial.printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                          stab.getPitch(), stab.getRoll(),
                          stab.getTargetPitch(), stab.getTargetRoll(),
                          stab.getPitchServoAngle() - PITCH_CENTER,
                          stab.getRollServoAngle()  - ROLL_CENTER);
        }
    }

    // 2. استقبال أوامر السيريال
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\n' || c == '\r') {
            if (serialIdx > 0) {
                serialBuf[serialIdx] = '\0';
                processLine(serialBuf);
                serialIdx = 0;
            }
        } else if (serialIdx < sizeof(serialBuf) - 1) {
            serialBuf[serialIdx++] = c;
        }
    }
}