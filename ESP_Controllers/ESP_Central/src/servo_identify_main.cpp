// servo_identify_main.cpp
// Open-loop identification of the FIXED platform parameters used in the Simulink model:
//   servo_tau, servo_vmax, servo_db, pwm_delay  (+ platform/servo gain k and backlash)
//
// How it works: the stabilizer is NOT running. This sketch drives ONE servo directly
// (pulse width in us, same 500..2400 us mapping as Stabilizer.h) and measures the
// resulting platform motion with the MPU-6050 mounted on the platform (gyro rate +
// complementary angle, sensor DLPF set to 184 Hz so the sensor adds only ~2 ms).
//
// Use: put this file as main.cpp in a PlatformIO project (or temporarily replace main.cpp;
// same libs: ESP32Servo, MPU6050_light). Keep the BASE fixed and the platform loaded exactly
// as in normal operation (camera mounted, same servo supply voltage).
// Serial Monitor 115200, line ending "Newline". Send H for help, ALL to run everything.

#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <MPU6050_light.h>
#include <math.h>
#include <stdio.h>
#include <ctype.h>

// ===== must match Stabilizer.h / main.cpp =====
constexpr uint8_t PITCH_PIN = 26;
constexpr uint8_t ROLL_PIN  = 25;
constexpr uint8_t I2C_SDA   = 21;
constexpr uint8_t I2C_SCL   = 22;
constexpr float PITCH_CENTER = 88.0f, PITCH_MIN = 43.0f, PITCH_MAX = 133.0f;
constexpr float ROLL_CENTER  = 98.0f, ROLL_MIN  = 53.0f, ROLL_MAX  = 143.0f;
constexpr int   GX_SIGN = -1;          // setGyroSigns(gx, gy)
constexpr int   GY_SIGN = -1;
constexpr bool  UPSIDE_DOWN = true;    // setUpsideDown()
constexpr int   PULSE_MIN_US = 500;
constexpr int   PULSE_MAX_US = 2400;

// ===== test settings =====
constexpr float    US_PER_DEG   = (PULSE_MAX_US - PULSE_MIN_US) / 180.0f;
constexpr uint32_t SAMPLE_US    = 2000;       // 500 Hz sampling
constexpr float    ALPHA        = 0.995f;     // complementary filter (500 Hz)
constexpr float    SENSOR_DELAY_MS = 2.0f;    // MPU DLPF 184 Hz gyro delay (subtracted from delay)
constexpr int      MAXS         = 800;        // samples per recording (1.6 s)

Servo   srvP, srvR;
MPU6050 mpu(Wire);

int   axisSel = 0;                 // 0 = pitch, 1 = roll
float gAngle = 0.0f, gRate = 0.0f;
uint32_t nextTickUs = 0, lastTickUs = 0;

struct Rec {
    float t[MAXS], a[MAXS], r[MAXS];
    int   n = 0;
    float tCmd = -1.0f, fromOff = 0.0f, toOff = 0.0f;
} rec;

struct Stat { float mean; float sd; };
struct StepRes { bool ok; float delayMs; float tauMs; float peakRate; float gain; };

// results
float resK = NAN, resTau = NAN, resVmax = NAN, resDb = NAN, resDelay = NAN, resHyst = NAN;

// ---------------------------------------------------------------- helpers
float centerOf() { return axisSel ? ROLL_CENTER : PITCH_CENTER; }

int degToUs(float deg) { return static_cast<int>(lroundf(PULSE_MIN_US + deg * US_PER_DEG)); }

void setUs(int us) {
    if (axisSel) srvR.writeMicroseconds(us);
    else         srvP.writeMicroseconds(us);
}

void cmdOffset(float off) {
    float lo = axisSel ? ROLL_MIN : PITCH_MIN;
    float hi = axisSel ? ROLL_MAX : PITCH_MAX;
    float deg = constrain(centerOf() + off, lo, hi);
    setUs(degToUs(deg));
}

void readSensor(float dt) {
    mpu.update();
    float ax = mpu.getAccX();
    float ay = mpu.getAccY();
    float az = UPSIDE_DOWN ? -mpu.getAccZ() : mpu.getAccZ();
    float mag = sqrtf(ax * ax + ay * ay + az * az);

    gRate = axisSel ? GX_SIGN * mpu.getGyroX() : GY_SIGN * mpu.getGyroY();
    float accAng = axisSel ? atan2f(ay, az) * RAD_TO_DEG
                           : atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

    gAngle += gRate * dt;
    if (mag >= 0.85f && mag <= 1.15f) {
        gAngle = ALPHA * gAngle + (1.0f - ALPHA) * accAng;
    }
}

void tick() {
    while (static_cast<int32_t>(micros() - nextTickUs) < 0) { }
    uint32_t now = micros();
    float dt = static_cast<float>(now - lastTickUs) * 1e-6f;
    if (dt <= 0.0f || dt > 0.02f) dt = SAMPLE_US * 1e-6f;
    lastTickUs = now;
    nextTickUs += SAMPLE_US;
    if (static_cast<int32_t>(now - nextTickUs) > 0) nextTickUs = now + SAMPLE_US;  // fell behind
    readSensor(dt);
}

Stat settleMeasure(uint32_t holdMs, uint32_t avgMs) {
    int total = static_cast<int>(holdMs * 1000UL / SAMPLE_US);
    int avgN  = static_cast<int>(avgMs * 1000UL / SAMPLE_US);
    if (avgN < 1) avgN = 1;
    double s = 0.0, s2 = 0.0;
    int c = 0;
    for (int i = 0; i < total; i++) {
        tick();
        if (i >= total - avgN) {
            s += gAngle;
            s2 += static_cast<double>(gAngle) * gAngle;
            c++;
        }
    }
    Stat st{0.0f, 0.0f};
    if (c > 0) {
        double m = s / c;
        double v = s2 / c - m * m;
        st.mean = static_cast<float>(m);
        st.sd = static_cast<float>(sqrt(v > 0.0 ? v : 0.0));
    }
    return st;
}

float median(float *v, int n) {
    for (int i = 1; i < n; i++) {
        float x = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; }
        v[j + 1] = x;
    }
    return (n % 2) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

// ---------------------------------------------------------------- step recording
void recordStep(float fromOff, float toOff, uint32_t preMs, uint32_t totalMs) {
    cmdOffset(fromOff);
    settleMeasure(700, 200);

    rec.n = 0;
    rec.fromOff = fromOff;
    rec.toOff = toOff;
    rec.tCmd = -1.0f;

    uint32_t t0 = micros();
    uint32_t tCmdAbs = t0 + preMs * 1000UL + static_cast<uint32_t>(random(0, 20000));  // random phase vs 20 ms PWM frame
    bool sent = false;

    while (rec.n < MAXS) {
        tick();
        uint32_t now = micros();
        if (!sent && static_cast<int32_t>(now - tCmdAbs) >= 0) {
            uint32_t ts = micros();
            cmdOffset(toOff);
            rec.tCmd = static_cast<float>(ts - t0) * 1e-3f;
            sent = true;
        }
        rec.t[rec.n] = static_cast<float>(now - t0) * 1e-3f;
        rec.a[rec.n] = gAngle;
        rec.r[rec.n] = gRate;
        rec.n++;
        if ((now - t0) / 1000UL >= totalMs) break;
    }
}

StepRes analyzeStep() {
    StepRes r{false, 0.0f, 0.0f, 0.0f, 0.0f};
    int n = rec.n;
    if (n < 50 || rec.tCmd < 0.0f) return r;

    double sy = 0.0, sr2 = 0.0;
    int nb = 0;
    for (int i = 0; i < n; i++) {
        if (rec.t[i] < rec.tCmd - 5.0f) {
            sy += rec.a[i];
            sr2 += static_cast<double>(rec.r[i]) * rec.r[i];
            nb++;
        }
    }
    if (nb < 5) return r;
    float y0 = static_cast<float>(sy / nb);
    float sdr = static_cast<float>(sqrt(sr2 / nb));

    double sf = 0.0;
    int nf = 0;
    for (int i = 0; i < n; i++) {
        if (rec.t[i] > rec.t[n - 1] - 250.0f) { sf += rec.a[i]; nf++; }
    }
    if (nf < 5) return r;
    float yss = static_cast<float>(sf / nf);
    float delta = yss - y0;
    float stepDeg = rec.toOff - rec.fromOff;
    r.gain = delta / stepDeg;
    if (fabsf(delta) < 1.0f) return r;

    float thr = fmaxf(8.0f, 6.0f * sdr);
    int iM = -1;
    for (int i = 0; i < n; i++) {
        if (rec.t[i] >= rec.tCmd && fabsf(rec.r[i]) > thr) { iM = i; break; }
    }
    if (iM < 0) return r;

    float peak = 0.0f;
    for (int i = 2; i < n - 2; i++) {
        float m = (rec.r[i - 2] + rec.r[i - 1] + rec.r[i] + rec.r[i + 1] + rec.r[i + 2]) / 5.0f;
        if (fabsf(m) > peak) peak = fabsf(m);
    }

    int j = -1;
    for (int i = iM; i < n; i++) {
        if ((rec.a[i] - y0) / delta >= 0.632f) { j = i; break; }
    }
    if (j < 0) return r;

    r.delayMs = rec.t[iM] - rec.tCmd;
    r.tauMs = rec.t[j] - rec.t[iM];
    r.peakRate = peak;
    r.ok = true;
    return r;
}

// ---------------------------------------------------------------- tests
void testGain() {
    Serial.println("[GAIN] static sweep -20..+20 and back (about 14 s)");
    const float offs[9] = {-20, -10, 0, 10, 20, 10, 0, -10, -20};
    float m[9];
    for (int i = 0; i < 9; i++) {
        cmdOffset(offs[i]);
        Stat s = settleMeasure(1000, 400);
        m[i] = s.mean;
        Serial.printf("  servo %+6.1f deg -> platform %+7.3f deg\n", offs[i], m[i]);
    }
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int i = 0; i < 9; i++) { sx += offs[i]; sy += m[i]; sxx += offs[i] * offs[i]; sxy += offs[i] * m[i]; }
    double den = 9.0 * sxx - sx * sx;
    double k = (9.0 * sxy - sx * sy) / den;
    double b = (sy - k * sx) / 9.0;
    float maxRes = 0.0f;
    for (int i = 0; i < 9; i++) {
        float res = fabsf(static_cast<float>(m[i] - (k * offs[i] + b)));
        if (res > maxRes) maxRes = res;
    }
    float hyst = fmaxf(fabsf(m[3] - m[5]), fmaxf(fabsf(m[2] - m[6]), fabsf(m[1] - m[7])));
    resK = static_cast<float>(k);
    resHyst = hyst;
    Serial.printf("[GAIN] k = %.3f platform deg per servo deg | max nonlinearity %.2f deg | up/down backlash %.2f deg\n",
                  resK, maxRes, hyst);
    cmdOffset(0.0f);
}

void testDeadband() {
    Serial.println("[DEADBAND] 2 us increments up to 50 us (about 12 s)");
    constexpr int STEPS = 25;
    constexpr int STEP_US = 2;
    int centerUs = degToUs(centerOf());

    setUs(centerUs);
    settleMeasure(1500, 300);
    float b[4];
    for (int i = 0; i < 4; i++) b[i] = settleMeasure(300, 300).mean;
    float a0 = 0.0f;
    for (int i = 0; i < 4; i++) a0 += b[i];
    a0 /= 4.0f;
    float var = 0.0f;
    for (int i = 0; i < 4; i++) var += (b[i] - a0) * (b[i] - a0);
    float sd = sqrtf(var / 3.0f);
    float thr = fmaxf(0.06f, 4.0f * sd);

    float a[STEPS + 1];
    for (int i = 1; i <= STEPS; i++) {
        setUs(centerUs + i * STEP_US);
        a[i] = settleMeasure(400, 200).mean;
    }
    int first = -1;
    for (int i = 1; i <= STEPS; i++) {
        bool cur = fabsf(a[i] - a0) > thr;
        bool nxt = (i == STEPS) ? true : (fabsf(a[i + 1] - a0) > thr);
        if (cur && nxt) { first = i; break; }
    }
    Serial.printf("[DEADBAND] noise threshold %.3f deg (platform)\n", thr);
    if (first < 0) {
        Serial.println("[DEADBAND] no clear motion up to 50 us: servo db >= 4.7 deg or the platform is stuck");
        resDb = NAN;
    } else {
        float us = static_cast<float>(first * STEP_US);
        resDb = us / US_PER_DEG;
        Serial.printf("[DEADBAND] first motion at +%d us (%.2f servo deg)\n", first * STEP_US, resDb);
    }
    setUs(centerUs);
    settleMeasure(500, 100);
}

void testSmallStep() {
    Serial.println("[STEP] 10 deg servo step x6, random phase vs PWM frame (about 15 s)");
    constexpr int REPS = 6;
    float dl[REPS], ta[REPS];
    int ok = 0;
    for (int r = 0; r < REPS; r++) {
        bool up = (r % 2 == 0);
        recordStep(up ? -5.0f : 5.0f, up ? 5.0f : -5.0f, 150, 1000);
        StepRes s = analyzeStep();
        if (s.ok) {
            dl[ok] = s.delayMs;
            ta[ok] = s.tauMs;
            ok++;
            Serial.printf("  rep %d: delay %.1f ms | t63 after motion start %.1f ms | k %.3f\n",
                          r + 1, s.delayMs, s.tauMs, s.gain);
        } else {
            Serial.printf("  rep %d: invalid (no clear motion)\n", r + 1);
        }
    }
    if (ok >= 3) {
        float d = median(dl, ok);
        float t = median(ta, ok);
        d -= SENSOR_DELAY_MS;
        if (d < 0.0f) d = 0.0f;
        resDelay = d * 1e-3f;
        resTau = t * 1e-3f;
        Serial.printf("[STEP] median: pwm_delay %.1f ms, servo_tau %.1f ms\n", d, t);
    } else {
        Serial.println("[STEP] not enough valid repetitions");
    }
    cmdOffset(0.0f);
}

void testLargeStep() {
    Serial.println("[SPEED] 30 deg servo step x4 (about 8 s)");
    constexpr int REPS = 4;
    float pk[REPS];
    int ok = 0;
    for (int r = 0; r < REPS; r++) {
        bool up = (r % 2 == 0);
        recordStep(up ? -15.0f : 15.0f, up ? 15.0f : -15.0f, 100, 700);
        StepRes s = analyzeStep();
        if (s.ok) {
            float k = (!isnan(resK) && fabsf(resK) > 0.2f) ? fabsf(resK) : fabsf(s.gain);
            pk[ok++] = s.peakRate / k;
            Serial.printf("  rep %d: peak platform rate %.0f deg/s -> servo %.0f deg/s\n",
                          r + 1, s.peakRate, s.peakRate / k);
        } else {
            Serial.printf("  rep %d: invalid\n", r + 1);
        }
    }
    if (ok >= 2) {
        resVmax = median(pk, ok);
        Serial.printf("[SPEED] servo_vmax ~ %.0f deg/s\n", resVmax);
        if (resVmax > 900.0f) Serial.println("[SPEED] warning: gyro range may clip (+/-1000 deg/s)");
    } else {
        Serial.println("[SPEED] not enough valid repetitions");
    }
    cmdOffset(0.0f);
}

void printSummary() {
    Serial.println("\n===== RESULT (paste into MATLAB workspace / P0 struct) =====");
    Serial.printf("%% axis: %s\n", axisSel ? "roll" : "pitch");
    if (!isnan(resTau))   Serial.printf("servo_tau  = %.3f;   %% s\n", resTau);       else Serial.println("%% servo_tau  : not measured (run S)");
    if (!isnan(resVmax))  Serial.printf("servo_vmax = %.0f;     %% deg/s\n", resVmax); else Serial.println("%% servo_vmax : not measured (run V)");
    if (!isnan(resDb))    Serial.printf("servo_db   = %.2f;    %% deg\n", resDb);      else Serial.println("%% servo_db   : not measured (run B)");
    if (!isnan(resDelay)) Serial.printf("pwm_delay  = %.3f;   %% s\n", resDelay);     else Serial.println("%% pwm_delay  : not measured (run S)");
    if (!isnan(resK))     Serial.printf("%% platform/servo gain k = %.3f (model assumes 1.0); backlash %.2f deg\n", resK, resHyst);
    Serial.println("=============================================================\n");
}

void dumpRecording() {
    if (rec.n == 0) {
        Serial.println("[ERR] no recording yet (run S or V first)");
        return;
    }
    Serial.println("t_ms,servo_cmd,angle,rate");
    for (int i = 0; i < rec.n; i++) {
        float cmd = (rec.tCmd >= 0.0f && rec.t[i] >= rec.tCmd) ? rec.toOff : rec.fromOff;
        Serial.printf("%.2f,%.2f,%.3f,%.2f\n", rec.t[i], cmd, rec.a[i], rec.r[i]);
    }
}

void printHelp() {
    Serial.println("\n--- Servo identification ---");
    Serial.println("  A 0|1  select axis (0=pitch, 1=roll)");
    Serial.println("  C      re-calibrate gyro (platform still)");
    Serial.println("  G      gain k + backlash (static sweep)");
    Serial.println("  B      servo deadband");
    Serial.println("  S      small steps -> pwm_delay, servo_tau");
    Serial.println("  V      large steps -> servo_vmax");
    Serial.println("  ALL    run G, B, S, V and print the summary");
    Serial.println("  R      print summary");
    Serial.println("  D      dump last step recording as CSV");
    Serial.println("  H      help");
    Serial.println("----------------------------");
}

void centerBoth() {
    srvP.writeMicroseconds(degToUs(PITCH_CENTER));
    srvR.writeMicroseconds(degToUs(ROLL_CENTER));
}

void calibrate() {
    centerBoth();
    Serial.println("[CAL] keep the platform still...");
    delay(800);
    mpu.calcOffsets(true, false);
    nextTickUs = micros() + SAMPLE_US;
    lastTickUs = micros();
    for (int i = 0; i < 100; i++) tick();
    Serial.printf("[CAL] done, angle now %.2f deg\n", gAngle);
}

void processLine(const char *line) {
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    char up[8] = {0};
    int i = 0;
    while (line[i] && !isspace(static_cast<unsigned char>(line[i])) && i < 7) {
        up[i] = static_cast<char>(toupper(static_cast<unsigned char>(line[i])));
        i++;
    }

    if (strcmp(up, "ALL") == 0) {
        testGain(); testDeadband(); testSmallStep(); testLargeStep(); printSummary();
    } else if (strcmp(up, "A") == 0) {
        int a = 0;
        if (sscanf(line + 1, "%d", &a) == 1 && (a == 0 || a == 1)) {
            axisSel = a;
            centerBoth();
            resK = resTau = resVmax = resDb = resDelay = resHyst = NAN;
            Serial.printf("[OK] axis = %s (results cleared)\n", axisSel ? "roll" : "pitch");
            calibrate();
        } else {
            Serial.println("[ERR] Usage: A 0 or A 1");
        }
    } else if (strcmp(up, "C") == 0) calibrate();
    else if (strcmp(up, "G") == 0) testGain();
    else if (strcmp(up, "B") == 0) testDeadband();
    else if (strcmp(up, "S") == 0) testSmallStep();
    else if (strcmp(up, "V") == 0) testLargeStep();
    else if (strcmp(up, "R") == 0) printSummary();
    else if (strcmp(up, "D") == 0) dumpRecording();
    else if (strcmp(up, "H") == 0) printHelp();
    else Serial.println("[ERR] Unknown command. Send H.");
}

char serialBuf[32];
uint8_t serialIdx = 0;

void setup() {
    Serial.begin(115200);
    delay(300);

    ESP32PWM::allocateTimer(0);
    srvP.setPeriodHertz(50);
    srvR.setPeriodHertz(50);
    srvP.attach(PITCH_PIN, PULSE_MIN_US, PULSE_MAX_US);
    srvR.attach(ROLL_PIN, PULSE_MIN_US, PULSE_MAX_US);
    centerBoth();

    Wire.begin(I2C_SDA, I2C_SCL);
    Wire.setClock(400000);
    Wire.setTimeOut(15);

    byte status = mpu.begin(2, 2);       // gyro +/-1000 deg/s, accel +/-8 g
    if (status != 0) {
        Serial.println("[ERROR] MPU-6050 not found. Check wiring.");
        while (true) delay(1000);
    }
    Wire.beginTransmission(0x68);
    Wire.write(0x1A);
    Wire.write(0x01);                    // DLPF 184 Hz gyro (about 2 ms delay)
    Wire.endTransmission(true);

    randomSeed(micros());
    delay(500);
    calibrate();
    printHelp();
}

void loop() {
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
