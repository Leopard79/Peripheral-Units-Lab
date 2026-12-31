// servo_identify_main.cpp (Python-controlled + Auto CSV streaming)
// Open-loop identification of the FIXED platform parameters:
//   servo_tau, servo_vmax, servo_db, pwm_delay, k, backlash
// Controlled from PC via run_servo_identify.py (115200 baud, Newline).

#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <MPU6050_light.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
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
constexpr float    US_PER_DEG      = (PULSE_MAX_US - PULSE_MIN_US) / 180.0f;
constexpr uint32_t SAMPLE_US       = 2000;     // 500 Hz sampling
constexpr float    ALPHA           = 0.995f;   // complementary filter (500 Hz)
constexpr float    SENSOR_DELAY_MS = 2.0f;     // MPU DLPF 184 Hz gyro delay
constexpr int      MAXS            = 800;      // samples per recording (1.6 s)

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

struct Stat    { float mean; float sd; };
struct StepRes { bool ok; float delayMs; float tauMs; float peakRate; float gain; };

// results
float resK = NAN, resTau = NAN, resVmax = NAN, resDb = NAN, resDelay = NAN, resHyst = NAN;

// ---------------------------------------------------------------- helpers
const char* axisName() { return axisSel ? "roll" : "pitch"; }
float centerOf()       { return axisSel ? ROLL_CENTER : PITCH_CENTER; }

int degToUs(float deg) {
    return static_cast<int>(lroundf(PULSE_MIN_US + deg * US_PER_DEG));
}

void setUs(int us) {
    if (axisSel) srvR.writeMicroseconds(us);
    else         srvP.writeMicroseconds(us);
}

int cmdOffset(float off) {
    float lo = axisSel ? ROLL_MIN : PITCH_MIN;
    float hi = axisSel ? ROLL_MAX : PITCH_MAX;
    float deg = constrain(centerOf() + off, lo, hi);
    int us = degToUs(deg);
    setUs(us);
    return us;
}

void resetTiming() {
    lastTickUs = micros();
    nextTickUs = lastTickUs + SAMPLE_US;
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
    if (static_cast<int32_t>(now - nextTickUs) > 0) nextTickUs = now + SAMPLE_US;
    readSensor(dt);
}

Stat settleMeasure(uint32_t holdMs, uint32_t avgMs) {
    resetTiming();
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

void printFloatOrEmpty(float v, int decimals) {
    if (!isnan(v)) Serial.print(v, decimals);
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
    uint32_t tCmdAbs = t0 + preMs * 1000UL + static_cast<uint32_t>(random(0, 20000));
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

void streamRecRows(int repNum) {
    for (int i = 0; i < rec.n; i++) {
        float cmd = (rec.tCmd >= 0.0f && rec.t[i] >= rec.tCmd) ? rec.toOff : rec.fromOff;
        Serial.printf("%d,%.2f,%.2f,%.1f,%.1f,%.1f,%.3f,%.2f\n",
                      repNum, rec.t[i], rec.tCmd, rec.fromOff, rec.toOff,
                      cmd, rec.a[i], rec.r[i]);
    }
    Serial.flush();
}

// ---------------------------------------------------------------- tests
void testGain() {
    Serial.printf("@LOG [GAIN] (%s) static sweep -20..+20 and back (~14 s)\n", axisName());
    const float offs[9] = {-20, -10, 0, 10, 20, 10, 0, -10, -20};
    float m[9];

    Serial.printf("@CSV_START gain %s\n", axisName());
    Serial.println("step_idx,servo_offset_deg,servo_us,platform_angle_deg,platform_sd_deg");
    for (int i = 0; i < 9; i++) {
        int us = cmdOffset(offs[i]);
        Stat s = settleMeasure(1000, 400);
        m[i] = s.mean;
        Serial.printf("%d,%.1f,%d,%.3f,%.4f\n", i + 1, offs[i], us, s.mean, s.sd);
        Serial.printf("@LOG   servo %+6.1f deg -> platform %+7.3f deg (sd %.3f)\n", offs[i], m[i], s.sd);
    }
    Serial.println("@CSV_END");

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
    Serial.printf("@LOG [GAIN] k = %.3f | max nonlinearity = %.2f deg | backlash = %.2f deg\n",
                  resK, maxRes, hyst);
    cmdOffset(0.0f);
}

void testDeadband() {
    Serial.printf("@LOG [DEADBAND] (%s) 2 us increments up to 50 us (~14 s)\n", axisName());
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
    Serial.printf("@CSV_START deadband %s\n", axisName());
    Serial.println("step_idx,delta_us,servo_us,delta_deg,platform_angle_deg,delta_angle_deg,baseline_angle_deg,noise_thr_deg");
    for (int i = 1; i <= STEPS; i++) {
        int dus = i * STEP_US;
        int us  = centerUs + dus;
        setUs(us);
        a[i] = settleMeasure(400, 200).mean;
        float ddeg = static_cast<float>(dus) / US_PER_DEG;
        Serial.printf("%d,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f\n",
                      i, dus, us, ddeg, a[i], a[i] - a0, a0, thr);
        if (i % 5 == 0) {
            Serial.printf("@LOG   +%2d us (%.2f deg) -> delta_angle = %+.3f deg\n", dus, ddeg, a[i] - a0);
        }
    }
    Serial.println("@CSV_END");

    int first = -1;
    for (int i = 1; i <= STEPS; i++) {
        bool cur = fabsf(a[i] - a0) > thr;
        bool nxt = (i == STEPS) ? true : (fabsf(a[i + 1] - a0) > thr);
        if (cur && nxt) { first = i; break; }
    }
    Serial.printf("@LOG [DEADBAND] noise threshold = %.3f deg (platform)\n", thr);
    if (first < 0) {
        Serial.println("@LOG [DEADBAND] no clear motion up to 50 us: servo_db >= 4.7 deg or stuck");
        resDb = NAN;
    } else {
        float us = static_cast<float>(first * STEP_US);
        resDb = us / US_PER_DEG;
        Serial.printf("@LOG [DEADBAND] first motion at +%d us (%.2f servo deg)\n", first * STEP_US, resDb);
    }
    setUs(centerUs);
    settleMeasure(500, 100);
}

void testSmallStep() {
    Serial.printf("@LOG [STEP] (%s) 10 deg servo step x6, streaming CSV (~25 s)\n", axisName());
    constexpr int REPS = 6;
    float dl[REPS], ta[REPS];
    int ok = 0;

    Serial.printf("@CSV_START small_step %s\n", axisName());
    Serial.println("rep,t_ms,t_cmd_ms,from_deg,to_deg,servo_cmd_deg,angle_deg,rate_deg_s");

    for (int r = 0; r < REPS; r++) {
        bool up = (r % 2 == 0);
        recordStep(up ? -5.0f : 5.0f, up ? 5.0f : -5.0f, 150, 1000);
        StepRes s = analyzeStep();
        streamRecRows(r + 1);
        if (s.ok) {
            dl[ok] = s.delayMs;
            ta[ok] = s.tauMs;
            ok++;
            Serial.printf("@LOG   rep %d/%d: delay %.1f ms | t63 %.1f ms | k %.3f\n",
                          r + 1, REPS, s.delayMs, s.tauMs, s.gain);
        } else {
            Serial.printf("@LOG   rep %d/%d: invalid (no clear motion)\n", r + 1, REPS);
        }
    }
    Serial.println("@CSV_END");

    if (ok >= 3) {
        float d = median(dl, ok);
        float t = median(ta, ok);
        d -= SENSOR_DELAY_MS;
        if (d < 0.0f) d = 0.0f;
        resDelay = d * 1e-3f;
        resTau = t * 1e-3f;
        Serial.printf("@LOG [STEP] median: pwm_delay = %.1f ms, servo_tau = %.1f ms\n", d, t);
    } else {
        Serial.println("@LOG [STEP] not enough valid repetitions");
    }
    cmdOffset(0.0f);
}

void testLargeStep() {
    Serial.printf("@LOG [SPEED] (%s) 30 deg servo step x4, streaming CSV (~13 s)\n", axisName());
    constexpr int REPS = 4;
    float pk[REPS];
    int ok = 0;

    Serial.printf("@CSV_START large_step %s\n", axisName());
    Serial.println("rep,t_ms,t_cmd_ms,from_deg,to_deg,servo_cmd_deg,angle_deg,rate_deg_s");

    for (int r = 0; r < REPS; r++) {
        bool up = (r % 2 == 0);
        recordStep(up ? -15.0f : 15.0f, up ? 15.0f : -15.0f, 100, 700);
        StepRes s = analyzeStep();
        streamRecRows(r + 1);
        if (s.ok) {
            float k = (!isnan(resK) && fabsf(resK) > 0.2f) ? fabsf(resK) : fabsf(s.gain);
            pk[ok++] = s.peakRate / k;
            Serial.printf("@LOG   rep %d/%d: peak platform %.0f deg/s -> servo %.0f deg/s\n",
                          r + 1, REPS, s.peakRate, s.peakRate / k);
        } else {
            Serial.printf("@LOG   rep %d/%d: invalid\n", r + 1, REPS);
        }
    }
    Serial.println("@CSV_END");

    if (ok >= 2) {
        resVmax = median(pk, ok);
        Serial.printf("@LOG [SPEED] servo_vmax ~ %.0f deg/s\n", resVmax);
        if (resVmax > 900.0f) Serial.println("@LOG [SPEED] warning: gyro range may clip (+/-1000 deg/s)");
    } else {
        Serial.println("@LOG [SPEED] not enough valid repetitions");
    }
    cmdOffset(0.0f);
}

void printSummary() {
    // 1) Structured CSV summary
    Serial.printf("@CSV_START summary %s\n", axisName());
    Serial.println("axis,servo_tau_s,servo_vmax_deg_s,servo_db_deg,pwm_delay_s,gain_k,backlash_deg");
    Serial.print(axisName());        Serial.print(',');
    printFloatOrEmpty(resTau, 4);    Serial.print(',');
    printFloatOrEmpty(resVmax, 1);   Serial.print(',');
    printFloatOrEmpty(resDb, 3);     Serial.print(',');
    printFloatOrEmpty(resDelay, 4);  Serial.print(',');
    printFloatOrEmpty(resK, 4);      Serial.print(',');
    printFloatOrEmpty(resHyst, 3);   Serial.println();
    Serial.println("@CSV_END");

    // 2) MATLAB-ready snippet
    Serial.printf("@SUMMARY_START %s\n", axisName());
    Serial.printf("%% axis: %s\n", axisName());
    if (!isnan(resTau))   Serial.printf("servo_tau  = %.3f;   %% s\n", resTau);       else Serial.println("% servo_tau  : not measured (run S)");
    if (!isnan(resVmax))  Serial.printf("servo_vmax = %.0f;     %% deg/s\n", resVmax); else Serial.println("% servo_vmax : not measured (run V)");
    if (!isnan(resDb))    Serial.printf("servo_db   = %.2f;    %% deg\n", resDb);      else Serial.println("% servo_db   : not measured (run B)");
    if (!isnan(resDelay)) Serial.printf("pwm_delay  = %.3f;   %% s\n", resDelay);     else Serial.println("% pwm_delay  : not measured (run S)");
    if (!isnan(resK))     Serial.printf("%% platform/servo gain k = %.3f (model assumes 1.0); backlash = %.2f deg\n", resK, resHyst);
    Serial.println("@SUMMARY_END");
}

void dumpLastRecording() {
    if (rec.n == 0) {
        Serial.println("@ERR no recording yet (run S or V first)");
        return;
    }
    Serial.printf("@CSV_START last_step %s\n", axisName());
    Serial.println("rep,t_ms,t_cmd_ms,from_deg,to_deg,servo_cmd_deg,angle_deg,rate_deg_s");
    streamRecRows(1);
    Serial.println("@CSV_END");
}

void centerBoth() {
    srvP.writeMicroseconds(degToUs(PITCH_CENTER));
    srvR.writeMicroseconds(degToUs(ROLL_CENTER));
}

void calibrate() {
    centerBoth();
    Serial.printf("@LOG [CAL] (%s) keep the platform completely still...\n", axisName());
    delay(800);
    mpu.calcOffsets(true, false);
    resetTiming();
    for (int i = 0; i < 100; i++) tick();
    Serial.printf("@LOG [CAL] done, angle now %.2f deg\n", gAngle);
}

void processLine(const char *line) {
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    char up[12] = {0};
    int i = 0;
    while (line[i] && !isspace(static_cast<unsigned char>(line[i])) && i < 11) {
        up[i] = static_cast<char>(toupper(static_cast<unsigned char>(line[i])));
        i++;
    }

    if (strcmp(up, "PING") == 0) {
        Serial.printf("@PONG %s\n", axisName());
        return;
    } else if (strcmp(up, "ALL") == 0) {
        testGain();
        testDeadband();
        testSmallStep();
        testLargeStep();
        printSummary();
        Serial.println("@DONE ALL");
    } else if (strcmp(up, "A") == 0) {
        int a = 0;
        if (sscanf(line + i, "%d", &a) == 1 && (a == 0 || a == 1)) {
            axisSel = a;
            centerBoth();
            resK = resTau = resVmax = resDb = resDelay = resHyst = NAN;
            Serial.printf("@LOG [OK] axis = %s (results cleared)\n", axisName());
            calibrate();
            Serial.printf("@DONE A %d\n", axisSel);
        } else {
            Serial.println("@ERR Usage: A 0 or A 1");
        }
    } else if (strcmp(up, "M") == 0) {
        float off = 0.0f;
        if (sscanf(line + i, "%f", &off) == 1) {
            int us = cmdOffset(off);
            Stat s = settleMeasure(600, 200);
            Serial.printf("@LOG [MOVE] (%s) offset=%+.1f deg (%d us) -> platform=%+.2f deg\n",
                          axisName(), off, us, s.mean);
            Serial.println("@DONE M");
        } else {
            Serial.println("@ERR Usage: M <offset_deg>");
        }
    } else if (strcmp(up, "X") == 0) {
        centerBoth();
        Serial.println("@LOG [CENTER] both servos centered");
        Serial.println("@DONE X");
    } else if (strcmp(up, "C") == 0) {
        calibrate();
        Serial.println("@DONE C");
    } else if (strcmp(up, "G") == 0) {
        testGain();
        Serial.println("@DONE G");
    } else if (strcmp(up, "B") == 0) {
        testDeadband();
        Serial.println("@DONE B");
    } else if (strcmp(up, "S") == 0) {
        testSmallStep();
        Serial.println("@DONE S");
    } else if (strcmp(up, "V") == 0) {
        testLargeStep();
        Serial.println("@DONE V");
    } else if (strcmp(up, "R") == 0) {
        printSummary();
        Serial.println("@DONE R");
    } else if (strcmp(up, "D") == 0) {
        dumpLastRecording();
        Serial.println("@DONE D");
    } else {
        Serial.printf("@ERR Unknown command: %s\n", up);
    }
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
        Serial.println("@ERR MPU-6050 not found. Check wiring.");
        while (true) delay(1000);
    }
    Wire.beginTransmission(0x68);
    Wire.write(0x1A);
    Wire.write(0x01);                    // DLPF 184 Hz gyro (~2 ms delay)
    Wire.endTransmission(true);

    randomSeed(micros());
    delay(500);
    calibrate();
    Serial.println("@READY");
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