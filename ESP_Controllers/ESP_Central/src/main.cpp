#include <Arduino.h>
#include <ESP32Servo.h>
#include <string.h>
#include <ctype.h>
#include "Tracking.h"

// [INTEGRATION HOOKS - Step 5]
// #include "Stabilizer.h"
// #include "Comms.h"

// ==============================================================================
// Global Objects & FreeRTOS Sync (Dual-Core Architecture)
// ==============================================================================
Tracking tracker;
// Stabilizer stab(26, 25, 21, 22); // [HOOK - Core 1]

constexpr unsigned long TELEMETRY_INTERVAL_MS = 40; // 25 Hz telemetry to Python
unsigned long lastTelemetryMs = 0;
bool telemetryEnabled = true;

// Thread-safe Serial mutex + Core 1 -> Core 0 queue for Comms (ESP-NOW)
SemaphoreHandle_t serialMutex = nullptr;
QueueHandle_t     commsQueue  = nullptr;

struct CommsMsg {
  char payload[64];
};

char    rxBuf[80];
uint8_t rxIdx = 0;

// ==============================================================================
// Thread-Safe Serial Helper
// ==============================================================================
void serialPrintLine(const char* msg) {
  if (serialMutex != nullptr && xSemaphoreTake(serialMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
    Serial.println(msg);
    xSemaphoreGive(serialMutex);
  }
}

// ==============================================================================
// Core 0 Task: Comms / ESP-NOW (Isolated from Real-Time Stepper Loop)
// ==============================================================================
void commsTaskCore0(void* pvParameters) {
  (void)pvParameters;
  CommsMsg msg;

  // [HOOK - Step 5]: comms.begin(...) runs here on Core 0

  for (;;) {
    // Non-blocking check for alerts/commands sent from Core 1
    if (xQueueReceive(commsQueue, &msg, pdMS_TO_TICKS(20)) == pdTRUE) {
      // [HOOK - Step 5]: Forward msg.payload to ESP-NOW Comms module
      char ack[96];
      snprintf(ack, sizeof(ack), "@C,QUEUED,%s", msg.payload);
      serialPrintLine(ack);
    }

    // [HOOK - Step 5]: comms.update() runs here on Core 0
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ==============================================================================
// Command Router (Core 1 — Non-Blocking ASCII Protocol)
// ==============================================================================
void handleTrackingCmd(const char* subCmd) {
  if (strncmp(subCmd, "VEL,", 4) == 0) {
    float panSpd = 0.0f, tiltDeg = 0.0f;
    if (sscanf(subCmd + 4, "%f,%f", &panSpd, &tiltDeg) == 2) {
      tracker.setVelocity(panSpd, tiltDeg);
    }
  } else if (strncmp(subCmd, "POS,", 4) == 0) {
    float panDeg = 0.0f, tiltDeg = 0.0f, spd = TrackCfg::PAN_DEFAULT_POS_SPD;
    int parsed = sscanf(subCmd + 4, "%f,%f,%f", &panDeg, &tiltDeg, &spd);
    if (parsed >= 2) {
      tracker.setPosition(panDeg, tiltDeg, (parsed == 3) ? spd : TrackCfg::PAN_DEFAULT_POS_SPD);
    }
  } else if (strcmp(subCmd, "HOME") == 0) {
    tracker.goHome();
    serialPrintLine("@ACK,T,HOME");
  } else if (strcmp(subCmd, "ZERO") == 0) {
    tracker.zeroHere();
    serialPrintLine("@ACK,T,ZERO");
  } else if (strcmp(subCmd, "STOP") == 0) {
    tracker.stop();
    serialPrintLine("@ACK,T,STOP");
  } else if (strcmp(subCmd, "SLEEP") == 0) {
    tracker.sleep();
    serialPrintLine("@ACK,T,SLEEP");
  } else if (strncmp(subCmd, "TEL,", 4) == 0) {
    telemetryEnabled = (atoi(subCmd + 4) != 0);
    serialPrintLine(telemetryEnabled ? "@ACK,T,TEL,1" : "@ACK,T,TEL,0");
  } else {
    serialPrintLine("@ERR,T,UNKNOWN_CMD");
  }
}

void processSerialLine(char* line) {
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  // Normalize command keywords to uppercase
  for (char* p = line; *p; ++p) {
    *p = static_cast<char>(toupper(static_cast<unsigned char>(*p)));
  }

  if (strcmp(line, "PING") == 0) {
    serialPrintLine("@PONG,FALCON_EYE_ESP32");
    return;
  }

  // Unified prefix routing: T = Tracking | S = Stabilizer | C = Comms
  if (line[0] == 'T' && line[1] == ',') {
    handleTrackingCmd(line + 2);
  } else if (line[0] == 'S' && line[1] == ',') {
    // [HOOK - Step 5]: Route to Stabilizer (e.g., S,EN / S,DIS / S,CAL / S,PARK)
    serialPrintLine("@ACK,S,HOOK_READY");
  } else if (line[0] == 'C' && line[1] == ',') {
    CommsMsg msg;
    strncpy(msg.payload, line + 2, sizeof(msg.payload) - 1);
    msg.payload[sizeof(msg.payload) - 1] = '\0';
    xQueueSend(commsQueue, &msg, 0);
  } else {
    serialPrintLine("@ERR,UNKNOWN_PREFIX");
  }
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
      rxIdx = 0; // Buffer overflow protection
    }
  }
}

void sendTelemetryIfDue() {
  if (!telemetryEnabled) return;
  unsigned long nowMs = millis();
  if (nowMs - lastTelemetryMs < TELEMETRY_INTERVAL_MS) return;
  lastTelemetryMs = nowMs;

  TrackingTelemetry tel = tracker.getTelemetry();
  char buf[64];
  // Format: @T,<panDeg>,<tiltDeg>,<limitFlag>,<busy>,<sleeping>,<coilsOn>
  snprintf(buf, sizeof(buf), "@T,%.2f,%.2f,%d,%d,%d,%d",
           tel.panDeg, tel.tiltDeg, tel.limitFlag,
           tel.busy ? 1 : 0, tel.sleeping ? 1 : 0, tel.coilsOn ? 1 : 0);
  serialPrintLine(buf);
}

// ==============================================================================
// Setup & Core 1 Real-Time Loop
// ==============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  // Reserve PWM timers cleanly for all 3 servos (Pitch=26, Roll=25, Tilt=27)
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);

  serialMutex = xSemaphoreCreateMutex();
  commsQueue  = xQueueCreate(8, sizeof(CommsMsg));

  // Initialize Real-Time Tracking on Core 1
  tracker.begin();
  // stab.begin(200.0f); // [HOOK - Step 5]

  // Launch isolated Comms task on Core 0
  xTaskCreatePinnedToCore(
    commsTaskCore0,
    "CommsCore0",
    4096,
    nullptr,
    1,
    nullptr,
    0 // Pin strictly to Core 0
  );

  serialPrintLine("@READY,FALCON_EYE_ESP32_DUALCORE");
}

void loop() {
  // Core 1: Strictly Real-Time (Zero delays, zero Wi-Fi/ESP-NOW blocking)
  readSerialNonBlocking();
  tracker.update();
  // stab.update(); // [HOOK - Step 5]
  sendTelemetryIfDue();
}