// main.cpp: اختبار مؤقت لمكتبة Comms (يُستبدل لاحقاً بالـ main الحقيقي)
#include <Arduino.h>
#include "Comms.h"

#ifndef SOLDIER_ID
#error "عرّف SOLDIER_ID بـ platformio.ini:  build_flags = -D SOLDIER_ID=1"
#endif

Comms comms;
unsigned long lastReport = 0;
const unsigned long REPORT_MS = 10000;   // تقرير دوري كل 10 ثواني

const char* alertName(AlertType a) {
    switch (a) {
        case AlertType::NONE:  return "NONE";
        case AlertType::DRONE: return "DRONE";
        default:               return "UNKNOWN";
    }
}

const char* evName(CommsEventType t) {
    switch (t) {
        case CommsEventType::ALERT_STARTED: return "ALERT_STARTED";
        case CommsEventType::ALERT_ENDED:   return "ALERT_ENDED";
        case CommsEventType::PEER_ONLINE:   return "PEER_ONLINE";
        case CommsEventType::PEER_OFFLINE:  return "PEER_OFFLINE";
        default:                            return "?";
    }
}

void printPeers() {
    PeerInfo peers[COMMS_MAX_PEERS];
    uint8_t n = comms.getPeers(peers, COMMS_MAX_PEERS);
    Serial.printf("[PEERS] n=%u linked=%d\n", n, comms.isLinked());
    for (uint8_t i = 0; i < n; i++) {
        Serial.printf("  #%u %s alert=%s mode=%u rssi=%d seen=%lums ago\n",
                      peers[i].id,
                      peers[i].online ? "ONLINE " : "OFFLINE",
                      alertName(peers[i].alert),
                      peers[i].mode,
                      peers[i].rssi,
                      (unsigned long)peers[i].msSinceSeen);
    }
}

void printStats() {
    CommsStats s = comms.getStats();
    Serial.printf("[STATS] tx=%lu txFail=%lu rx=%lu rejected=%lu evDropped=%lu err=%u\n",
                  (unsigned long)s.txPackets, (unsigned long)s.txFailed,
                  (unsigned long)s.rxPackets, (unsigned long)s.rxRejected,
                  (unsigned long)s.eventsDropped, (unsigned)comms.lastError());
}

void printHelp() {
    Serial.println("d=DRONE  c=CLEAR  0..3=mode(A..D)  p=peers  s=stats  h=help");
}

void setup() {
    Serial.begin(115200);
    delay(300);

    CommsConfig cfg;
    cfg.soldierId = SOLDIER_ID;          // باقي الإعدادات افتراضية، وبدون مفتاح (للاختبار فقط)

    if (comms.begin(cfg)) Serial.printf("[OK] Comms ready, I am soldier #%d\n", SOLDIER_ID);
    else                  Serial.printf("[ERR] begin failed, err=%u\n", (unsigned)comms.lastError());
    printHelp();
}

void loop() {
    comms.update();                      // دائماً أول سطر

    // 1) الأحداث الواردة
    CommsEvent ev;
    while (comms.poll(ev)) {
        Serial.printf("[EVENT] %s from #%u alert=%s expired=%d\n",
                      evName(ev.type), ev.senderId, alertName(ev.alert), ev.expired);
    }

    // 2) أوامر الكيبورد من الـ Serial Monitor
    while (Serial.available()) {
        char c = (char)Serial.read();
        switch (c) {
            case 'd': Serial.printf("[TX] setAlert(DRONE) -> %d\n", comms.setAlert(AlertType::DRONE)); break;
            case 'c': Serial.printf("[TX] setAlert(NONE)  -> %d\n", comms.setAlert(AlertType::NONE));  break;
            case '0': case '1': case '2': case '3':
                comms.setMode((uint8_t)(c - '0'));
                Serial.printf("[TX] setMode(%c)\n", c);
                break;
            case 'p': printPeers(); break;
            case 's': printStats(); break;
            case 'h': printHelp();  break;
            default: break;          // تجاهل \r \n والمسافات
        }
    }

    // 3) تقرير دوري
    if (millis() - lastReport >= REPORT_MS) {
        lastReport = millis();
        printPeers();
    }
}