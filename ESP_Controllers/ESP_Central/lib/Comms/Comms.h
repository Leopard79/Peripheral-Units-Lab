// lib/RadioComm/Comms.h  ← العقد v1
// القاعدة: تُضاف أشياء، ولا يُغيَّر أو يُحذف شي قائم بدون موافقة الطرفين.
#pragma once
#include <Arduino.h>

#define COMMS_API_VERSION 1
#define COMMS_MAX_PEERS   10          // أقصى عدد جنود نتتبعهم

// ───────── أنواع ─────────
enum class AlertType : uint8_t {
    NONE  = 0,                        // لا خطر
    DRONE = 1,                        // درون مؤكد (النمط A)
    // أنواع جديدة تُضاف هنا فقط (مثلاً SOS = 2)، والقيم القائمة لا تتغيّر
};

enum class CommsEventType : uint8_t {
    ALERT_STARTED,                    // جندي بدأ خطراً جديداً
    ALERT_ENDED,                      // انتهى خطر جندي
    PEER_ONLINE,                      // جندي ظهر على الشبكة
    PEER_OFFLINE                      // جندي اختفى (انقطعت نبضاته)
};

enum class CommsError : uint8_t {
    OK = 0, NOT_INIT, BAD_CONFIG, RADIO_FAIL, EVENT_OVERFLOW
};

// ───────── بنى البيانات ─────────
struct CommsConfig {
    uint8_t        soldierId;                  // رقم هذا الجندي، فريد (1..250)
    uint8_t        channel       = 1;          // قناة Wi-Fi لـ ESP-NOW (نفسها عند الجميع)
    uint16_t       heartbeatMs   = 1000;       // دورة إعلان الحالة
    uint16_t       peerTimeoutMs = 4000;       // بدون حزمة صالحة بعدها نعتبر الجندي مفصولاً
    uint8_t        alertRepeats  = 3;          // عدد الإعلانات الفورية عند تغيّر الحالة
    uint16_t       repeatGapMs   = 30;         // الفاصل بين التكرارات
    const uint8_t* key           = nullptr;    // 16 بايت للتوثيق، nullptr = بدون (تطوير فقط)
};

struct CommsEvent {
    CommsEventType type;
    uint8_t        senderId;
    AlertType      alert;      // نوع الخطر المعني (NONE في أحداث PEER_*)
    bool           expired;    // ALERT_ENDED فقط: true = انتهى لانقطاع الجندي، false = أعلن هو ذلك
    uint16_t       param;      // محجوز للمستقبل (0 حالياً)
};

struct PeerInfo {
    uint8_t   id;
    bool      online;
    AlertType alert;           // حالته الحالية
    uint8_t   mode;            // نمطه (0=A, 1=B, 2=C, 3=D)
    int8_t    rssi;            // dBm، 0 إذا غير معروف
    uint32_t  msSinceSeen;
};

struct CommsStats {            // الحقول تُضاف بالنهاية فقط
    uint32_t txPackets;
    uint32_t txFailed;
    uint32_t rxPackets;
    uint32_t rxRejected;       // توثيق فاشل / إصدار مختلف / replay
    uint32_t eventsDropped;    // أحداث ضاعت لأن الـ main ما سحبها
};

// ───────── الواجهة ─────────
class Comms {
public:
    // دورة الحياة
    bool begin(const CommsConfig& cfg);
    void update();

    // حالتي: ما أعلنه للفرقة
    bool setAlert(AlertType type, uint16_t param = 0);
    void setMode(uint8_t mode);

    // ما يصلني
    bool    poll(CommsEvent& ev);
    bool    isLinked() const;
    uint8_t getPeers(PeerInfo* out, uint8_t maxCount) const;

    // تشخيص
    CommsError lastError() const;
    CommsStats getStats() const;
};
