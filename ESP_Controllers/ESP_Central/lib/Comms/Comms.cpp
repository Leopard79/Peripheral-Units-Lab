// lib/RadioComm/Comms.cpp
// تنفيذ العقد Comms.h v1  —  مشروع «عين الصقر»
//
// قرارات التنفيذ (مسجّلة حسب طلب قائد الفريق):
//  1) بث عام FF:FF:FF:FF:FF:FF بدون عناوين MAC محددة.
//  2) توثيق: HMAC-SHA256 (mbedtls) مقتطع لـ 8 بايت، يغطي الحزمة كلها عدا الـ tag.
//  3) كل الحالة داخل هذا الملف (State واحد)، فلا يوجد أي عضو private في Comms.h
//     ويبقى الـ header مطابقاً للعقد حرفياً. (راديو واحد = نسخة واحدة فعلياً)
//  4) الـ callback فقط ينسخ الحزمة الخام لطابور FreeRTOS، و update() يعالج.
//  5) لا نسجّل send callback: البث لا يوجد فيه ACK، ونحسب txFailed من قيمة
//     إرجاع esp_now_send. وهذا يتجنب اختلاف توقيع الـ send callback بين نسخ الـ core.
//  6) وضع توفير الطاقة: WIFI_PS_NONE حتى لا تضيع حزم.
//  7) RSSI: متاح على core 3.x فقط (info->rx_ctrl->rssi)، وعلى core 2.x يرجع 0.

#include "Comms.h"

#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <esp_system.h>
#if __has_include(<esp_random.h>)
#include <esp_random.h>
#endif
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <mbedtls/md.h>
#include <string.h>
#include <stddef.h>

#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

#ifdef COMMS_DEBUG
#define COMMS_LOG(...) Serial.printf(__VA_ARGS__)
#else
#define COMMS_LOG(...) ((void)0)
#endif

namespace {

// ───────── ثوابت ─────────
constexpr uint8_t WIRE_VERSION      = 1;    // يُرفع عند تغيير صيغة الحزمة
constexpr uint8_t KEY_LEN           = 16;
constexpr uint8_t TAG_LEN           = 8;
constexpr uint8_t EVENT_CAP         = 32;   // سعة طابور الأحداث (>= 16)
constexpr uint8_t RX_QUEUE_LEN      = 16;   // طابور الحزم الخام
constexpr uint8_t RX_BUF_LEN        = 32;   // أكبر حزمة نخزنها (الهدف <= 32)
constexpr uint8_t RX_MAX_PER_UPDATE = 4;    // سقف المعالجة بكل update() لضمان < 1ms
constexpr uint8_t MAX_SOLDIER_ID    = 250;

const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ───────── صيغة الحزمة (خاصة بالمكتبة) = 22 بايت ─────────
typedef struct __attribute__((packed)) {
    uint8_t  ver;
    uint8_t  senderId;
    uint32_t session;     // عشوائي عند الإقلاع
    uint32_t counter;     // يزيد مع كل حزمة مرسلة
    uint8_t  mode;
    uint8_t  alert;
    uint16_t param;
    uint8_t  tag[TAG_LEN];
} WirePacket;

static_assert(sizeof(WirePacket) == 22, "WirePacket must be 22 bytes");
static_assert(sizeof(WirePacket) <= RX_BUF_LEN, "WirePacket exceeds RX buffer");

constexpr size_t TAG_COVERS = offsetof(WirePacket, tag);   // كل ما قبل الـ tag

struct RxItem {
    uint8_t len;
    int8_t  rssi;
    uint8_t data[RX_BUF_LEN];
};

struct Peer {
    bool      used;
    bool      online;
    bool      haveSession;
    uint8_t   id;
    uint8_t   mode;
    AlertType alert;
    uint16_t  param;
    int8_t    rssi;
    uint32_t  session;
    uint32_t  lastCounter;
    uint32_t  lastSeenMs;
};

struct State {
    bool inited    = false;
    bool beginTried = false;

    CommsConfig cfg;
    uint8_t     key[KEY_LEN];
    bool        hasKey = false;

    QueueHandle_t rxQ = nullptr;

    // حالتي
    uint32_t  session = 0;
    uint32_t  counter = 0;
    uint8_t   myMode  = 0;
    AlertType myAlert = AlertType::NONE;
    uint16_t  myParam = 0;

    // الجدولة
    uint8_t  pendingRepeats = 0;
    uint32_t repeatDue = 0;
    uint32_t hbDue     = 0;

    // الجنود
    Peer peers[COMMS_MAX_PEERS];

    // طابور الأحداث (حلقي)
    CommsEvent evq[EVENT_CAP];
    uint8_t    evHead  = 0;
    uint8_t    evCount = 0;

    CommsStats stats;
    CommsError err = CommsError::NOT_INIT;

    // يُزاد من callback الراديو فقط (خيط الواي فاي)
    volatile uint32_t rxQueueDrops = 0;
};

State S;

// ───────── أدوات صغيرة ─────────
inline bool timeReached(uint32_t now, uint32_t due) {
    return (int32_t)(now - due) >= 0;      // آمن عند التفاف millis()
}

// يرجع true إذا المكتبة غير مهيأة (ويضبط NOT_INIT إذا لم يُستدعَ begin أصلاً)
bool notInit() {
    if (S.inited) return false;
    if (!S.beginTried) S.err = CommsError::NOT_INIT;
    return true;
}

uint32_t nextHeartbeatInterval() {
    const uint32_t hb   = S.cfg.heartbeatMs;
    const uint32_t span = hb / 10;                       // ±10%
    if (span == 0) return hb;
    return hb - span + (esp_random() % (2 * span + 1));
}

// ───────── التوثيق ─────────
bool computeTag(const WirePacket& p, uint8_t* out8) {
    uint8_t full[32];
    const mbedtls_md_info_t* info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    if (!info) return false;
    if (mbedtls_md_hmac(info, S.key, KEY_LEN,
                        reinterpret_cast<const uint8_t*>(&p), TAG_COVERS, full) != 0) {
        return false;
    }
    memcpy(out8, full, TAG_LEN);
    return true;
}

bool verifyTag(const WirePacket& p) {
    uint8_t expect[TAG_LEN];
    if (!computeTag(p, expect)) return false;
    uint8_t diff = 0;                                    // مقارنة بزمن ثابت
    for (uint8_t i = 0; i < TAG_LEN; i++) diff |= (uint8_t)(expect[i] ^ p.tag[i]);
    return diff == 0;
}

// ───────── طابور الأحداث ─────────
void pushEvent(CommsEventType type, uint8_t id, AlertType alert, bool expired, uint16_t param) {
    if (S.evCount == EVENT_CAP) {                        // امتلأ: احذف الأقدم
        S.evHead = (uint8_t)((S.evHead + 1) % EVENT_CAP);
        S.evCount--;
        S.stats.eventsDropped++;
        S.err = CommsError::EVENT_OVERFLOW;
    }
    CommsEvent& e = S.evq[(S.evHead + S.evCount) % EVENT_CAP];
    e.type     = type;
    e.senderId = id;
    e.alert    = alert;
    e.expired  = expired;
    e.param    = param;
    S.evCount++;
}

// ───────── جدول الجنود ─────────
Peer* findPeer(uint8_t id) {
    for (uint8_t i = 0; i < COMMS_MAX_PEERS; i++) {
        if (S.peers[i].used && S.peers[i].id == id) return &S.peers[i];
    }
    return nullptr;
}

// خانة فارغة، وإلا نستبدل أقدم جندي مفصول. nullptr إذا الجدول ممتلئ بجنود متصلين.
Peer* allocPeer(uint8_t id, uint32_t now) {
    Peer* slot = nullptr;
    for (uint8_t i = 0; i < COMMS_MAX_PEERS; i++) {
        if (!S.peers[i].used) { slot = &S.peers[i]; break; }
    }
    if (!slot) {
        uint32_t oldest = 0;
        for (uint8_t i = 0; i < COMMS_MAX_PEERS; i++) {
            if (S.peers[i].online) continue;
            const uint32_t age = now - S.peers[i].lastSeenMs;
            if (!slot || age > oldest) { slot = &S.peers[i]; oldest = age; }
        }
    }
    if (!slot) return nullptr;
    memset(slot, 0, sizeof(Peer));
    slot->used  = true;
    slot->id    = id;
    slot->alert = AlertType::NONE;
    return slot;
}

// ───────── الإرسال ─────────
void sendPacket() {
    WirePacket p;
    p.ver      = WIRE_VERSION;
    p.senderId = S.cfg.soldierId;
    p.session  = S.session;
    p.counter  = ++S.counter;
    p.mode     = S.myMode;
    p.alert    = (uint8_t)S.myAlert;
    p.param    = S.myParam;
    memset(p.tag, 0, TAG_LEN);

    if (S.hasKey && !computeTag(p, p.tag)) {
        S.stats.txFailed++;
        S.err = CommsError::RADIO_FAIL;
        return;
    }
    if (esp_now_send(BCAST, reinterpret_cast<const uint8_t*>(&p), sizeof(p)) == ESP_OK) {
        S.stats.txPackets++;
    } else {
        S.stats.txFailed++;
        S.err = CommsError::RADIO_FAIL;
    }
}

// ───────── الاستقبال ─────────
void rejectPacket() { S.stats.rxRejected++; }

void processRx(const RxItem& it, uint32_t now) {
    S.stats.rxPackets++;

    if (it.len != sizeof(WirePacket)) { rejectPacket(); return; }
    WirePacket p;
    memcpy(&p, it.data, sizeof(p));

    if (p.ver != WIRE_VERSION)                         { rejectPacket(); return; }
    if (S.hasKey && !verifyTag(p))                     { rejectPacket(); return; }
    if (p.senderId == 0 || p.senderId > MAX_SOLDIER_ID) { rejectPacket(); return; }
    if (p.senderId == S.cfg.soldierId)                 { return; }   // حزمتي أنا: تُتجاهل

    Peer* peer = findPeer(p.senderId);

    // ضد الـ replay: بنفس الجلسة لازم العدّاد يزيد. جلسة جديدة (ريستارت) تُقبل.
    if (peer && peer->haveSession && peer->session == p.session &&
        p.counter <= peer->lastCounter) {
        rejectPacket();
        return;
    }
    if (!peer) {
        peer = allocPeer(p.senderId, now);
        if (!peer) { rejectPacket(); return; }         // الجدول ممتلئ بجنود متصلين
    }

    peer->haveSession = true;
    peer->session     = p.session;
    peer->lastCounter = p.counter;
    peer->lastSeenMs  = now;
    peer->rssi        = it.rssi;
    peer->mode        = p.mode;

    if (!peer->online) {
        peer->online = true;
        pushEvent(CommsEventType::PEER_ONLINE, peer->id, AlertType::NONE, false, 0);
    }

    const AlertType newAlert = static_cast<AlertType>(p.alert);   // غير المعروف يُمرَّر كما هو
    if (newAlert != peer->alert) {
        if (peer->alert != AlertType::NONE) {
            pushEvent(CommsEventType::ALERT_ENDED, peer->id, peer->alert, false, peer->param);
        }
        if (newAlert != AlertType::NONE) {
            pushEvent(CommsEventType::ALERT_STARTED, peer->id, newAlert, false, p.param);
        }
        peer->alert = newAlert;
    }
    peer->param = p.param;
}

void checkTimeouts(uint32_t now) {
    for (uint8_t i = 0; i < COMMS_MAX_PEERS; i++) {
        Peer& pr = S.peers[i];
        if (!pr.used || !pr.online) continue;
        if ((uint32_t)(now - pr.lastSeenMs) < S.cfg.peerTimeoutMs) continue;

        if (pr.alert != AlertType::NONE) {                              // أولاً: انتهاء الخطر
            pushEvent(CommsEventType::ALERT_ENDED, pr.id, pr.alert, true, pr.param);
            pr.alert = AlertType::NONE;
        }
        pushEvent(CommsEventType::PEER_OFFLINE, pr.id, AlertType::NONE, false, 0);
        pr.online = false;
        pr.rssi   = 0;
    }
}

// ───────── callback الراديو: نسخ فقط، بدون أي معالجة ─────────
void handleRaw(const uint8_t* data, int len, int8_t rssi) {
#ifdef COMMS_TEST_DROP_PERCENT
    if ((esp_random() % 100u) < (uint32_t)COMMS_TEST_DROP_PERCENT) return;   // محاكاة ضياع
#endif
    if (!S.rxQ || !data || len <= 0) return;

    RxItem it;
    it.len  = (len > 255) ? 255 : (uint8_t)len;
    it.rssi = rssi;
    const size_t n = ((size_t)len > RX_BUF_LEN) ? RX_BUF_LEN : (size_t)len;
    memcpy(it.data, data, n);

    if (xQueueSend(S.rxQ, &it, 0) != pdTRUE) S.rxQueueDrops++;
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    const int8_t rssi = (info && info->rx_ctrl) ? (int8_t)info->rx_ctrl->rssi : 0;
    handleRaw(data, len, rssi);
}
#else
void onRecv(const uint8_t* /*mac*/, const uint8_t* data, int len) {
    handleRaw(data, len, 0);                 // RSSI غير متاح على core 2.x
}
#endif

// تنظيف عند فشل begin()
bool failRadio(bool nowInitDone) {
    if (nowInitDone) esp_now_deinit();
    if (S.rxQ) { vQueueDelete(S.rxQ); S.rxQ = nullptr; }
    S.err = CommsError::RADIO_FAIL;
    return false;
}

}  // namespace

// ═════════════════════════════════════════════════════════════
//                       الواجهة العامة
// ═════════════════════════════════════════════════════════════

bool Comms::begin(const CommsConfig& cfg) {
    if (S.inited) return true;                 // مرتين: بدون إعادة تهيئة
    S.beginTried = true;

    if (cfg.soldierId == 0 || cfg.soldierId > MAX_SOLDIER_ID ||
        cfg.channel < 1 || cfg.channel > 14 ||
        cfg.heartbeatMs == 0 || cfg.peerTimeoutMs == 0) {
        S.err = CommsError::BAD_CONFIG;
        COMMS_LOG("[Comms] BAD_CONFIG\n");
        return false;
    }

    // تصفير الحالة
    memset(S.peers, 0, sizeof(S.peers));
    memset(S.evq, 0, sizeof(S.evq));
    memset(&S.stats, 0, sizeof(S.stats));
    S.evHead = 0;  S.evCount = 0;
    S.rxQueueDrops = 0;
    S.counter = 0;
    S.myMode = 0;  S.myAlert = AlertType::NONE;  S.myParam = 0;
    S.pendingRepeats = 0;

    S.cfg = cfg;
    S.hasKey = (cfg.key != nullptr);
    if (S.hasKey) memcpy(S.key, cfg.key, KEY_LEN);
    S.cfg.key = nullptr;                       // لا نحتفظ بمؤشر خارجي

    // الراديو
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    esp_wifi_set_ps(WIFI_PS_NONE);
    if (esp_wifi_set_channel(S.cfg.channel, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
        COMMS_LOG("[Comms] set_channel failed\n");
        return failRadio(false);
    }

    S.rxQ = xQueueCreate(RX_QUEUE_LEN, sizeof(RxItem));
    if (!S.rxQ) return failRadio(false);

    if (esp_now_init() != ESP_OK) {
        COMMS_LOG("[Comms] esp_now_init failed\n");
        return failRadio(false);
    }

    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, BCAST, 6);
    peer.channel = 0;                          // القناة الحالية
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = false;                      // التوثيق على مستوى التطبيق
    if (esp_now_add_peer(&peer) != ESP_OK) return failRadio(true);

    if (esp_now_register_recv_cb(onRecv) != ESP_OK) return failRadio(true);

    // الجلسة العشوائية بعد تشغيل الواي فاي (مصدر عشوائية حقيقي)
    S.session = esp_random();
    S.hbDue   = millis() + (esp_random() % ((uint32_t)S.cfg.heartbeatMs / 10 + 1));

    S.inited = true;
    S.err    = CommsError::OK;
    return true;
}

void Comms::update() {
    if (notInit()) return;
    const uint32_t now = millis();

    // 1) الحزم الواردة (بسقف لضمان زمن محدود)
    RxItem it;
    for (uint8_t n = 0; n < RX_MAX_PER_UPDATE; n++) {
        if (xQueueReceive(S.rxQ, &it, 0) != pdTRUE) break;
        processRx(it, now);
    }

    // 2) انقطاع الجنود
    checkTimeouts(now);

    // 3) إرسال: حزمة واحدة كحد أقصى بكل استدعاء (التكرارات لها أولوية)
    if (S.pendingRepeats > 0 && timeReached(now, S.repeatDue)) {
        sendPacket();
        S.pendingRepeats--;
        S.repeatDue = now + S.cfg.repeatGapMs;
    } else if (timeReached(now, S.hbDue)) {
        sendPacket();
        S.hbDue = now + nextHeartbeatInterval();
    }
}

bool Comms::setAlert(AlertType type, uint16_t param) {
    if (notInit()) return false;
    if (type == S.myAlert) return true;        // idempotent

    S.myAlert = type;
    S.myParam = param;
    S.pendingRepeats = S.cfg.alertRepeats;     // أول تكرار فوراً بأول update()
    S.repeatDue = millis();
    return true;
}

void Comms::setMode(uint8_t mode) {
    if (notInit()) return;
    S.myMode = mode;                           // تُحمَّل بأقرب حزمة
}

bool Comms::poll(CommsEvent& ev) {
    if (notInit()) return false;
    if (S.evCount == 0) return false;
    ev = S.evq[S.evHead];
    S.evHead = (uint8_t)((S.evHead + 1) % EVENT_CAP);
    S.evCount--;
    return true;
}

bool Comms::isLinked() const {
    if (notInit()) return false;
    for (uint8_t i = 0; i < COMMS_MAX_PEERS; i++) {
        if (S.peers[i].used && S.peers[i].online) return true;
    }
    return false;
}

uint8_t Comms::getPeers(PeerInfo* out, uint8_t maxCount) const {
    if (notInit() || !out) return 0;
    const uint32_t now = millis();
    uint8_t n = 0;
    for (uint8_t i = 0; i < COMMS_MAX_PEERS && n < maxCount; i++) {
        const Peer& p = S.peers[i];
        if (!p.used) continue;
        out[n].id          = p.id;
        out[n].online      = p.online;
        out[n].alert       = p.alert;
        out[n].mode        = p.mode;
        out[n].rssi        = p.rssi;
        out[n].msSinceSeen = now - p.lastSeenMs;
        n++;
    }
    return n;
}

CommsError Comms::lastError() const {
    return S.err;
}

CommsStats Comms::getStats() const {
    CommsStats st = S.stats;
    st.rxRejected += S.rxQueueDrops;           // طابور الاستقبال ممتلئ = حزمة مرفوضة
    return st;
}
