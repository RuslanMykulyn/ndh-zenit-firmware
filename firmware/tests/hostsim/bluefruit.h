#pragma once
// Mock Bluefruit52Lib: captures notifications and simulates the core queue (8 slots, drained per "connection event").
#include "Arduino.h"
#include <vector>

typedef int err_t;
static constexpr err_t ERROR_NONE = 0;
enum { CHR_PROPS_READ = 2, CHR_PROPS_WRITE_WO_RESP = 4, CHR_PROPS_WRITE = 8, CHR_PROPS_NOTIFY = 16 };
enum { SECMODE_NO_ACCESS = 0, SECMODE_OPEN = 1 };
enum { BANDWIDTH_MAX = 4 };
#define BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE 6

struct BLEUuid { const uint8_t* u; BLEUuid(const uint8_t* p = nullptr) : u(p) {} };

inline bool g_bleConnected = false;
inline bool g_bleNotifyEnabled = false;
inline int g_bleMaxValue = 244;          // what maxNotificationValueLength() returns
inline int g_bleMtu = 247;
inline int g_bleQueueDepth = 8;
inline int g_bleDrainPerEvent = 4;       // frames per connection event
inline uint64_t g_bleEventPeriodUs = 30000;
inline uint64_t g_bleNextEventUs = 0;
inline std::vector<std::vector<uint8_t>> g_bleQueue;      // waiting to be sent
inline std::vector<std::vector<uint8_t>> g_bleSent;       // delivered to the app
inline int g_mtuRequests = 0;
inline int g_bleDisconnectCalls = 0;     // how many times the sketch disconnected the client
inline int g_bleAdvStops = 0;            // how many times the sketch stopped advertising
inline bool g_bleRestartOnDisc = true;   // last value of restartOnDisconnect()

inline void bleAdvance() {
  while (g_now_us >= g_bleNextEventUs) {
    g_bleNextEventUs += g_bleEventPeriodUs;
    for (int i = 0; i < g_bleDrainPerEvent && !g_bleQueue.empty(); i++) {
      g_bleSent.push_back(g_bleQueue.front());
      g_bleQueue.erase(g_bleQueue.begin());
    }
  }
}

class BLEService {
 public:
  BLEService(BLEUuid) {}
  err_t begin() { return ERROR_NONE; }
};
typedef void (*write_cb_t)(uint16_t, class BLECharacteristic*, uint8_t*, uint16_t);
class BLECharacteristic {
 public:
  BLECharacteristic(BLEUuid) {}
  void setProperties(uint8_t) {}
  void setPermission(int, int) {}
  void setMaxLen(uint16_t m) { maxLen = m; }
  void setWriteCallback(write_cb_t f) { cb = f; }
  err_t begin() { return ERROR_NONE; }
  bool notifyEnabled() { return g_bleConnected && g_bleNotifyEnabled; }
  uint16_t write(const char* s) { info = s; return (uint16_t)strlen(s); }
  bool notify(const void* d, uint16_t n) {
    bleAdvance();
    if (!notifyEnabled()) return false;
    if (n > g_bleMaxValue) return false;                    // the core rejects a notification that is too long
    if ((int)g_bleQueue.size() >= g_bleQueueDepth) return false;
    g_bleQueue.push_back(std::vector<uint8_t>((const uint8_t*)d, (const uint8_t*)d + n));
    return true;
  }
  write_cb_t cb = nullptr;
  uint16_t maxLen = 0;
  std::string info;
};
struct BLEConnection {
  bool requestDataLengthUpdate() { g_mtuRequests++; return true; }
  bool requestMtuExchange(uint16_t) { g_mtuRequests++; return true; }
  bool disconnect() const { g_bleDisconnectCalls++; g_bleConnected = false; g_bleNotifyEnabled = false; return true; }
};
struct MockRadio {
  uint8_t maxNotificationValueLength() const { return (uint8_t)g_bleMaxValue; }
  uint16_t currentAttMtu() const { return (uint16_t)g_bleMtu; }
};
struct MockAdv {
  void clearData() {} bool addFlags(uint8_t) { return true; } bool addService(BLEService&) { return true; }
  bool addName() { return true; } void restartOnDisconnect(bool e) { g_bleRestartOnDisc = e; } void setInterval(uint16_t, uint16_t) {}
  void setFastTimeout(uint16_t) {} bool start(uint16_t) { return true; }
  bool stop() { g_bleAdvStops++; return true; }
};
struct MockBluefruit {
  MockAdv Advertising, ScanResponse;
  BLEConnection conn; MockRadio radio;
  void autoConnLed(bool) {} void configPrphBandwidth(uint8_t) {}
  bool begin(uint8_t, uint8_t) { return true; }
  void setName(const char*) {} bool setTxPower(int8_t) { return true; }
  uint8_t connected() { return g_bleConnected ? 1 : 0; }
  MockRadio& rawRadio() { return radio; }
  BLEConnection* Connection(uint16_t) { return g_bleConnected ? &conn : nullptr; }
};
inline MockBluefruit Bluefruit;
