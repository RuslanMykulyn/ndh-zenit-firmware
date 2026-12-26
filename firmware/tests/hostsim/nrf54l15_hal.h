#pragma once
// Mock nrf54l15_hal.h: simulated LSM6DS3 IMU (Twim), microphone (Pdm) and battery (BoardControl).
#include "Arduino.h"
#include <functional>

struct SimImu {
  double rateHz = 416.0;          // actual "chip" rate
  uint64_t startUs = 0;
  int64_t lastReadK = -1;
  int64_t latchedK = -1;
  // generator: sample index -> g[3], a[3] (LSB)
  std::function<void(int64_t, int16_t*, int16_t*)> gen;
  int i2cFailRemaining = 0;       // for testing an IMU failure
  bool whoamiOk = true;
};
inline SimImu g_imu;

struct SimMic {
  std::function<int(uint64_t)> amp;   // time (us) -> block amplitude (value after dividing by 100)
};
inline SimMic g_mic;
inline int g_batteryMv = 3900;

// ---- power off (System OFF): the mock records what the sketch did and throws instead of powering off ----
// (the real PowerManager::systemOffNoRetention() is [[noreturn]]; the exception models that: nothing runs after it)
struct SimPowerOff {};
inline int g_systemOffCount = 0;           // how many times System OFF was entered
inline int g_micStops = 0;                 // how many times the microphone was stopped
inline int g_imuMicEnableCalls = 0;        // number of BoardControl::setImuMicEnabled calls
inline bool g_imuMicEnabled = true;        // last requested value
inline uint64_t g_buttonLowUntilUs = 0;    // the USER button is "pressed" (LOW) until this time
// GPIO P0 registers: the sketch sets SENSE in the button PIN_CNF
struct NRF_GPIO_Type { uint32_t PIN_CNF[32]; };
inline NRF_GPIO_Type g_nrf_p0;
#define NRF_P0 (&g_nrf_p0)
#define GPIO_PIN_CNF_SENSE_Pos 16
#define GPIO_PIN_CNF_SENSE_Msk (0x3UL << GPIO_PIN_CNF_SENSE_Pos)
#define GPIO_PIN_CNF_SENSE_Low (0x3UL)

namespace nrf54l15 { constexpr uint32_t TWIM30_BASE = 0x1000; }
namespace xiao_nrf54l15 {
constexpr int kPinImuScl = 1, kPinImuSda = 2, kPinMicClk = 3, kPinMicData = 4;
struct Pin { uint8_t port; uint8_t pin; };
constexpr Pin kPinUserLed{2, 0};
constexpr Pin kPinUserButton{0, 0};        // as in the core for XIAO nRF54L15
enum class GpioDirection : uint8_t { kInput = 0, kOutput = 1 };
enum class GpioPull : uint8_t { kDisabled = 0, kPullDown = 1, kPullUp = 3 };
class Gpio {
 public:
  static bool configure(const Pin& p, GpioDirection, GpioPull = GpioPull::kDisabled) {
    if (p.port == 0 && p.pin < 32) g_nrf_p0.PIN_CNF[p.pin] |= 0x2;   // INPUT connect
    return true;
  }
  static bool write(const Pin&, bool) { return true; }
  static bool read(const Pin& p, bool* high) {
    *high = !(p.port == 0 && p.pin == 0 && g_now_us < g_buttonLowUntilUs);
    return true;
  }
};
class PowerManager {
 public:
  [[noreturn]] void systemOffNoRetention() { g_systemOffCount++; throw SimPowerOff(); }
};
enum class TwimFrequency { k400k };
enum class PdmEdge { kLeftFalling };
#define PDM_RATIO_RATIO_Ratio80 1

class Twim {
 public:
  explicit Twim(uint32_t) {}
  bool begin(int, int, TwimFrequency) { return true; }
  bool write(uint8_t, const uint8_t*, size_t, uint32_t) { g_now_us += 80; return true; }
  bool writeRead(uint8_t, const uint8_t* wr, size_t, uint8_t* rd, size_t n, uint32_t) {
    g_now_us += (n <= 1) ? 110 : 300;                         // bus time
    if (g_imu.i2cFailRemaining > 0) { g_imu.i2cFailRemaining--; return false; }
    const uint8_t reg = wr[0];
    if (reg == 0x0F) { rd[0] = g_imu.whoamiOk ? 0x6A : 0x00; return true; }
    const int64_t k = (int64_t)(((double)(g_now_us - g_imu.startUs)) * g_imu.rateHz / 1e6);
    if (reg == 0x1E) { rd[0] = (k > g_imu.lastReadK) ? 0x03 : 0x00; g_imu.latchedK = k; return true; }
    if (reg == 0x22) {
      int16_t g[3], a[3];
      g_imu.gen(g_imu.latchedK, g, a);
      g_imu.lastReadK = g_imu.latchedK;
      memcpy(rd, g, 6); memcpy(rd + 6, a, 6);
      return true;
    }
    return true;
  }
};

class Pdm {
 public:
  struct StreamEvent { bool overflow = false, busError = false, bufferRequested = false; const int16_t* releasedBuffer = nullptr; };
  bool begin(int, int, bool, uint32_t, int, PdmEdge) { return true; }
  void startStream(int16_t* b, size_t n) { cur = b; len = n; nextBlockUs = g_now_us + 10000; }
  void queueStreamBuffer(int16_t*) {}
  bool stopStream(uint32_t = 100000UL) { g_micStops++; return true; }
  bool pollStream(StreamEvent* ev) {
    if (g_now_us < nextBlockUs) return false;
    *ev = StreamEvent();
    const int a = g_mic.amp ? g_mic.amp(nextBlockUs) : 3;
    for (size_t i = 0; i < len; i++) cur[i] = (int16_t)((i % 2 ? a : -a) * 50);   // (max-min)/100 = a
    ev->bufferRequested = true;
    ev->releasedBuffer = cur;
    nextBlockUs += 10000;
    return true;
  }
 private:
  int16_t* cur = nullptr; size_t len = 0; uint64_t nextBlockUs = 0;
};

class BoardControl {
 public:
  static bool setImuMicEnabled(bool e) { g_imuMicEnableCalls++; g_imuMicEnabled = e; return true; }
  static bool sampleBatteryMilliVolts(int32_t* mv, uint32_t = 5000, uint32_t = 0) { g_now_us += 5500; *mv = g_batteryMv; return true; }
};
}  // namespace xiao_nrf54l15
