/*
  GyroMikrofon - XIAO nRF54L15 Sense
  Microphone + gyro + accelerometer together, for the Arduino Serial Plotter (115200).

  Every 50 ms it prints the MAXIMUM over that time, so you do not miss a short click.
    mikrofon = loudness (peak-to-peak / 100), about 0..655
    gyro     = rotation rate in degrees per second
    raz      = sudden change of acceleration in mg / 10

  After power-on leave the board still for 2 s (the gyro is being zeroed).
*/

#include <Arduino.h>
#include "nrf54l15_hal.h"

using namespace xiao_nrf54l15;

// ---------- IMU ----------
static const uint8_t IMU_ADDR = 0x6A;
static Twim imuBus(nrf54l15::TWIM30_BASE);

static bool imuWrite(uint8_t reg, uint8_t val) {
  const uint8_t b[2] = {reg, val};
  return imuBus.write(IMU_ADDR, b, 2, 300000UL);
}
static bool imuRead(uint8_t reg, uint8_t* dst, size_t n) {
  return imuBus.writeRead(IMU_ADDR, &reg, 1, dst, n, 400000UL);
}

// ---------- microphone ----------
static const size_t MIC_N = 160;               // 10 ms at 16 kHz
static Pdm mic;
alignas(4) static int16_t micBuf[3][MIC_N];
static uint8_t nextBuf = 1;

// ---------- results for one window ----------
static int32_t micMax = 0;
static float gyroMax = 0, shockMax = 0;
static float gyroZero[3] = {0, 0, 0};
static int16_t prevAcc[3] = {0, 0, 0};
static uint32_t lastPrint = 0;
static uint32_t startMs = 0;

static bool readImu(int16_t g[3], int16_t a[3]) {
  uint8_t status = 0, r[12];
  if (!imuRead(0x1E, &status, 1) || (status & 0x03) != 0x03) return false;
  if (!imuRead(0x22, r, 12)) return false;
  memcpy(g, r, 6);
  memcpy(a, r + 6, 6);
  return true;
}

static void fail(const char* msg) {
  while (true) {
    Serial.println(msg);
    delay(1000);
  }
}

static void startMic() {
  nextBuf = 1;
  if (!mic.startStream(micBuf[0], MIC_N)) fail("CHYBA: mikrofon nejde spustit");
}

static void serviceMic() {
  Pdm::StreamEvent ev;
  if (!mic.pollStream(&ev)) return;
  if (ev.overflow || ev.busError) {            // we did not keep up, start again
    startMic();
    return;
  }
  if (ev.bufferRequested) {
    mic.queueStreamBuffer(micBuf[nextBuf]);
    nextBuf = (nextBuf + 1) % 3;
  }
  if (ev.releasedBuffer) {
    int16_t lo = 32767, hi = -32768;
    for (size_t i = 0; i < MIC_N; i++) {
      const int16_t v = ev.releasedBuffer[i];
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
    if (hi - lo > micMax) micMax = hi - lo;
  }
}

void setup() {
  Serial.begin(115200);
  delay(250);

  BoardControl::setImuMicEnabled(true);        // shared power for IMU and microphone
  delay(30);

  imuBus.begin(kPinImuScl, kPinImuSda, TwimFrequency::k400k);
  uint8_t who = 0;
  if (!imuRead(0x0F, &who, 1) || who != 0x6A) fail("CHYBA: IMU nenalezeno");
  imuWrite(0x12, 0x44);                        // BDU + auto-increment
  imuWrite(0x10, 0x6C);                        // accelerometer 416 Hz, +-8 g
  imuWrite(0x11, 0x64);                        // gyro 416 Hz, +-500 dps
  delay(200);

  // gyro zero = average of 400 samples at rest
  int16_t g[3], a[3];
  int32_t sum[3] = {0, 0, 0};
  for (int n = 0; n < 400;) {
    if (!readImu(g, a)) continue;
    for (int i = 0; i < 3; i++) { sum[i] += g[i]; prevAcc[i] = a[i]; }
    n++;
  }
  for (int i = 0; i < 3; i++) gyroZero[i] = sum[i] / 400.0f;

  if (!mic.begin(kPinMicClk, kPinMicData, true, 25U,
                 PDM_RATIO_RATIO_Ratio80, PdmEdge::kLeftFalling)) {
    fail("CHYBA: mikrofon nenalezen");
  }
  startMic();
  startMs = lastPrint = millis();
}

void loop() {
  serviceMic();

  int16_t g[3], a[3];
  if (readImu(g, a)) {
    float rot = 0, shock = 0;
    for (int i = 0; i < 3; i++) {
      const float w = (g[i] - gyroZero[i]) * 0.0175f;      // dps
      const float d = ((int32_t)a[i] - prevAcc[i]) * 0.244f; // mg
      rot += w * w;
      shock += d * d;
      prevAcc[i] = a[i];
    }
    rot = sqrtf(rot);
    shock = sqrtf(shock);
    if (rot > gyroMax) gyroMax = rot;
    if (shock > shockMax) shockMax = shock;
  }

  if (millis() - lastPrint >= 50) {
    lastPrint = millis();
    if (millis() - startMs > 500) {            // the microphone settles after start
      Serial.print("mikrofon:");
      Serial.print(micMax / 100);
      Serial.print(",gyro:");
      Serial.print(gyroMax, 1);
      Serial.print(",raz:");
      Serial.println(shockMax / 10.0f, 1);
    }
    micMax = 0;
    gyroMax = 0;
    shockMax = 0;
  }
}
