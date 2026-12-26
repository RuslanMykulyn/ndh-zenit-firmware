/*
  DryFire POC - XIAO nRF54L15 Sense
  Core: "nRF54L15 Boards" (lolren/nrf54-arduino-core), board "XIAO nRF54L15 / Sense"

  What it does:
    - reads the onboard IMU (LSM6DS3TR-C) at 833 Hz
    - keeps the last seconds of motion in memory (ring buffer)
    - detects a "click" (sudden change of acceleration) if the gun was aimed steadily before it
    - sends 1 s before and 0.25 s after the shot over BLE (Nordic UART) to the app
    - optionally reads an ADXL375 (D4/D5) and sends the peak g

  The firmware deliberately evaluates nothing. All analysis is in the app,
  so you can tune it without reflashing the board.

  LED lit = waiting for gyro calibration (put it on a table for 2-3 s without moving).
*/

#include <Arduino.h>
#include <Wire.h>
#include <bluefruit.h>
#include "nrf54l15_hal.h"

using namespace xiao_nrf54l15;

// types must be at the top: the Arduino IDE inserts function prototypes before the first function
struct Sample { int16_t g[3]; int16_t a[3]; uint32_t t; };
struct __attribute__((packed)) Header {
  uint8_t  magic[2];   // 'D','F'
  uint8_t  type;       // 1 = shot, 2 = status
  uint8_t  version;
  uint16_t id;
  uint16_t n;          // number of gyro samples after the header
  uint16_t pre;        // index of the click
  uint16_t rate10;     // sample rate in Hz * 10
  float    dpsPerLsb;
  float    bias[3];    // in LSB
  float    grav[3];    // in g, where "up" points in board coordinates
  float    peakJerk;   // g
  float    adxlPeak;   // g, -1 = no ADXL
};
static_assert(sizeof(Header) == 48, "hlavicka musi mit 48 B");

#define USE_ADXL375 1   // 0 = ignore the ADXL375 altogether

// ---------------- settings ----------------
static const uint16_t PRE_N  = 833;    // samples before the click (~1 s)
static const uint16_t POST_N = 208;    // samples after the click (~0.25 s)
static const uint16_t RING_N = 1200;   // must be > PRE_N + POST_N
static float jerkThresholdG  = 0.35f;  // detection sensitivity, changed from the app
static const uint32_t REFRACTORY_MS = 1500;

static const float GYRO_DPS_PER_LSB = 0.0175f;    // +-500 dps
static const float ACC_G_PER_LSB    = 0.000244f;  // +-8 g

// ---------------- IMU ----------------
static const uint8_t IMU_ADDR = 0x6A;
static Twim imuBus(nrf54l15::TWIM30_BASE);

static bool imuWrite(uint8_t reg, uint8_t val) {
  const uint8_t b[2] = {reg, val};
  return imuBus.write(IMU_ADDR, b, 2, 300000UL);
}
static bool imuRead(uint8_t reg, uint8_t* dst, size_t n) {
  return imuBus.writeRead(IMU_ADDR, &reg, 1, dst, n, 400000UL);
}
static bool imuInit() {
  BoardControl::setImuMicEnabled(true);
  delay(20);
  imuBus.begin(kPinImuScl, kPinImuSda, TwimFrequency::k400k);
  uint8_t who = 0;
  if (!imuRead(0x0F, &who, 1) || who != 0x6A) return false;
  return imuWrite(0x12, 0x44) &&   // CTRL3_C: BDU + auto-increment
         imuWrite(0x10, 0x7C) &&   // CTRL1_XL: 833 Hz, +-8 g
         imuWrite(0x11, 0x74);     // CTRL2_G: 833 Hz, +-500 dps
}

// ---------------- ADXL375 (optional) ----------------
static uint8_t adxlAddr = 0;

static bool adxlWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool adxlRead(uint8_t addr, uint8_t reg, uint8_t* dst, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) dst[i] = Wire.read();
  return true;
}
static void adxlInit() {
#if USE_ADXL375
  Wire.begin();                       // SDA = D4, SCL = D5
  Wire.setClock(400000);
  const uint8_t candidates[2] = {0x53, 0x1D};
  for (uint8_t i = 0; i < 2; i++) {
    uint8_t id = 0;
    if (adxlRead(candidates[i], 0x00, &id, 1) && id == 0xE5) {
      adxlAddr = candidates[i];
      adxlWrite(adxlAddr, 0x31, 0x0B);  // DATA_FORMAT
      adxlWrite(adxlAddr, 0x2C, 0x0D);  // 800 Hz
      adxlWrite(adxlAddr, 0x2D, 0x08);  // measure
      break;
    }
  }
  if (adxlAddr) {
    Serial.print("ADXL375 OK, adresa 0x");
    Serial.println(adxlAddr, HEX);
  } else {
    Serial.println("ADXL375 nenalezen (pro dry fire nevadi)");
  }
#endif
}
static float adxlReadG() {
  uint8_t r[6];
  if (!adxlAddr || !adxlRead(adxlAddr, 0x32, r, 6)) return -1.0f;
  const float x = (int16_t)(r[0] | (r[1] << 8)) * 0.049f;
  const float y = (int16_t)(r[2] | (r[3] << 8)) * 0.049f;
  const float z = (int16_t)(r[4] | (r[5] << 8)) * 0.049f;
  return sqrtf(x * x + y * y + z * z);
}

// ---------------- ring buffer ----------------
static Sample ring[RING_N];
static uint16_t head = 0;      // where the next sample is written
static uint32_t filled = 0;

// sample "back" steps into the past (0 = latest)
static const Sample& past(uint16_t back) {
  return ring[(head + RING_N - 1 - back) % RING_N];
}

// ---------------- gyro calibration ----------------
static float bias[3] = {0, 0, 0};
static bool biasValid = false;
static int32_t calSum[3];
static int16_t calMin[3], calMax[3];
static uint16_t calN = 0;

// Whenever the board is completely still for ~2 s, the average is taken as the gyro zero.
static void updateBias(const int16_t g[3]) {
  if (calN == 0) {
    for (int i = 0; i < 3; i++) { calSum[i] = 0; calMin[i] = calMax[i] = g[i]; }
  }
  for (int i = 0; i < 3; i++) {
    calSum[i] += g[i];
    if (g[i] < calMin[i]) calMin[i] = g[i];
    if (g[i] > calMax[i]) calMax[i] = g[i];
    if (calMax[i] - calMin[i] > 100) { calN = 0; return; }  // >1.75 dps = motion
  }
  if (++calN < 1666) return;
  bool plausible = true;
  for (int i = 0; i < 3; i++)
    if (abs(calSum[i] / (int32_t)calN) > 1140) plausible = false;  // >20 dps
  if (plausible) {
    for (int i = 0; i < 3; i++) bias[i] = (float)calSum[i] / calN;
    biasValid = true;
  }
  calN = 0;
}

// ---------------- BLE ----------------
static BLEUart bleuart;


static bool bleSend(const uint8_t* data, size_t len) {
  uint32_t lastProgress = millis();
  while (len > 0) {
    if (!Bluefruit.connected() || !bleuart.notifyEnabled()) return false;
    const size_t sent = bleuart.write(data, len > 180 ? 180 : len);
    if (sent > 0) {
      data += sent;
      len -= sent;
      lastProgress = millis();
    } else {
      if (millis() - lastProgress > 2000) return false;
      delay(5);
    }
  }
  return true;
}

// accelerometer average over the window 200-500 ms back = gravity direction
static void gravityVector(uint16_t from, uint16_t to, float out[3]) {
  int32_t s[3] = {0, 0, 0};
  for (uint16_t b = from; b < to; b++)
    for (int i = 0; i < 3; i++) s[i] += past(b).a[i];
  for (int i = 0; i < 3; i++) out[i] = (float)s[i] / (to - from) * ACC_G_PER_LSB;
}

static float measuredRate(uint16_t count) {
  const uint32_t dt = past(0).t - past(count - 1).t;
  return dt ? (count - 1) * 1e6f / dt : 833.0f;
}

static Header makeHeader(uint8_t type) {
  Header h = {};
  h.magic[0] = 'D';
  h.magic[1] = 'F';
  h.type = type;
  h.version = 1;
  h.dpsPerLsb = GYRO_DPS_PER_LSB;
  for (int i = 0; i < 3; i++) h.bias[i] = bias[i];
  h.adxlPeak = -1.0f;
  return h;
}

static void sendStatus() {
  if (filled < 200) return;
  Header h = makeHeader(2);
  h.rate10 = (uint16_t)(measuredRate(200) * 10);
  gravityVector(0, 200, h.grav);
  const uint16_t sum = 0;
  if (bleSend((const uint8_t*)&h, sizeof(h))) bleSend((const uint8_t*)&sum, 2);
}

static uint16_t shotId = 0;

static void sendShot(float peakJerk, float adxlPeak) {
  const uint16_t n = PRE_N + POST_N;
  Header h = makeHeader(1);
  h.id = ++shotId;
  h.n = n;
  h.pre = PRE_N - 1;
  h.rate10 = (uint16_t)(measuredRate(n) * 10);
  h.peakJerk = peakJerk;
  h.adxlPeak = adxlPeak;
  gravityVector(POST_N + 166, POST_N + 416, h.grav);

  Serial.print("Vystrel #"); Serial.print(h.id);
  Serial.print("  jerk="); Serial.print(peakJerk, 2);
  Serial.print(" g  rate="); Serial.println(h.rate10 / 10.0f, 0);

  if (!bleSend((const uint8_t*)&h, sizeof(h))) return;
  uint8_t chunk[180];
  uint16_t used = 0, sum = 0;
  for (int32_t back = n - 1; back >= 0; back--) {
    memcpy(&chunk[used], past((uint16_t)back).g, 6);
    for (int k = 0; k < 6; k++) sum += chunk[used + k];
    used += 6;
    if (used == sizeof(chunk) || back == 0) {
      if (!bleSend(chunk, used)) return;
      used = 0;
    }
  }
  bleSend((const uint8_t*)&sum, 2);
}

// commands from the app: "G" = send status, "T0.35" = set sensitivity
static void handleCommands() {
  if (!bleuart.available()) return;
  delay(5);
  char cmd[16] = {0};
  uint8_t n = 0;
  while (bleuart.available() && n < sizeof(cmd) - 1) cmd[n++] = (char)bleuart.read();
  if (cmd[0] == 'G') sendStatus();
  if (cmd[0] == 'T') {
    const float v = atof(cmd + 1);
    if (v >= 0.05f && v <= 4.0f) jerkThresholdG = v;
  }
}

static void startAdvertising() {
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(bleuart);
  Bluefruit.Advertising.addName();
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

// ---------------- main program ----------------
static bool capturing = false;
static uint16_t postCount = 0;
static float capJerk = 0, capAdxl = -1;
static uint32_t lastShotMs = 0;
static int16_t prevA[3] = {0, 0, 0};

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);     // the LED is active-low

  if (!imuInit()) {
    while (true) {                    // fast blinking = IMU not found
      Serial.println("IMU nenalezeno - mas verzi Sense?");
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      delay(200);
    }
  }
  adxlInit();

  Bluefruit.autoConnLed(false);
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.begin();
  Bluefruit.setName("DryFire");
  Bluefruit.setTxPower(0);
  bleuart.begin();
  startAdvertising();
}

void loop() {
  handleCommands();

  uint8_t status = 0;
  if (!imuRead(0x1E, &status, 1) || (status & 0x03) != 0x03) return;
  uint8_t raw[12];
  if (!imuRead(0x22, raw, 12)) return;

  Sample& s = ring[head];
  memcpy(s.g, raw, 6);
  memcpy(s.a, raw + 6, 6);
  s.t = micros();
  head = (head + 1) % RING_N;
  if (filled < RING_N) filled++;

  const Sample& cur = past(0);
  int64_t d2 = 0;
  for (int i = 0; i < 3; i++) {
    const int32_t d = (int32_t)cur.a[i] - prevA[i];
    d2 += (int64_t)d * d;
    prevA[i] = cur.a[i];
  }
  const float g = adxlReadG();

  if (!capturing) {
    updateBias(cur.g);
    digitalWrite(LED_BUILTIN, biasValid ? HIGH : LOW);
  }

  const float thrLsb = jerkThresholdG / ACC_G_PER_LSB;
  const bool spike = (float)d2 > thrLsb * thrLsb;

  if (!capturing && spike && biasValid && filled >= RING_N &&
      millis() - lastShotMs > REFRACTORY_MS) {
    // was the gun aimed steadily 200-500 ms before? (filters out handling)
    int32_t motion = 0;
    for (uint16_t b = 166; b < 416; b++)
      for (int i = 0; i < 3; i++) motion += abs((int32_t)past(b).g[i] - (int32_t)bias[i]);
    if (motion / 250 < 1140) {        // average < ~20 dps
      capturing = true;
      postCount = 0;
      capJerk = 0;
      capAdxl = -1;
    }
  }

  if (capturing) {
    const float j = sqrtf((float)d2) * ACC_G_PER_LSB;
    if (j > capJerk) capJerk = j;
    if (g > capAdxl) capAdxl = g;
    if (++postCount > POST_N) {
      capturing = false;
      digitalWrite(LED_BUILTIN, LOW);
      sendShot(capJerk, capAdxl);
      digitalWrite(LED_BUILTIN, HIGH);
      lastShotMs = millis();
      filled = 0;                     // nothing was sampled during sending
      calN = 0;
    }
  }
}
