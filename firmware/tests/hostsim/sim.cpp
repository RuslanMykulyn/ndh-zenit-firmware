// Host simulation of the NDH_Zenit.ino firmware (no board): a mock Arduino core + simulated IMU and microphone.
// Exercises the sketch LOGIC: detection, the 520-sample window, chunked sending over USB and BLE, CRC, commands.
// Does NOT exercise real hardware or the real core API (see docs/FIRMWARE.md).
//
// Run (from the repository root):
//   g++ -std=c++17 -O1 -Wall -Wno-unused-function -Ifirmware/tests/hostsim -o /tmp/hostsim firmware/tests/hostsim/sim.cpp && /tmp/hostsim
// Optional: /tmp/hostsim out.txt saves the USB output of the first shot; analyse: python3 firmware/tests/decode_usb_log.py out.txt
#include "../../NDH_Zenit/NDH_Zenit.ino"
#include <vector>
#include <string>
#include <sstream>

static int g_fail = 0, g_ok = 0;
#define CHECK(cond, ...) do { if (cond) g_ok++; else { g_fail++; printf("FAIL: "); printf(__VA_ARGS__); printf("  [line %d]\n", __LINE__); } } while (0)

// ---------- scenario ----------
struct Click { int64_t k; double g; };
static std::vector<Click> g_clicks;
static std::vector<std::pair<int64_t, int64_t>> g_motion;       // motion windows (sample indices)
static int16_t g_baseA[3] = {0, 0, 4098};                         // 1 g on the z axis
static int16_t g_baseG[3] = {120, -80, 40};                       // gyro bias
static int g_gyroMotionLsb = 3000;
struct MicEv { uint64_t t; int amp; };
static std::vector<MicEv> g_micEvents;

static uint32_t rnd(int64_t k, int axis) { uint64_t x = (uint64_t)k * 2654435761u + axis * 40503u; x ^= x >> 13; x *= 0x5bd1e995; x ^= x >> 15; return (uint32_t)x; }

static void gen(int64_t k, int16_t* g, int16_t* a) {
  for (int i = 0; i < 3; i++) {
    a[i] = (int16_t)(g_baseA[i] + (int)(rnd(k, i) % 7) - 3);
    g[i] = (int16_t)(g_baseG[i] + (int)(rnd(k, 3 + i) % 13) - 6);
  }
  for (auto& c : g_clicks) {
    const int64_t d = k - c.k;
    const double prof[4] = {1.0, -0.43, 0.17, -0.06};
    if (d >= 0 && d < 4) a[0] = (int16_t)(a[0] + (int)(prof[d] * c.g / 0.000244));
  }
  for (auto& m : g_motion) if (k >= m.first && k <= m.second) { g[0] += g_gyroMotionLsb; g[1] -= g_gyroMotionLsb / 2; }
}

static int micAmp(uint64_t t) {
  for (auto& e : g_micEvents) if (t >= e.t && t < e.t + 20000) return e.amp;
  return 3;
}

static int64_t kAt(double sec) { return (int64_t)(sec * 1e6 * g_imu.rateHz / 1e6); }
static void clickAt(double sec, double g, int mic) {
  g_clicks.push_back({kAt(sec), g});
  g_micEvents.push_back({(uint64_t)(sec * 1e6), mic});
}

static uint32_t g_shot1TMs = 0;       // tMs from the first shot's SHOT_HEADER (to compare with STATUS uptime)

static void step(uint32_t us = 150) { g_now_us += us; bleAdvance(); loop(); }
static void runUntil(double sec, uint32_t us = 150) { while (g_now_us < (uint64_t)(sec * 1e6)) step(us); }

// ---------- output parsing ----------
typedef std::vector<uint8_t> Bytes;
static std::vector<Bytes> usbFrames(const std::string& out, int* badLines = nullptr) {
  std::vector<Bytes> fr;
  std::istringstream is(out);
  std::string line;
  int bad = 0;
  while (std::getline(is, line)) {
    if (line.rfind("F:", 0) == 0) {
      uint8_t b[300];
      const int n = ndh_b64_decode(line.c_str() + 2, line.size() - 2, b, sizeof(b));
      if (n < 2) { bad++; continue; }
      fr.push_back(Bytes(b, b + n));
    } else if (line.find("F:") != std::string::npos) {
      bad++;                                                      // F: line broken by text
    }
  }
  if (badLines) *badLines = bad;
  return fr;
}

struct Shot { bool ok = false; uint16_t id = 0, n = 0, t0 = 0, rate10 = 0; float peakJerk = 0; uint16_t peakMic = 0; uint32_t tMs = 0;
              float bias[3]; float axis[3]; uint8_t fw[3]; Bytes data; uint16_t crcEnd = 0; bool crcOk = false; bool seqOk = true; int frames = 0; };

// assembles the first complete shot with the given id (0 = any) from the frames, checks sequence and offsets
static Shot assemble(const std::vector<Bytes>& fr, uint16_t wantId = 0, size_t from = 0) {
  Shot s;
  bool inShot = false;
  int expectSeq = -1;
  for (size_t i = from; i < fr.size(); i++) {
    const Bytes& f = fr[i];
    if (expectSeq >= 0 && f[1] != (uint8_t)expectSeq) s.seqOk = false;
    expectSeq = (f[1] + 1) & 255;
    if (f[0] == NDH_T_SHOT_HEADER && f.size() == 58) {
      const uint16_t id = ndh_get_u16(&f[5]);
      if (wantId && id != wantId) continue;
      if (inShot) break;
      inShot = true; s = Shot(); s.id = id; s.frames = 1;
      s.n = ndh_get_u16(&f[7]); s.t0 = ndh_get_u16(&f[9]); s.rate10 = ndh_get_u16(&f[11]);
      for (int k = 0; k < 3; k++) s.bias[k] = ndh_get_f32(&f[2 + 19 + 4 * k]);
      s.peakJerk = ndh_get_f32(&f[2 + 31]); s.peakMic = ndh_get_u16(&f[2 + 35]); s.tMs = ndh_get_u32(&f[2 + 37]);
      for (int k = 0; k < 3; k++) s.fw[k] = f[2 + 41 + k];
      for (int k = 0; k < 3; k++) s.axis[k] = ndh_get_f32(&f[2 + 44 + 4 * k]);
      s.data.assign(s.n * 12, 0);
      if (f[2] != 'D' || f[3] != 'F' || f[4] != 1) s.seqOk = false;
    } else if (inShot && f[0] == NDH_T_SHOT_CHUNK) {
      s.frames++;
      const uint16_t off = ndh_get_u16(&f[2]);
      const size_t cnt = (f.size() - 4) / 12;
      if ((off + cnt) * 12 > s.data.size()) { s.seqOk = false; continue; }
      memcpy(&s.data[off * 12], &f[4], cnt * 12);
    } else if (inShot && f[0] == NDH_T_SHOT_END) {
      s.frames++;
      s.crcEnd = ndh_get_u16(&f[4]);
      s.crcOk = (ndh_crc16(NDH_CRC_INIT, s.data.data(), s.data.size()) == s.crcEnd) && ndh_get_u16(&f[2]) == s.id;
      s.ok = true;
      return s;
    }
  }
  return s;
}

static int countType(const std::vector<Bytes>& fr, uint8_t type) { int n = 0; for (auto& f : fr) if (f[0] == type) n++; return n; }
static int16_t sampleAx(const Shot& s, int idx) { return (int16_t)ndh_get_u16(&s.data[idx * 12 + 6]); }

static std::vector<Bytes> bleFrames() { return std::vector<Bytes>(g_bleSent.begin(), g_bleSent.end()); }
// what was sent + what was still waiting in the core queue (at power-off that counts too, see docs/FIRMWARE.md)
static std::vector<Bytes> bleFramesInclQueue() {
  std::vector<Bytes> v(g_bleSent.begin(), g_bleSent.end());
  v.insert(v.end(), g_bleQueue.begin(), g_bleQueue.end());
  return v;
}
// runs the simulation; returns true if the sketch entered System OFF (the mock throws SimPowerOff)
static bool runUntilOff(double sec) {
  try { runUntil(g_now_us / 1e6 + sec); } catch (const SimPowerOff&) { return true; }
  return false;
}
// after "wake-up": the board would boot again; here we only reset flags and mock counters
static void simWake(bool bleConnected) {
  powerOffReq = false;
  g_systemOffCount = 0; g_micStops = 0; g_bleDisconnectCalls = 0; g_bleAdvStops = 0;
  g_bleRestartOnDisc = true; g_imuMicEnabled = true; g_imuMicEnableCalls = 0; g_buttonLowUntilUs = 0;
  g_nrf_p0.PIN_CNF[0] = 0;
  g_bleConnected = bleConnected; g_bleNotifyEnabled = bleConnected;
}
static void clearOut() { Serial.out.clear(); g_bleSent.clear(); g_bleQueue.clear(); }
static void bleCmd(const std::vector<uint8_t>& c) {
  // like a write to Control: calls the write callback (which only queues it)
  std::vector<uint8_t> b = c;
  onCtrlWrite(0, &chCtrl, b.data(), (uint16_t)b.size());
}
static void usbCmd(const std::vector<uint8_t>& c) {
  char b64[40];
  ndh_b64_encode(c.data(), c.size(), b64);
  Serial.feed(std::string("C:") + b64 + "\n");
}

int main(int argc, char** argv) {
  printf("NDH_Zenit host simulation (sketch logic on a computer, not on the board)\n");
  g_imu.gen = gen;
  g_mic.amp = micAmp;
  g_bleConnected = false;

  // old stored settings from 0.2.0 (without "rev") must not be taken over
  { const uint16_t m = 100, g = 1000; const uint8_t st = 1;
    g_prefs["mic"].assign((const uint8_t*)&m, (const uint8_t*)&m + 2);
    g_prefs["gap"].assign((const uint8_t*)&g, (const uint8_t*)&g + 2);
    g_prefs["still"].assign(&st, &st + 1); }
  setup();
  CHECK(jerkG == 2.0f && micMin == 120 && gapMs == 300 && !stillOn, "0.3.0 default thresholds, old stored ones discarded");
  CHECK(imuOk, "IMU after start");
  CHECK(bleOk, "BLE after start");

  // ---- 1) start: gyro zero after ~2 s, USB sent STATUS ----
  runUntil(3.0);
  CHECK(zeroOk, "gyro zero after 3 s of stillness");
  CHECK(fabsf(zero[0] - 120.0f) < 3 && fabsf(zero[1] + 80.0f) < 3, "gyro zero = bias (%.1f, %.1f)", zero[0], zero[1]);
  { int bad = 0; auto fr = usbFrames(Serial.out, &bad);
    CHECK(bad == 0, "F: lines are not broken by text");
    CHECK(countType(fr, NDH_T_STATUS) >= 1, "USB STATUS after start");
    CHECK(g_led == HIGH || g_led == LOW, "LED set"); }
  CHECK(g_led == LOW, "LED lit until the barrel axis is calibrated (active-low)");

  // ---- 2) barrel axis calibration: muzzle down = accelerometer reads +x ----
  g_baseA[0] = 4098; g_baseA[1] = 0; g_baseA[2] = 0;
  clearOut();
  usbCmd({NDH_CMD_BARREL});
  runUntil(g_now_us / 1e6 + 1.6);
  CHECK(barrelOk, "barrel axis calibrated");
  CHECK(fabsf(barrel[0] + 1.0f) < 0.01f && fabsf(barrel[1]) < 0.01f, "barrel axis = -x (%.3f %.3f %.3f)", barrel[0], barrel[1], barrel[2]);
  CHECK(g_prefs.count("barrel") && g_prefs["barrel"].size() == 12, "barrel axis saved to Preferences");
  { auto fr = usbFrames(Serial.out); CHECK(countType(fr, NDH_T_STATUS) >= 1, "STATUS after calibration");
    for (auto& f : fr) if (f[0] == NDH_T_STATUS) { CHECK((f[3] & 3) == 3, "STATUS: calibration bit0+bit1"); } }
  g_baseA[0] = 0; g_baseA[2] = 4098;                              // back to "aiming"
  runUntil(g_now_us / 1e6 + 1.0);
  CHECK(g_led == HIGH, "LED off after both zero and barrel axis");

  // calibration while moving must fail
  clearOut();
  { const double t = g_now_us / 1e6;
    g_baseA[0] = 4098;
    usbCmd({NDH_CMD_BARREL});
    // halfway through calibration the acceleration changes by 0.6 g
    runUntil(t + 0.5); g_baseA[0] = 6500; runUntil(t + 1.6);
    g_baseA[0] = 0; g_baseA[2] = 4098; runUntil(g_now_us / 1e6 + 2.5);
    auto fr = usbFrames(Serial.out);
    bool err3 = false; for (auto& f : fr) if (f[0] == NDH_T_ERROR && f[2] == NDH_ERR_BARREL) err3 = true;
    CHECK(err3, "calibration with motion reports ERROR 3");
    CHECK(fabsf(barrel[0] + 1.0f) < 0.01f, "axis unchanged after a failed calibration"); }

  // ---- 3) click: first shot ----
  clearOut();
  g_bleConnected = true; g_bleNotifyEnabled = false;
  const double t1 = g_now_us / 1e6 + 1.0;
  clickAt(t1, 7.0, 250);
  runUntil(t1 + 1.8);
  CHECK(shotCounter == 1, "1 shot captured (shotCounter=%u)", shotCounter);
  { int bad = 0; auto fr = usbFrames(Serial.out, &bad);
    CHECK(bad == 0, "F: lines are not broken during a shot");
    Shot s = assemble(fr);
    CHECK(s.ok && s.crcOk, "USB: shot assembled, CRC matches (chunks %d)", s.frames);
    CHECK(s.seqOk, "USB: frame sequence is continuous");
    CHECK(s.n == 520 && s.t0 == 415, "n=%u t0=%u", s.n, s.t0);
    CHECK(s.rate10 >= 4150 && s.rate10 <= 4170, "rate10=%u", s.rate10);
    CHECK(s.fw[0] == 0 && s.fw[1] == 3 && s.fw[2] == 0, "FW version in the header (0.3.0)");
    CHECK(fabs((double)s.tMs - t1 * 1000.0) < 20.0, "tMs in SHOT_HEADER (%u) = millis() at the click (%.0f)", s.tMs, t1 * 1000.0);
    CHECK(fabsf(s.bias[0] - 120.0f) < 3, "bias in the header %.1f", s.bias[0]);
    CHECK(fabsf(s.axis[0] + 1.0f) < 0.01f, "barrel axis in the header");
    CHECK(s.peakMic >= 250 && s.peakMic <= 260, "peak sound %u", s.peakMic);
    CHECK(s.peakJerk > 9.0f && s.peakJerk < 11.0f, "peak shock %.2f (7 g step + -3 g rebound between samples)", s.peakJerk);
    // sample t=0 (index 415) is the first sample of the shock: ax jumps ~7 g (28689 LSB) over 414
    const int a414 = sampleAx(s, 414), a415 = sampleAx(s, 415);
    CHECK(abs(a414) < 20 && a415 > 20000, "index 415 is the shock (ax[414]=%d ax[415]=%d)", a414, a415);
    CHECK(abs(sampleAx(s, 416)) < 20000 && sampleAx(s, 416) < -5000, "index 416 = response (%d)", sampleAx(s, 416));
    g_shot1TMs = s.tMs;
    printf("  USB shot: %d frames, tMs=%u\n", s.frames, s.tMs); }
  CHECK(chUsb.pendN == 0 && !chUsb.busy, "USB queue is empty after sending");
  if (argc > 1) {                                   // optional: save the USB output for firmware/tests/decode_usb_log.py
    FILE* fo = fopen(argv[1], "w");
    if (fo) { fwrite(Serial.out.data(), 1, Serial.out.size(), fo); fclose(fo); printf("  USB output saved to %s\n", argv[1]); }
  }

  // ---- 3b) STATUS: uptime_ms (u32 LE at payload offset 29) is on the same time axis as tMs in SHOT_HEADER ----
  clearOut();
  { const uint32_t m0 = millis();
    usbCmd({NDH_CMD_STATUS});
    runUntil(g_now_us / 1e6 + 0.1);
    const uint32_t m1 = millis();
    int n = 0; uint32_t up1 = 0;
    for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_STATUS) {
      n++;
      CHECK(f.size() == 35 && NDH_STATUS_FRAME == 35, "STATUS is 35 B (got %zu)", f.size());
      const uint32_t up = ndh_get_u32(&f[2 + 29]);
      up1 = up;
      CHECK(up >= m0 && up <= m1, "uptime_ms in STATUS (%u) is millis() at frame build [%u..%u]", up, m0, m1);
      CHECK(up > g_shot1TMs && (up - g_shot1TMs) < 3000, "STATUS uptime and shot tMs share one axis: %u ms since the shot", up - g_shot1TMs);
    }
    CHECK(n == 1, "GetStatus returned one STATUS (%d)", n);
    clearOut();
    usbCmd({NDH_CMD_STATUS});
    runUntil(g_now_us / 1e6 + 0.2);
    for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_STATUS) {
      const uint32_t up = ndh_get_u32(&f[2 + 29]);
      CHECK(up > up1 && up - up1 >= 80 && up - up1 <= 130, "second STATUS: uptime grows with time (+%u ms)", up - up1);
    } }

  // ---- 4) BLE: connected with notifications, the next shot also goes over BLE ----
  clearOut();
  g_bleNotifyEnabled = true;
  runUntil(g_now_us / 1e6 + 0.5);                                // the client enabled notifications -> STATUS
  { auto fr = bleFrames(); CHECK(countType(fr, NDH_T_STATUS) == 1 && fr[0][0] == NDH_T_STATUS && fr[0][1] == 0, "BLE: STATUS arrives after enabling notifications (seq 0)"); }
  clearOut();
  const double t2 = g_now_us / 1e6 + 1.5;
  clickAt(t2, 6.5, 230);
  runUntil(t2 + 1.5);
  CHECK(shotCounter == 2, "second shot (shotCounter=%u)", shotCounter);
  { auto fr = bleFrames();
    Shot s = assemble(fr, 2);
    CHECK(s.ok && s.crcOk, "BLE: shot assembled, CRC matches (%d frames)", s.frames);
    CHECK(s.seqOk, "BLE: sequence is continuous");
    size_t maxLen = 0; for (auto& f : fr) maxLen = f.size() > maxLen ? f.size() : maxLen;
    CHECK(maxLen <= 244, "BLE: no frame exceeded the limit (%zu)", maxLen);
    CHECK(s.frames == 28, "BLE at limit 244: header + 26 chunks + end = 28 frames (got %d)", s.frames);
    auto usb = usbFrames(Serial.out); Shot u = assemble(usb, 2);
    CHECK(u.ok && u.data == s.data, "BLE and USB sent the same data"); }

  // ---- 5) gap between shots: 0.5 s after the last one is discarded, 1.2 s passes ----
  { std::vector<uint8_t> c = {NDH_CMD_GAP, 0, 0}; ndh_put_u16(&c[1], 1000); usbCmd(c); }
  runUntil(g_now_us / 1e6 + 2.0);
  clearOut();
  { const double t = g_now_us / 1e6 + 1.0;
    clickAt(t, 7.0, 250);
    clickAt(t + 0.5, 7.0, 250);                                   // too soon (gap 1.0 s)
    runUntil(t + 0.9);
    CHECK(shotCounter == 3, "second click within 1 s was discarded (shotCounter=%u)", shotCounter);
    clickAt(t + 1.6, 7.0, 250);
    runUntil(t + 2.4);
    CHECK(shotCounter == 4, "a click 1.6 s after the last one passes (shotCounter=%u)", shotCounter); }

  // shorten the gap to 300 ms with command 0x05; then a second click after 0.45 s passes
  clearOut();
  { std::vector<uint8_t> c = {NDH_CMD_GAP, 0, 0}; ndh_put_u16(&c[1], 300); usbCmd(c);
    runUntil(g_now_us / 1e6 + 0.3);
    CHECK(gapMs == 300, "gap set to 300 ms");
    const double t = g_now_us / 1e6 + 1.5;
    clickAt(t, 7.0, 250);
    clickAt(t + 0.45, 7.0, 250);
    runUntil(t + 3.0);
    CHECK(shotCounter == 6, "two clicks 0.45 s apart with a 0.3 s gap (shotCounter=%u)", shotCounter);
    auto fr = usbFrames(Serial.out);
    Shot a = assemble(fr, 5), b = assemble(fr, 6);
    CHECK(a.ok && a.crcOk && b.ok && b.crcOk, "both fast shots sent and CRC matches");
    CHECK(b.tMs - a.tMs >= 430 && b.tMs - a.tMs <= 470, "time between them %u ms", b.tMs - a.tMs); }
  { std::vector<uint8_t> c = {NDH_CMD_GAP, 0, 0}; ndh_put_u16(&c[1], 1000); usbCmd(c); }
  runUntil(g_now_us / 1e6 + 2.0);

  // ---- 6) rejection: shock without sound, shock after motion, weak shock ----
  { const uint32_t before = shotCounter;
    const double t = g_now_us / 1e6 + 1.0;
    clickAt(t, 7.0, 10);                                          // a tap: sound below the threshold
    runUntil(t + 0.8);
    CHECK(shotCounter == before, "a shock without sound was not counted");
    CHECK(stRejMic >= 1, "counter of discarded without sound");
    const double t2 = g_now_us / 1e6 + 1.0;
    clickAt(t2 + 0.1, 1.2, 250);                                  // below the 2 g threshold
    runUntil(t2 + 0.8);
    CHECK(shotCounter == before, "a shock below 2 g was not counted");
    // motion 300 ms before the shock, stillness condition enabled with command 0x09
    usbCmd({NDH_CMD_STILL, 1}); runUntil(g_now_us / 1e6 + 0.3);
    CHECK(stillOn, "stillness condition enabled");
    const double t3 = g_now_us / 1e6 + 2.0;
    g_motion.push_back({kAt(t3 - 0.45), kAt(t3 - 0.25)});
    clickAt(t3, 7.0, 250);
    runUntil(t3 + 1.0);
    CHECK(shotCounter == before, "a shock after motion was not counted (stillness before)");
    CHECK(stRejMove >= 1, "counter of discarded due to motion");
    // disable the stillness condition with command 0x09
    usbCmd({NDH_CMD_STILL, 0});
    runUntil(g_now_us / 1e6 + 0.3);
    CHECK(!stillOn, "stillness condition disabled");
    g_motion.clear();
    const double t4 = g_now_us / 1e6 + 2.5;
    g_motion.push_back({kAt(t4 - 0.45), kAt(t4 - 0.25)});
    clickAt(t4, 7.0, 250);
    runUntil(t4 + 1.0);
    CHECK(shotCounter == before + 1, "without the stillness condition a shot after motion is captured (%u)", shotCounter);
    g_motion.clear(); }

  // ---- 7) shot resend (0x08) over BLE and USB, unknown shot ----
  clearOut();
  { const uint16_t last = shotCounter;
    std::vector<uint8_t> c = {NDH_CMD_RESEND, 0, 0}; ndh_put_u16(&c[1], last - 1);
    bleCmd(c);
    runUntil(g_now_us / 1e6 + 1.5);
    Shot s = assemble(bleFrames(), last - 1);
    CHECK(s.ok && s.crcOk, "BLE: resend of shot %u", last - 1);
    // unknown
    clearOut();
    ndh_put_u16(&c[1], 999);
    usbCmd(c);
    runUntil(g_now_us / 1e6 + 0.5);
    bool e4 = false; for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_ERROR && f[2] == NDH_ERR_UNKNOWN_SHOT) e4 = true;
    CHECK(e4, "ERROR 4 for an unknown id");
    // a shot that has already been overwritten (id 1 after more than 6 shots)
    clearOut();
    ndh_put_u16(&c[1], 1);
    usbCmd(c);
    runUntil(g_now_us / 1e6 + 0.5);
    e4 = false; for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_ERROR && f[2] == NDH_ERR_UNKNOWN_SHOT) e4 = true;
    CHECK(e4, "ERROR 4 for a shot overwritten by newer ones (RAM holds only the last %d)", SLOTS);
    CHECK(shotsInRam() == SLOTS, "%u shots in RAM", shotsInRam()); }

  // ---- 8) settings by commands and saving to Preferences ----
  clearOut();
  { std::vector<uint8_t> c = {NDH_CMD_JERK, 0, 0, 0, 0}; ndh_put_f32(&c[1], 3.5f); bleCmd(c);
    std::vector<uint8_t> m = {NDH_CMD_MIC, 0, 0}; ndh_put_u16(&m[1], 150); bleCmd(m);
    runUntil(g_now_us / 1e6 + 3.0);
    CHECK(jerkG == 3.5f && micMin == 150, "thresholds set");
    float j = 0; memcpy(&j, g_prefs["jerk"].data(), 4);
    CHECK(j == 3.5f, "shock threshold saved to Preferences");
    CHECK(g_prefs["mic"].size() == 2, "sound threshold saved");
    ndh_put_f32(&c[1], NAN); bleCmd(c); ndh_put_f32(&c[1], 100.0f); bleCmd(c);
    runUntil(g_now_us / 1e6 + 0.3);
    CHECK(jerkG == 3.5f, "NaN and a nonsensical threshold are ignored");
    auto fr = bleFrames(); bool st = false; for (auto& f : fr) if (f[0] == NDH_T_STATUS) { st = true; CHECK(ndh_get_f32(&f[4]) == 3.5f && ndh_get_u16(&f[8]) == 150, "STATUS carries the new thresholds"); }
    CHECK(st, "STATUS arrived after changing thresholds");
    usbCmd({NDH_CMD_GAP, 0x10, 0x00}); runUntil(g_now_us / 1e6 + 0.2);
    CHECK(gapMs == 300, "gap is clamped to the 300 ms minimum (%u)", gapMs);
    // restore thresholds
    std::vector<uint8_t> d = {NDH_CMD_JERK, 0, 0, 0, 0}; ndh_put_f32(&d[1], 2.0f); bleCmd(d);
    std::vector<uint8_t> e = {NDH_CMD_MIC, 0, 0}; ndh_put_u16(&e[1], 120); bleCmd(e);
    std::vector<uint8_t> g = {NDH_CMD_GAP, 0, 0}; ndh_put_u16(&g[1], 1000); bleCmd(g);
    runUntil(g_now_us / 1e6 + 3.0); }

  // ---- 9) dropped samples (delayed loop) are filled in, the shot is still captured ----
  clearOut();
  { const uint32_t drop0 = stDropped;
    const double t = g_now_us / 1e6 + 1.0;
    runUntil(t - 0.2);
    for (int i = 0; i < 20; i++) { g_now_us += 6000; step(); }  // about 5 ms delay several times
    CHECK(stDropped > drop0, "dropped samples were counted (%lu)", (unsigned long)(stDropped - drop0));
    const double tc = g_now_us / 1e6 + 1.0;
    clickAt(tc, 7.0, 250);
    runUntil(tc + 1.2);
    CHECK(shotCounter >= 1, "shot after delays");
    Shot s = assemble(usbFrames(Serial.out));
    CHECK(s.ok && s.crcOk && s.rate10 >= 4100 && s.rate10 <= 4220, "window after dropped samples, rate10=%u", s.rate10); }

  // ---- 10) zeroing on request and failure when moving ----
  clearOut();
  usbCmd({NDH_CMD_ZERO});
  runUntil(g_now_us / 1e6 + 2.6);
  { bool st = false; for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_STATUS) st = true; CHECK(st, "STATUS arrived after zeroing"); }
  clearOut();
  { const double t = g_now_us / 1e6;
    usbCmd({NDH_CMD_ZERO});
    g_motion.push_back({kAt(t + 0.5), kAt(t + 0.7)});
    runUntil(t + 2.6);
    bool e2 = false; for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_ERROR && f[2] == NDH_ERR_ZERO) e2 = true;
    CHECK(e2, "zeroing with motion reports ERROR 2");
    g_motion.clear(); runUntil(g_now_us / 1e6 + 3.0); CHECK(zeroOk, "zero is regained after stillness"); }

  // ---- 11) live stream ----
  clearOut();
  usbCmd({NDH_CMD_LIVE, 1});
  runUntil(g_now_us / 1e6 + 1.0);
  { int n = countType(usbFrames(Serial.out), NDH_T_LIVE); CHECK(n >= 10 && n <= 14, "LIVE frames per second: %d (expected ~13)", n); }
  usbCmd({NDH_CMD_LIVE, 0}); runUntil(g_now_us / 1e6 + 0.3);
  clearOut(); runUntil(g_now_us / 1e6 + 0.5);
  CHECK(countType(usbFrames(Serial.out), NDH_T_LIVE) == 0, "LIVE stops sending after being turned off");

  // ---- 12) text commands do not break F: lines ----
  clearOut();
  { const double t = g_now_us / 1e6 + 0.5;
    clickAt(t + 0.5, 7.0, 250);
    runUntil(t + 0.55);
    Serial.feed("s\n"); Serial.feed("d\n"); Serial.feed("?\n");
    runUntil(t + 2.5);
    int bad = 0; auto fr = usbFrames(Serial.out, &bad);
    CHECK(bad == 0, "text output during sending did not break F: lines");
    Shot s = assemble(fr);
    CHECK(s.ok && s.crcOk, "the shot arrived complete despite text commands");
    CHECK(Serial.out.find("status: fw=") != std::string::npos, "text status output works"); }

  // text without a line end (Serial Monitor "No line ending") runs after a moment of silence
  clearOut();
  Serial.feed("s");
  runUntil(g_now_us / 1e6 + 0.3);
  CHECK(Serial.out.find("status: fw=") != std::string::npos, "text command without a line end was executed");
  // a C: line split by a pause must not be processed in parts
  clearOut();
  { usbCmd({NDH_CMD_STILL, 1}); runUntil(g_now_us / 1e6 + 0.3); clearOut();
    const std::vector<uint8_t> c = {NDH_CMD_STILL, 0};
    char b64[16]; ndh_b64_encode(c.data(), c.size(), b64);
    Serial.feed("C:"); runUntil(g_now_us / 1e6 + 0.2);
    CHECK(stillOn, "half a C: line did nothing");
    Serial.feed(std::string(b64) + "\n"); runUntil(g_now_us / 1e6 + 0.3);
    CHECK(!stillOn, "C: line was executed once complete");
  }

  // ---- 13) USB not being read: sending does not block sampling ----
  { clearOut();
    Serial.pending = 100000;                                      // the "UART" reads nothing
    Serial.lastDrainUs = g_now_us;
    const uint64_t d0 = stDropped;
    const double t = g_now_us / 1e6 + 1.0;
    clickAt(t, 7.0, 250);
    runUntil(t + 1.2);
    CHECK(stDropped - d0 < 3, "sampling runs even when USB reads nothing (dropped %lu)", (unsigned long)(stDropped - d0));
    Serial.pending = 0; runUntil(g_now_us / 1e6 + 3.0); }

  // ---- 14) IMU error: ERROR 1 and recovery ----
  clearOut();
  g_imu.whoamiOk = false; g_imu.i2cFailRemaining = 200;
  runUntil(g_now_us / 1e6 + 0.5);
  CHECK(!imuOk, "IMU marked as not working");
  CHECK(g_led == LOW || g_led == HIGH, "LED blinks");
  g_imu.whoamiOk = true; g_imu.i2cFailRemaining = 0;
  runUntil(g_now_us / 1e6 + 3.0);
  CHECK(imuOk, "IMU runs again after recovery");
  { bool e1 = false; for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_ERROR && f[2] == NDH_ERR_IMU) e1 = true; CHECK(e1, "ERROR 1 sent"); }

  // ---- 15) BLE with a small MTU: nothing is sent, the board tries to raise the MTU ----
  clearOut();
  g_bleMaxValue = 20; g_bleMtu = 23; g_mtuRequests = 0;
  { const double t = g_now_us / 1e6 + 6.0;
    clickAt(t - 4.0, 7.0, 250);
    runUntil(t);
    CHECK(g_mtuRequests >= 2, "the board asked for a higher MTU (%d)", g_mtuRequests);
    CHECK(bleFrames().size() == 0 || bleFrames()[0].size() <= 20, "at a 20 B limit nothing large is sent"); }
  g_bleMaxValue = 244; g_bleMtu = 247;
  runUntil(g_now_us / 1e6 + 2.0);

  // ---- 15b) STATUS (35 B) is sent over BLE only from a 35 B limit ----
  clearOut();
  g_bleMaxValue = 34;
  bleCmd({NDH_CMD_STATUS});
  runUntil(g_now_us / 1e6 + 0.3);
  CHECK(countType(bleFrames(), NDH_T_STATUS) == 0, "at a 34 B limit STATUS (35 B) is not sent");
  g_bleMaxValue = 35;
  runUntil(g_now_us / 1e6 + 0.3);
  { auto fr = bleFrames();
    CHECK(countType(fr, NDH_T_STATUS) == 1, "at a 35 B limit STATUS is sent");
    for (auto& f : fr) if (f[0] == NDH_T_STATUS) CHECK(f.size() == 35, "BLE STATUS is 35 B"); }
  g_bleMaxValue = 244;
  runUntil(g_now_us / 1e6 + 1.0);

  // ---- 16) POWER_OFF (0x0A, magic 0xA5): System OFF is only a mock here (SimPowerOff), not verified on the board ----
  runUntil(g_now_us / 1e6 + 3.0);
  simWake(true);
  // 16a) wrong or missing parameter = ignore (USB and BLE)
  usbCmd({NDH_CMD_POWEROFF, 0x00});
  usbCmd({NDH_CMD_POWEROFF, 0xA4});
  usbCmd({NDH_CMD_POWEROFF});
  bleCmd({NDH_CMD_POWEROFF, 0x5A});
  bleCmd({NDH_CMD_POWEROFF});
  bleCmd({NDH_CMD_POWEROFF, 0xFF});
  { const bool off = runUntilOff(1.0);
    CHECK(!off && g_systemOffCount == 0, "wrong/missing parameter: the board did not power off");
    CHECK(!powerOffReq, "wrong/missing parameter: no power-off request");
    CHECK(g_bleDisconnectCalls == 0 && g_bleConnected, "wrong parameter: BLE stayed connected"); }

  // 16b) correct magic over BLE, pending (unsaved) settings, client connected
  CHECK(g_prefs["jerk"].size() == 4, "Preferences holds the shock threshold before power-off");
  { float j0 = 0; memcpy(&j0, g_prefs["jerk"].data(), 4);
    CHECK(j0 == 2.0f, "the stored threshold is 2.0 before power-off (%.2f)", j0);
    const double tcmd = g_now_us / 1e6;
    std::vector<uint8_t> c = {NDH_CMD_JERK, 0, 0, 0, 0}; ndh_put_f32(&c[1], 3.0f); bleCmd(c);
    bleCmd({NDH_CMD_POWEROFF, NDH_POWEROFF_MAGIC});
    const bool off = runUntilOff(3.0);
    CHECK(off && g_systemOffCount == 1, "correct magic: the board entered System OFF (%d)", g_systemOffCount);
    CHECK(g_now_us / 1e6 - tcmd < 1.5, "power-off came at once, not after the 2 s save delay (%.2f s)", g_now_us / 1e6 - tcmd);
    float j1 = 0; memcpy(&j1, g_prefs["jerk"].data(), 4);
    CHECK(j1 == 3.0f && !prefsDirty, "pending settings were saved to Preferences before power-off (%.2f)", j1);
    CHECK(g_bleDisconnectCalls == 1 && !g_bleConnected, "BLE client was disconnected");
    CHECK(!g_bleRestartOnDisc && g_bleAdvStops >= 1, "advertising stopped and does not restart");
    CHECK(g_micStops == 1, "microphone stopped");
    CHECK(g_imuMicEnableCalls >= 1 && !g_imuMicEnabled, "IMU/microphone power off");
    CHECK(g_led == HIGH, "LED off (active-low = HIGH)");
    CHECK((g_nrf_p0.PIN_CNF[0] & GPIO_PIN_CNF_SENSE_Msk) == (GPIO_PIN_CNF_SENSE_Low << GPIO_PIN_CNF_SENSE_Pos),
          "USER button (P0.00) has SENSE low for wake-up");
    // "wake-up" = a new start: settings are loaded from Preferences
    jerkG = 2.0f; loadSettings();
    CHECK(jerkG == 3.0f, "settings are loaded from Preferences after wake-up (%.2f)", jerkG);
    std::vector<uint8_t> d = {NDH_CMD_JERK, 0, 0, 0, 0}; ndh_put_f32(&d[1], 2.0f); bleCmd(d);
    simWake(true);
    runUntil(g_now_us / 1e6 + 3.0); }

  // 16c) a click in progress: power-off waits for the capture to end and the shot to be sent
  clearOut();
  simWake(true);
  { const uint16_t before = shotCounter;
    const double t = g_now_us / 1e6 + 1.0;
    clickAt(t, 7.0, 250);
    runUntil(t + 0.1);
    CHECK(capturing, "shot capture in progress");
    bleCmd({NDH_CMD_POWEROFF, NDH_POWEROFF_MAGIC});
    bool off = runUntilOff(0.08);                                  // up to t + 0.18 s: the capture ends only at t + 0.25 s
    CHECK(!off && g_systemOffCount == 0 && capturing, "power-off is deferred while capturing");
    CHECK(powerOffReq, "power-off request is pending");
    off = runUntilOff(3.0);
    CHECK(off && g_systemOffCount == 1, "the board powered off after the capture finished");
    CHECK(shotCounter == before + 1 && shotsInRam() >= 1, "the shot was captured and stored (shotCounter=%u)", shotCounter);
    Shot s = assemble(bleFramesInclQueue(), shotCounter);
    CHECK(s.ok && s.crcOk && s.seqOk, "the last shot was sent completely before power-off (BLE, CRC matches)");
    CHECK(g_bleDisconnectCalls == 1, "BLE disconnected only after sending"); }

  // 16d) USB only (BLE not connected), text command 'v', the USER button is being held
  clearOut();
  simWake(false);
  runUntil(g_now_us / 1e6 + 2.0);
  Serial.feed("?\n");
  runUntil(g_now_us / 1e6 + 0.3);
  CHECK(Serial.out.find("v=POWER OFF") != std::string::npos, "help mentions command v");
  { g_buttonLowUntilUs = g_now_us + 500000;
    const uint64_t tHeld = g_buttonLowUntilUs;
    Serial.feed("v\n");
    const bool off = runUntilOff(3.0);
    CHECK(off && g_systemOffCount == 1, "USB: 'v' powers off even without BLE (nothing hangs)");
    CHECK(g_bleDisconnectCalls == 0, "without a BLE connection nothing is disconnected");
    CHECK(g_now_us >= tHeld, "waits for button release before System OFF");
    CHECK((g_nrf_p0.PIN_CNF[0] & GPIO_PIN_CNF_SENSE_Msk) != 0, "SENSE set even after the button was held");
    CHECK(Serial.out.find("Powering off (System OFF)") != std::string::npos, "power-off was logged on USB"); }

  // 16e) a C: command from USB (Web Serial) with magic works the same
  clearOut();
  simWake(false);
  runUntil(g_now_us / 1e6 + 1.0);
  usbCmd({NDH_CMD_POWEROFF, NDH_POWEROFF_MAGIC});
  CHECK(runUntilOff(3.0) && g_systemOffCount == 1, "USB C: with magic 0xA5 powers off the board");
  simWake(true);

  printf("%d checks passed, %d failed\n", g_ok, g_fail);
  printf(g_fail == 0 ? "RESULT: OK\n" : "RESULT: FAIL\n");
  return g_fail == 0 ? 0 : 1;
}
