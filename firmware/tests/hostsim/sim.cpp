// Host simulace firmwaru NDH_Zenit.ino (bez desky): maketa Arduino jadra + simulovany IMU a mikrofon.
// Zkousi LOGIKU skece: detekci, okno 520 vzorku, odesilani po kusech pres USB i BLE, CRC, prikazy.
// NEZKOUSI skutecny hardware ani skutecne API jadra (viz docs/FIRMWARE.md).
//
// Spusteni (z korene balicku):
//   g++ -std=c++17 -O1 -Wall -Wno-unused-function -Ifirmware/tests/hostsim -o /tmp/hostsim firmware/tests/hostsim/sim.cpp && /tmp/hostsim
// Volitelne: /tmp/hostsim vystup.txt ulozi USB vystup prvniho vystrelu; rozbor: python3 firmware/tests/decode_usb_log.py vystup.txt
#include "../../NDH_Zenit/NDH_Zenit.ino"
#include <vector>
#include <string>
#include <sstream>

static int g_fail = 0, g_ok = 0;
#define CHECK(cond, ...) do { if (cond) g_ok++; else { g_fail++; printf("CHYBA: "); printf(__VA_ARGS__); printf("  [radek %d]\n", __LINE__); } } while (0)

// ---------- scenar ----------
struct Click { int64_t k; double g; };
static std::vector<Click> g_clicks;
static std::vector<std::pair<int64_t, int64_t>> g_motion;       // okna pohybu (indexy vzorku)
static int16_t g_baseA[3] = {0, 0, 4098};                         // 1 g na ose z
static int16_t g_baseG[3] = {120, -80, 40};                       // bias gyra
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

static uint32_t g_shot1TMs = 0;       // tMs z SHOT_HEADER prvniho vystrelu (pro porovnani se STATUS uptime)

static void step(uint32_t us = 150) { g_now_us += us; bleAdvance(); loop(); }
static void runUntil(double sec, uint32_t us = 150) { while (g_now_us < (uint64_t)(sec * 1e6)) step(us); }

// ---------- rozbor vystupu ----------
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
      bad++;                                                      // F: radek rozbity textem
    }
  }
  if (badLines) *badLines = bad;
  return fr;
}

struct Shot { bool ok = false; uint16_t id = 0, n = 0, t0 = 0, rate10 = 0; float peakJerk = 0; uint16_t peakMic = 0; uint32_t tMs = 0;
              float bias[3]; float axis[3]; uint8_t fw[3]; Bytes data; uint16_t crcEnd = 0; bool crcOk = false; bool seqOk = true; int frames = 0; };

// slozi prvni uplny vystrel s danym id (0 = jakykoli) z posloupnosti ramcu, kontroluje poradi a offsety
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
// co se poslalo + co jeste cekalo ve fronte jadra (pri vypnuti pocitame i to, viz docs/FIRMWARE.md)
static std::vector<Bytes> bleFramesInclQueue() {
  std::vector<Bytes> v(g_bleSent.begin(), g_bleSent.end());
  v.insert(v.end(), g_bleQueue.begin(), g_bleQueue.end());
  return v;
}
// bezi simulaci; vrati true, kdyz skec vstoupil do System OFF (maketa vyhodi SimPowerOff)
static bool runUntilOff(double sec) {
  try { runUntil(g_now_us / 1e6 + sec); } catch (const SimPowerOff&) { return true; }
  return false;
}
// po "probuzeni": deska by nabehla znovu; tady jen vynulujeme priznaky a pocitadla maket
static void simWake(bool bleConnected) {
  powerOffReq = false;
  g_systemOffCount = 0; g_micStops = 0; g_bleDisconnectCalls = 0; g_bleAdvStops = 0;
  g_bleRestartOnDisc = true; g_imuMicEnabled = true; g_imuMicEnableCalls = 0; g_buttonLowUntilUs = 0;
  g_nrf_p0.PIN_CNF[0] = 0;
  g_bleConnected = bleConnected; g_bleNotifyEnabled = bleConnected;
}
static void clearOut() { Serial.out.clear(); g_bleSent.clear(); g_bleQueue.clear(); }
static void bleCmd(const std::vector<uint8_t>& c) {
  // jako zapis do Control: zavola write callback (ten jen zarazuje do fronty)
  std::vector<uint8_t> b = c;
  onCtrlWrite(0, &chCtrl, b.data(), (uint16_t)b.size());
}
static void usbCmd(const std::vector<uint8_t>& c) {
  char b64[40];
  ndh_b64_encode(c.data(), c.size(), b64);
  Serial.feed(std::string("C:") + b64 + "\n");
}

int main(int argc, char** argv) {
  printf("NDH_Zenit host simulace (logika skece na pocitaci, ne na desce)\n");
  g_imu.gen = gen;
  g_mic.amp = micAmp;
  g_bleConnected = false;

  // stare ulozene nastaveni z 0.2.0 (bez "rev") se nesmi prevzit
  { const uint16_t m = 100, g = 1000; const uint8_t st = 1;
    g_prefs["mic"].assign((const uint8_t*)&m, (const uint8_t*)&m + 2);
    g_prefs["gap"].assign((const uint8_t*)&g, (const uint8_t*)&g + 2);
    g_prefs["still"].assign(&st, &st + 1); }
  setup();
  CHECK(jerkG == 2.0f && micMin == 120 && gapMs == 300 && !stillOn, "vychozi prahy 0.3.0, stare ulozene zahozeny");
  CHECK(imuOk, "IMU po startu");
  CHECK(bleOk, "BLE po startu");

  // ---- 1) start: nula gyra za ~2 s, USB poslal STATUS ----
  runUntil(3.0);
  CHECK(zeroOk, "nula gyra po 3 s klidu");
  CHECK(fabsf(zero[0] - 120.0f) < 3 && fabsf(zero[1] + 80.0f) < 3, "nula gyra = bias (%.1f, %.1f)", zero[0], zero[1]);
  { int bad = 0; auto fr = usbFrames(Serial.out, &bad);
    CHECK(bad == 0, "F: radky nejsou rozbite textem");
    CHECK(countType(fr, NDH_T_STATUS) >= 1, "USB STATUS po startu");
    CHECK(g_led == HIGH || g_led == LOW, "LED nastavena"); }
  CHECK(g_led == LOW, "LED svieti dokud neni zkalibrovana osa hlavne (active-low)");

  // ---- 2) kalibrace osy hlavne: hlaven dolu = akcelerometr meri +x ----
  g_baseA[0] = 4098; g_baseA[1] = 0; g_baseA[2] = 0;
  clearOut();
  usbCmd({NDH_CMD_BARREL});
  runUntil(g_now_us / 1e6 + 1.6);
  CHECK(barrelOk, "osa hlavne zkalibrovana");
  CHECK(fabsf(barrel[0] + 1.0f) < 0.01f && fabsf(barrel[1]) < 0.01f, "osa hlavne = -x (%.3f %.3f %.3f)", barrel[0], barrel[1], barrel[2]);
  CHECK(g_prefs.count("barrel") && g_prefs["barrel"].size() == 12, "osa hlavne ulozena do Preferences");
  { auto fr = usbFrames(Serial.out); CHECK(countType(fr, NDH_T_STATUS) >= 1, "STATUS po kalibraci");
    for (auto& f : fr) if (f[0] == NDH_T_STATUS) { CHECK((f[3] & 3) == 3, "STATUS: kalibrace bit0+bit1"); } }
  g_baseA[0] = 0; g_baseA[2] = 4098;                              // zpet do "mireni"
  runUntil(g_now_us / 1e6 + 1.0);
  CHECK(g_led == HIGH, "LED zhasla po nule i ose hlavne");

  // kalibrace v pohybu musi selhat
  clearOut();
  { const double t = g_now_us / 1e6;
    g_baseA[0] = 4098;
    usbCmd({NDH_CMD_BARREL});
    // v poloviny kalibrace se hodnota zrychleni zmeni o 0,6 g
    runUntil(t + 0.5); g_baseA[0] = 6500; runUntil(t + 1.6);
    g_baseA[0] = 0; g_baseA[2] = 4098; runUntil(g_now_us / 1e6 + 2.5);
    auto fr = usbFrames(Serial.out);
    bool err3 = false; for (auto& f : fr) if (f[0] == NDH_T_ERROR && f[2] == NDH_ERR_BARREL) err3 = true;
    CHECK(err3, "kalibrace s pohybem hlasi ERROR 3");
    CHECK(fabsf(barrel[0] + 1.0f) < 0.01f, "osa po neuspesne kalibraci zustala puvodni"); }

  // ---- 3) cvaknuti: prvni vystrel ----
  clearOut();
  g_bleConnected = true; g_bleNotifyEnabled = false;
  const double t1 = g_now_us / 1e6 + 1.0;
  clickAt(t1, 7.0, 250);
  runUntil(t1 + 1.8);
  CHECK(shotCounter == 1, "zachycen 1 vystrel (shotCounter=%u)", shotCounter);
  { int bad = 0; auto fr = usbFrames(Serial.out, &bad);
    CHECK(bad == 0, "F: radky pri vystrelu nejsou rozbite");
    Shot s = assemble(fr);
    CHECK(s.ok && s.crcOk, "USB: vystrel slozen, CRC sedi (kusu %d)", s.frames);
    CHECK(s.seqOk, "USB: poradi ramcu navazuje");
    CHECK(s.n == 520 && s.t0 == 415, "n=%u t0=%u", s.n, s.t0);
    CHECK(s.rate10 >= 4150 && s.rate10 <= 4170, "rate10=%u", s.rate10);
    CHECK(s.fw[0] == 0 && s.fw[1] == 3 && s.fw[2] == 0, "verze FW v hlavicce (0.3.0)");
    CHECK(fabs((double)s.tMs - t1 * 1000.0) < 20.0, "tMs v SHOT_HEADER (%u) = millis() v okamziku cvaknuti (%.0f)", s.tMs, t1 * 1000.0);
    CHECK(fabsf(s.bias[0] - 120.0f) < 3, "bias v hlavicce %.1f", s.bias[0]);
    CHECK(fabsf(s.axis[0] + 1.0f) < 0.01f, "osa hlavne v hlavicce");
    CHECK(s.peakMic >= 250 && s.peakMic <= 260, "peak zvuk %u", s.peakMic);
    CHECK(s.peakJerk > 9.0f && s.peakJerk < 11.0f, "peak ras %.2f (skok 7 g + zpetny -3 g mezi vzorky)", s.peakJerk);
    // vzorek t=0 (index 415) je prvni vzorek rázu: ax skoci o ~7 g (28689 LSB) proti 414
    const int a414 = sampleAx(s, 414), a415 = sampleAx(s, 415);
    CHECK(abs(a414) < 20 && a415 > 20000, "index 415 je ras (ax[414]=%d ax[415]=%d)", a414, a415);
    CHECK(abs(sampleAx(s, 416)) < 20000 && sampleAx(s, 416) < -5000, "index 416 = odezva (%d)", sampleAx(s, 416));
    g_shot1TMs = s.tMs;
    printf("  USB vystrel: %d ramcu, tMs=%u\n", s.frames, s.tMs); }
  CHECK(chUsb.pendN == 0 && !chUsb.busy, "USB fronta je prazdna po odeslani");
  if (argc > 1) {                                   // volitelne: ulozit USB vystup pro firmware/tests/decode_usb_log.py
    FILE* fo = fopen(argv[1], "w");
    if (fo) { fwrite(Serial.out.data(), 1, Serial.out.size(), fo); fclose(fo); printf("  USB vystup ulozen do %s\n", argv[1]); }
  }

  // ---- 3b) STATUS: uptime_ms (u32 LE na payload offsetu 29) je na stejne casove ose jako tMs z SHOT_HEADER ----
  clearOut();
  { const uint32_t m0 = millis();
    usbCmd({NDH_CMD_STATUS});
    runUntil(g_now_us / 1e6 + 0.1);
    const uint32_t m1 = millis();
    int n = 0; uint32_t up1 = 0;
    for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_STATUS) {
      n++;
      CHECK(f.size() == 35 && NDH_STATUS_FRAME == 35, "STATUS ma 35 B (je %zu)", f.size());
      const uint32_t up = ndh_get_u32(&f[2 + 29]);
      up1 = up;
      CHECK(up >= m0 && up <= m1, "uptime_ms ve STATUS (%u) je millis() pri stavbe ramce [%u..%u]", up, m0, m1);
      CHECK(up > g_shot1TMs && (up - g_shot1TMs) < 3000, "STATUS uptime a tMs vystrelu jsou na jedne ose: od vystrelu %u ms", up - g_shot1TMs);
    }
    CHECK(n == 1, "na GetStatus prisel jeden STATUS (%d)", n);
    clearOut();
    usbCmd({NDH_CMD_STATUS});
    runUntil(g_now_us / 1e6 + 0.2);
    for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_STATUS) {
      const uint32_t up = ndh_get_u32(&f[2 + 29]);
      CHECK(up > up1 && up - up1 >= 80 && up - up1 <= 130, "druhy STATUS: uptime roste s casem (+%u ms)", up - up1);
    } }

  // ---- 4) BLE: pripojeno s notifikacemi, dalsi vystrel jde i pres BLE ----
  clearOut();
  g_bleNotifyEnabled = true;
  runUntil(g_now_us / 1e6 + 0.5);                                // klient zapnul notifikace -> STATUS
  { auto fr = bleFrames(); CHECK(countType(fr, NDH_T_STATUS) == 1 && fr[0][0] == NDH_T_STATUS && fr[0][1] == 0, "BLE: po zapnuti notifikaci prijde STATUS (seq 0)"); }
  clearOut();
  const double t2 = g_now_us / 1e6 + 1.5;
  clickAt(t2, 6.5, 230);
  runUntil(t2 + 1.5);
  CHECK(shotCounter == 2, "druhy vystrel (shotCounter=%u)", shotCounter);
  { auto fr = bleFrames();
    Shot s = assemble(fr, 2);
    CHECK(s.ok && s.crcOk, "BLE: vystrel slozen, CRC sedi (%d ramcu)", s.frames);
    CHECK(s.seqOk, "BLE: poradi navazuje");
    size_t maxLen = 0; for (auto& f : fr) maxLen = f.size() > maxLen ? f.size() : maxLen;
    CHECK(maxLen <= 244, "BLE: zadny ramec neprekrocil limit (%zu)", maxLen);
    CHECK(s.frames == 28, "BLE pri limitu 244: header + 26 kusu + end = 28 ramcu (je %d)", s.frames);
    auto usb = usbFrames(Serial.out); Shot u = assemble(usb, 2);
    CHECK(u.ok && u.data == s.data, "BLE a USB poslaly stejna data"); }

  // ---- 5) odstup mezi vystrely: 0,5 s po minulem se zahodi, 1,2 s projde ----
  { std::vector<uint8_t> c = {NDH_CMD_GAP, 0, 0}; ndh_put_u16(&c[1], 1000); usbCmd(c); }
  runUntil(g_now_us / 1e6 + 2.0);
  clearOut();
  { const double t = g_now_us / 1e6 + 1.0;
    clickAt(t, 7.0, 250);
    clickAt(t + 0.5, 7.0, 250);                                   // prilis brzy (odstup 1,0 s)
    runUntil(t + 0.9);
    CHECK(shotCounter == 3, "druhy click do 1 s se zahodil (shotCounter=%u)", shotCounter);
    clickAt(t + 1.6, 7.0, 250);
    runUntil(t + 2.4);
    CHECK(shotCounter == 4, "click po 1,6 s od minuleho projde (shotCounter=%u)", shotCounter); }

  // zkraceni odstupu prikazem 0x05 na 300 ms; potom druhy click po 0,45 s projde
  clearOut();
  { std::vector<uint8_t> c = {NDH_CMD_GAP, 0, 0}; ndh_put_u16(&c[1], 300); usbCmd(c);
    runUntil(g_now_us / 1e6 + 0.3);
    CHECK(gapMs == 300, "odstup nastaven na 300 ms");
    const double t = g_now_us / 1e6 + 1.5;
    clickAt(t, 7.0, 250);
    clickAt(t + 0.45, 7.0, 250);
    runUntil(t + 3.0);
    CHECK(shotCounter == 6, "dva cvaknuti po 0,45 s pri odstupu 0,3 s (shotCounter=%u)", shotCounter);
    auto fr = usbFrames(Serial.out);
    Shot a = assemble(fr, 5), b = assemble(fr, 6);
    CHECK(a.ok && a.crcOk && b.ok && b.crcOk, "oba rychle vystrely odeslany a CRC sedi");
    CHECK(b.tMs - a.tMs >= 430 && b.tMs - a.tMs <= 470, "cas mezi nimi %u ms", b.tMs - a.tMs); }
  { std::vector<uint8_t> c = {NDH_CMD_GAP, 0, 0}; ndh_put_u16(&c[1], 1000); usbCmd(c); }
  runUntil(g_now_us / 1e6 + 2.0);

  // ---- 6) odmitnuti: ras bez zvuku, ras po pohybu, slaby ras ----
  { const uint32_t before = shotCounter;
    const double t = g_now_us / 1e6 + 1.0;
    clickAt(t, 7.0, 10);                                          // ťuknutí: zvuk pod prahem
    runUntil(t + 0.8);
    CHECK(shotCounter == before, "ras bez zvuku se nezapocital");
    CHECK(stRejMic >= 1, "pocitadlo zahozenych bez zvuku");
    const double t2 = g_now_us / 1e6 + 1.0;
    clickAt(t2 + 0.1, 1.2, 250);                                  // pod prahem 2 g
    runUntil(t2 + 0.8);
    CHECK(shotCounter == before, "ras pod prahem 2 g se nezapocital");
    // pohyb 300 ms pred razem, podminka klidu zapnuta prikazem 0x09
    usbCmd({NDH_CMD_STILL, 1}); runUntil(g_now_us / 1e6 + 0.3);
    CHECK(stillOn, "podminka klidu zapnuta");
    const double t3 = g_now_us / 1e6 + 2.0;
    g_motion.push_back({kAt(t3 - 0.45), kAt(t3 - 0.25)});
    clickAt(t3, 7.0, 250);
    runUntil(t3 + 1.0);
    CHECK(shotCounter == before, "ras po pohybu se nezapocital (klid pred)");
    CHECK(stRejMove >= 1, "pocitadlo zahozenych kvuli pohybu");
    // vypnuti podminky klidu prikazem 0x09
    usbCmd({NDH_CMD_STILL, 0});
    runUntil(g_now_us / 1e6 + 0.3);
    CHECK(!stillOn, "podminka klidu vypnuta");
    g_motion.clear();
    const double t4 = g_now_us / 1e6 + 2.5;
    g_motion.push_back({kAt(t4 - 0.45), kAt(t4 - 0.25)});
    clickAt(t4, 7.0, 250);
    runUntil(t4 + 1.0);
    CHECK(shotCounter == before + 1, "bez podminky klidu se vystrel po pohybu zachyti (%u)", shotCounter);
    g_motion.clear(); }

  // ---- 7) opakovani vystrelu (0x08) pres BLE i USB, neznamy vystrel ----
  clearOut();
  { const uint16_t last = shotCounter;
    std::vector<uint8_t> c = {NDH_CMD_RESEND, 0, 0}; ndh_put_u16(&c[1], last - 1);
    bleCmd(c);
    runUntil(g_now_us / 1e6 + 1.5);
    Shot s = assemble(bleFrames(), last - 1);
    CHECK(s.ok && s.crcOk, "BLE: opakovani vystrelu %u", last - 1);
    // neznamy
    clearOut();
    ndh_put_u16(&c[1], 999);
    usbCmd(c);
    runUntil(g_now_us / 1e6 + 0.5);
    bool e4 = false; for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_ERROR && f[2] == NDH_ERR_UNKNOWN_SHOT) e4 = true;
    CHECK(e4, "ERROR 4 pri neznamem id");
    // vystrel, ktery uz byl prepsan (id 1 po vice nez 6 vystrelech)
    clearOut();
    ndh_put_u16(&c[1], 1);
    usbCmd(c);
    runUntil(g_now_us / 1e6 + 0.5);
    e4 = false; for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_ERROR && f[2] == NDH_ERR_UNKNOWN_SHOT) e4 = true;
    CHECK(e4, "ERROR 4 pro vystrel prepsany novejsimi (v RAM je jen poslednich %d)", SLOTS);
    CHECK(shotsInRam() == SLOTS, "v RAM je %u vystrelu", shotsInRam()); }

  // ---- 8) nastaveni prikazy a ulozeni do Preferences ----
  clearOut();
  { std::vector<uint8_t> c = {NDH_CMD_JERK, 0, 0, 0, 0}; ndh_put_f32(&c[1], 3.5f); bleCmd(c);
    std::vector<uint8_t> m = {NDH_CMD_MIC, 0, 0}; ndh_put_u16(&m[1], 150); bleCmd(m);
    runUntil(g_now_us / 1e6 + 3.0);
    CHECK(jerkG == 3.5f && micMin == 150, "prahy nastaveny");
    float j = 0; memcpy(&j, g_prefs["jerk"].data(), 4);
    CHECK(j == 3.5f, "prah razu ulozen do Preferences");
    CHECK(g_prefs["mic"].size() == 2, "prah zvuku ulozen");
    ndh_put_f32(&c[1], NAN); bleCmd(c); ndh_put_f32(&c[1], 100.0f); bleCmd(c);
    runUntil(g_now_us / 1e6 + 0.3);
    CHECK(jerkG == 3.5f, "NaN a nesmyslny prah se ignoruje");
    auto fr = bleFrames(); bool st = false; for (auto& f : fr) if (f[0] == NDH_T_STATUS) { st = true; CHECK(ndh_get_f32(&f[4]) == 3.5f && ndh_get_u16(&f[8]) == 150, "STATUS nese nove prahy"); }
    CHECK(st, "po zmene prahu prisel STATUS");
    usbCmd({NDH_CMD_GAP, 0x10, 0x00}); runUntil(g_now_us / 1e6 + 0.2);
    CHECK(gapMs == 300, "odstup se orizne na minimum 300 ms (%u)", gapMs);
    // vratit prahy
    std::vector<uint8_t> d = {NDH_CMD_JERK, 0, 0, 0, 0}; ndh_put_f32(&d[1], 2.0f); bleCmd(d);
    std::vector<uint8_t> e = {NDH_CMD_MIC, 0, 0}; ndh_put_u16(&e[1], 120); bleCmd(e);
    std::vector<uint8_t> g = {NDH_CMD_GAP, 0, 0}; ndh_put_u16(&g[1], 1000); bleCmd(g);
    runUntil(g_now_us / 1e6 + 3.0); }

  // ---- 9) vypadle vzorky (zdrzena smycka) se dopocitaji, vystrel se presto zachyti ----
  clearOut();
  { const uint32_t drop0 = stDropped;
    const double t = g_now_us / 1e6 + 1.0;
    runUntil(t - 0.2);
    for (int i = 0; i < 20; i++) { g_now_us += 6000; step(); }  // cca 5 ms zdrzeni vickrat
    CHECK(stDropped > drop0, "vypadle vzorky se spocitaly (%lu)", (unsigned long)(stDropped - drop0));
    const double tc = g_now_us / 1e6 + 1.0;
    clickAt(tc, 7.0, 250);
    runUntil(tc + 1.2);
    CHECK(shotCounter >= 1, "vystrel po zdrzenich");
    Shot s = assemble(usbFrames(Serial.out));
    CHECK(s.ok && s.crcOk && s.rate10 >= 4100 && s.rate10 <= 4220, "okno po vypadlych vzorcich, rate10=%u", s.rate10); }

  // ---- 10) nulovani na pokyn a selhani pri pohybu ----
  clearOut();
  usbCmd({NDH_CMD_ZERO});
  runUntil(g_now_us / 1e6 + 2.6);
  { bool st = false; for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_STATUS) st = true; CHECK(st, "po nulovani prisel STATUS"); }
  clearOut();
  { const double t = g_now_us / 1e6;
    usbCmd({NDH_CMD_ZERO});
    g_motion.push_back({kAt(t + 0.5), kAt(t + 0.7)});
    runUntil(t + 2.6);
    bool e2 = false; for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_ERROR && f[2] == NDH_ERR_ZERO) e2 = true;
    CHECK(e2, "nulovani s pohybem hlasi ERROR 2");
    g_motion.clear(); runUntil(g_now_us / 1e6 + 3.0); CHECK(zeroOk, "nula se po klidu znovu ziska"); }

  // ---- 11) zivy prenos ----
  clearOut();
  usbCmd({NDH_CMD_LIVE, 1});
  runUntil(g_now_us / 1e6 + 1.0);
  { int n = countType(usbFrames(Serial.out), NDH_T_LIVE); CHECK(n >= 10 && n <= 14, "LIVE ramcu za sekundu: %d (cekano ~13)", n); }
  usbCmd({NDH_CMD_LIVE, 0}); runUntil(g_now_us / 1e6 + 0.3);
  clearOut(); runUntil(g_now_us / 1e6 + 0.5);
  CHECK(countType(usbFrames(Serial.out), NDH_T_LIVE) == 0, "LIVE po vypnuti neposila");

  // ---- 12) textove prikazy nerozbiji F: radky ----
  clearOut();
  { const double t = g_now_us / 1e6 + 0.5;
    clickAt(t + 0.5, 7.0, 250);
    runUntil(t + 0.55);
    Serial.feed("s\n"); Serial.feed("d\n"); Serial.feed("?\n");
    runUntil(t + 2.5);
    int bad = 0; auto fr = usbFrames(Serial.out, &bad);
    CHECK(bad == 0, "textove vypisy behem odesilani nerozbily F: radky");
    Shot s = assemble(fr);
    CHECK(s.ok && s.crcOk, "vystrel dorazil cely i pri textovych prikazech");
    CHECK(Serial.out.find("stav: fw=") != std::string::npos, "textovy vypis stavu funguje"); }

  // text bez konce radku (Serial Monitor "No line ending") se provede po chvili ticha
  clearOut();
  Serial.feed("s");
  runUntil(g_now_us / 1e6 + 0.3);
  CHECK(Serial.out.find("stav: fw=") != std::string::npos, "textovy prikaz bez konce radku se provedl");
  // radek C: rozdeleny pauzou se nesmi zpracovat po castech
  clearOut();
  { usbCmd({NDH_CMD_STILL, 1}); runUntil(g_now_us / 1e6 + 0.3); clearOut();
    const std::vector<uint8_t> c = {NDH_CMD_STILL, 0};
    char b64[16]; ndh_b64_encode(c.data(), c.size(), b64);
    Serial.feed("C:"); runUntil(g_now_us / 1e6 + 0.2);
    CHECK(stillOn, "polovina radku C: nic neudelala");
    Serial.feed(std::string(b64) + "\n"); runUntil(g_now_us / 1e6 + 0.3);
    CHECK(!stillOn, "radek C: po dokonceni se provedl");
  }

  // ---- 13) USB bez odberu: odesilani neblokuje vzorkovani ----
  { clearOut();
    Serial.pending = 100000;                                      // "UART" nic neodebira
    Serial.lastDrainUs = g_now_us;
    const uint64_t d0 = stDropped;
    const double t = g_now_us / 1e6 + 1.0;
    clickAt(t, 7.0, 250);
    runUntil(t + 1.2);
    CHECK(stDropped - d0 < 3, "vzorkovani bezi i kdyz USB nic neodebira (vypadlo %lu)", (unsigned long)(stDropped - d0));
    Serial.pending = 0; runUntil(g_now_us / 1e6 + 3.0); }

  // ---- 14) chyba IMU: ERROR 1 a znovu nabehne ----
  clearOut();
  g_imu.whoamiOk = false; g_imu.i2cFailRemaining = 200;
  runUntil(g_now_us / 1e6 + 0.5);
  CHECK(!imuOk, "IMU oznacena jako nefunkcni");
  CHECK(g_led == LOW || g_led == HIGH, "LED blika");
  g_imu.whoamiOk = true; g_imu.i2cFailRemaining = 0;
  runUntil(g_now_us / 1e6 + 3.0);
  CHECK(imuOk, "IMU po obnoveni znovu bezi");
  { bool e1 = false; for (auto& f : usbFrames(Serial.out)) if (f[0] == NDH_T_ERROR && f[2] == NDH_ERR_IMU) e1 = true; CHECK(e1, "ERROR 1 odeslan"); }

  // ---- 15) BLE s male MTU: nic se neposila, deska zkusi MTU zvysit ----
  clearOut();
  g_bleMaxValue = 20; g_bleMtu = 23; g_mtuRequests = 0;
  { const double t = g_now_us / 1e6 + 6.0;
    clickAt(t - 4.0, 7.0, 250);
    runUntil(t);
    CHECK(g_mtuRequests >= 2, "deska pozadala o vyssi MTU (%d)", g_mtuRequests);
    CHECK(bleFrames().size() == 0 || bleFrames()[0].size() <= 20, "pri limitu 20 B se nic velkeho neposle"); }
  g_bleMaxValue = 244; g_bleMtu = 247;
  runUntil(g_now_us / 1e6 + 2.0);

  // ---- 15b) STATUS (35 B) se na BLE posle az od limitu 35 B ----
  clearOut();
  g_bleMaxValue = 34;
  bleCmd({NDH_CMD_STATUS});
  runUntil(g_now_us / 1e6 + 0.3);
  CHECK(countType(bleFrames(), NDH_T_STATUS) == 0, "pri limitu 34 B se STATUS (35 B) neposle");
  g_bleMaxValue = 35;
  runUntil(g_now_us / 1e6 + 0.3);
  { auto fr = bleFrames();
    CHECK(countType(fr, NDH_T_STATUS) == 1, "pri limitu 35 B se STATUS posle");
    for (auto& f : fr) if (f[0] == NDH_T_STATUS) CHECK(f.size() == 35, "BLE STATUS ma 35 B"); }
  g_bleMaxValue = 244;
  runUntil(g_now_us / 1e6 + 1.0);

  // ---- 16) POWER_OFF (0x0A, magic 0xA5): System OFF je tu jen maketa (SimPowerOff), na desce neoverene ----
  runUntil(g_now_us / 1e6 + 3.0);
  simWake(true);
  // 16a) spatny parametr nebo zadny parametr = ignorovat (USB i BLE)
  usbCmd({NDH_CMD_POWEROFF, 0x00});
  usbCmd({NDH_CMD_POWEROFF, 0xA4});
  usbCmd({NDH_CMD_POWEROFF});
  bleCmd({NDH_CMD_POWEROFF, 0x5A});
  bleCmd({NDH_CMD_POWEROFF});
  bleCmd({NDH_CMD_POWEROFF, 0xFF});
  { const bool off = runUntilOff(1.0);
    CHECK(!off && g_systemOffCount == 0, "spatny/chybejici parametr: deska se nevypnula");
    CHECK(!powerOffReq, "spatny/chybejici parametr: zadna zadost o vypnuti");
    CHECK(g_bleDisconnectCalls == 0 && g_bleConnected, "spatny parametr: BLE zustalo pripojene"); }

  // 16b) spravny magic pres BLE, cekajici (neulozene) nastaveni, pripojeny klient
  CHECK(g_prefs["jerk"].size() == 4, "pred vypnutim je v Preferences prah razu");
  { float j0 = 0; memcpy(&j0, g_prefs["jerk"].data(), 4);
    CHECK(j0 == 2.0f, "pred vypnutim je ulozeny prah 2.0 (%.2f)", j0);
    const double tcmd = g_now_us / 1e6;
    std::vector<uint8_t> c = {NDH_CMD_JERK, 0, 0, 0, 0}; ndh_put_f32(&c[1], 3.0f); bleCmd(c);
    bleCmd({NDH_CMD_POWEROFF, NDH_POWEROFF_MAGIC});
    const bool off = runUntilOff(3.0);
    CHECK(off && g_systemOffCount == 1, "spravny magic: deska vstoupila do System OFF (%d)", g_systemOffCount);
    CHECK(g_now_us / 1e6 - tcmd < 1.5, "vypnuti prislo hned, ne az po 2 s ulozeni (%.2f s)", g_now_us / 1e6 - tcmd);
    float j1 = 0; memcpy(&j1, g_prefs["jerk"].data(), 4);
    CHECK(j1 == 3.0f && !prefsDirty, "cekajici nastaveni se pred vypnutim ulozilo do Preferences (%.2f)", j1);
    CHECK(g_bleDisconnectCalls == 1 && !g_bleConnected, "BLE klient byl odpojen");
    CHECK(!g_bleRestartOnDisc && g_bleAdvStops >= 1, "reklama zastavena a nerestartuje se");
    CHECK(g_micStops == 1, "mikrofon zastaven");
    CHECK(g_imuMicEnableCalls >= 1 && !g_imuMicEnabled, "napajeni IMU/mikrofonu vypnuto");
    CHECK(g_led == HIGH, "LED zhasnuta (active-low = HIGH)");
    CHECK((g_nrf_p0.PIN_CNF[0] & GPIO_PIN_CNF_SENSE_Msk) == (GPIO_PIN_CNF_SENSE_Low << GPIO_PIN_CNF_SENSE_Pos),
          "tlacitko USER (P0.00) ma SENSE low pro probuzeni");
    // "probuzeni" = novy start: nastaveni se nacte z Preferences
    jerkG = 2.0f; loadSettings();
    CHECK(jerkG == 3.0f, "po probuzeni se nastaveni nacte z Preferences (%.2f)", jerkG);
    std::vector<uint8_t> d = {NDH_CMD_JERK, 0, 0, 0, 0}; ndh_put_f32(&d[1], 2.0f); bleCmd(d);
    simWake(true);
    runUntil(g_now_us / 1e6 + 3.0); }

  // 16c) cvaknuti prave probiha: vypnuti pocka na konec zachytu a na odeslani vystrelu
  clearOut();
  simWake(true);
  { const uint16_t before = shotCounter;
    const double t = g_now_us / 1e6 + 1.0;
    clickAt(t, 7.0, 250);
    runUntil(t + 0.1);
    CHECK(capturing, "zachyt vystrelu prave bezi");
    bleCmd({NDH_CMD_POWEROFF, NDH_POWEROFF_MAGIC});
    bool off = runUntilOff(0.08);                                  // do t + 0.18 s: zachyt konci az v t + 0.25 s
    CHECK(!off && g_systemOffCount == 0 && capturing, "vypnuti je odlozene, dokud bezi zachyt");
    CHECK(powerOffReq, "zadost o vypnuti ceka");
    off = runUntilOff(3.0);
    CHECK(off && g_systemOffCount == 1, "po dokonceni zachytu se deska vypnula");
    CHECK(shotCounter == before + 1 && shotsInRam() >= 1, "vystrel se zachytil a ulozil (shotCounter=%u)", shotCounter);
    Shot s = assemble(bleFramesInclQueue(), shotCounter);
    CHECK(s.ok && s.crcOk && s.seqOk, "posledni vystrel se pred vypnutim cely odeslal (BLE, CRC sedi)");
    CHECK(g_bleDisconnectCalls == 1, "BLE odpojeno az po odeslani"); }

  // 16d) jen USB (BLE nepripojeno), textovy prikaz 'v', tlacitko USER je zrovna drzeno
  clearOut();
  simWake(false);
  runUntil(g_now_us / 1e6 + 2.0);
  Serial.feed("?\n");
  runUntil(g_now_us / 1e6 + 0.3);
  CHECK(Serial.out.find("v=VYPNOUT") != std::string::npos, "napoveda zminuje prikaz v");
  { g_buttonLowUntilUs = g_now_us + 500000;
    const uint64_t tHeld = g_buttonLowUntilUs;
    Serial.feed("v\n");
    const bool off = runUntilOff(3.0);
    CHECK(off && g_systemOffCount == 1, "USB: 'v' vypne i bez BLE (nic nevisi)");
    CHECK(g_bleDisconnectCalls == 0, "bez BLE spojeni se nic neodpojuje");
    CHECK(g_now_us >= tHeld, "pred System OFF se pocka na pusteni tlacitka");
    CHECK((g_nrf_p0.PIN_CNF[0] & GPIO_PIN_CNF_SENSE_Msk) != 0, "SENSE nastaveno i po drzeni tlacitka");
    CHECK(Serial.out.find("Vypinam (System OFF)") != std::string::npos, "vypnuti se zalogovalo na USB"); }

  // 16e) prikaz C: z USB (Web Serial) s magic funguje stejne
  clearOut();
  simWake(false);
  runUntil(g_now_us / 1e6 + 1.0);
  usbCmd({NDH_CMD_POWEROFF, NDH_POWEROFF_MAGIC});
  CHECK(runUntilOff(3.0) && g_systemOffCount == 1, "USB C: s magic 0xA5 vypne desku");
  simWake(true);

  printf("%d kontrol v poradku, %d chyb\n", g_ok, g_fail);
  printf(g_fail == 0 ? "VYSLEDEK: OK\n" : "VYSLEDEK: CHYBA\n");
  return g_fail == 0 ? 0 : 1;
}
