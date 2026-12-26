/*
  NDH_Zenit - firmware v1 (0.3.0) pro Seeed XIAO nRF54L15 Sense
  Jadro: "nRF54L15 Boards" (lolren/nrf54-arduino-core), deska "XIAO nRF54L15 / Sense"

  Co dela:
    - cte IMU (LSM6DS3TR-C) na 416 Hz a drzi kruhovy buffer (640 vzorku = 1,54 s)
    - pozna cvaknuti (kap. 6.2 specifikace): ras + zvuk + nula gyra + odstup (klid pred razem jen na vyzadani, q1)
    - po detekci dozaznamena 0,25 s, ulozi okno 520 vzorku do jednoho z 6 mist v RAM
      (416 pred t=0 vcetne vzorku t=0 na indexu 415, plus 104 po) a posle ho
      pres Bluetooth (vlastni GATT sluzba) a pres USB serial (radky F:<base64>)
    - odesilani NEBLOKUJE vzorkovani: loop() posila po kusech a mezitim cte IMU dal
    - prijima prikazy pres BLE (Control) a pres USB (radky C:<base64>, nebo textove)
    - prikaz 0x0A POWER_OFF (parametr 0xA5) vypne desku do System OFF; probudi ji jen kratky stisk
      tlacitka USER (po BLE se probudit nejde); po probuzeni deska nabehne jako po resetu

  Firmware nic nehodnoti (zadne skore, zadne rady). Posila surova data a metadata.
  Protokol: docs/PROTOCOL.md, kodovani ramcu v protocol.h.

  Stav: napsano; preklad a overeni viz docs/FIRMWARE.md. Verze 0.3.0 (rychle taseni: bez podminky
  klidu, prah zvuku 120, odstup 300 ms) je zatim jen prelozena a zkousena na pocitaci, na desce neoverena.

  Textove prikazy v Serial Monitoru (115200, Enter na konci), vse je nepovinne:
    ?      napoveda        s   vypis stavu            d   stavovy radek kazdou sekundu
    n      zahozene razy   z   vynulovat gyro         k   kalibrace osy hlavne
    t2.5   prah razu v g   m120  prah zvuku           o300   odstup mezi vystrely v ms
    q0/q1  podminka klidu pred razem vyp/zap          l0/l1  zivy prenos vyp/zap
    r12    znovu poslat vystrel c. 12                 x   vychozi prahy (osa hlavne zustane)
    v      vypnout desku (System OFF), probudit tlacitkem USER
*/

#include <Arduino.h>
#include <stdarg.h>
#include <Preferences.h>
#include <bluefruit.h>
#include "nrf54l15_hal.h"
#include "protocol.h"

using namespace xiao_nrf54l15;

// RAM: 6 vystrelu po 6,3 kB + jadro s Bluetooth se nevejde do 96 kB, ktere ma deska pri zapnute
// "VPR Support" (vychozi). V Arduino IDE: Tools > VPR Support > Disabled. Viz docs/FIRMWARE.md.
#if defined(NRF54L15_CLEAN_VPR_ENABLED) && (NRF54L15_CLEAN_VPR_ENABLED != 0)
#error "NDH_Zenit: v menu Tools nastav VPR Support = Disabled (Reclaim RAM for Non-VPR Sketches), jinak se firmware nevejde do RAM. Viz docs/FIRMWARE.md."
#endif

// ====================================================================================
// Typy musi byt tady nahore: Arduino IDE vklada deklarace funkci pred prvni funkci.
// ====================================================================================
struct Sample { int16_t g[3]; int16_t a[3]; uint32_t t; };

struct ShotSlot {
  bool valid;
  NdhShotMeta meta;
  uint16_t crc;                                          // CRC-16 pres data, pocita se jednou
  uint8_t data[NDH_SHOT_SAMPLES * NDH_SAMPLE_BYTES];     // vzorky uz ve formatu na drate
};

// jeden odesilaci kanal (BLE nebo USB); kazdy ma vlastni poradi ramcu a frontu vystrelu
struct TxChan {
  bool isBle;
  uint16_t pend[8];            // id vystrelu ceka na odeslani
  uint8_t pendN;
  bool busy;                   // prave se posila vystrel
  uint16_t id;
  uint8_t stage;               // 0 header, 1 kusy, 2 konec
  uint16_t off;                // index dalsiho vzorku
  uint8_t seq;                 // poradi ramcu (modulo 256)
  bool wantStatus;
  uint8_t errMask;             // bit n = poslat ERROR n
  uint32_t liveSeen;
  bool ready;                  // v frame[] je hotovy ramec, ktery se jeste neodeslal
  uint8_t frame[NDH_MAX_FRAME + 4];
  uint16_t frameLen;
  uint32_t lastProgressMs;
  char line[344];              // USB: "F:" + base64 + "\n"
  uint16_t lineLen;
  uint16_t linePos;
  bool needNl;                 // radek se prerusil, pred dalsim poslat '\n'
};

// ====================================================================================
// Nastaveni a konstanty
// ====================================================================================
#define FW_MAJOR 0
#define FW_MINOR 3
#define FW_PATCH 0
#define FW_STRING "0.3.0"

static const int PRE_N   = 416;       // 1 s pred cvaknutim (416 Hz), vcetne vzorku t=0
static const int POST_N  = 104;       // 0,25 s po
static const int SHOT_N  = NDH_SHOT_SAMPLES;   // 520
static const int RING_N  = 640;       // >= 1,25 s plus rezerva
static const int SLOTS   = 6;         // vystrelu drzenych v RAM (spec: aspon 5)
static const float DPS_PER_LSB = 0.0175f;
static const float G_PER_LSB   = 0.000244f;
static const uint32_t SAMPLE_PERIOD_US = 2403;   // 1e6 / 416
static const int MAX_FILL = 12;       // az tolik vypadlych vzorku se dopocita (zopakovanim posledniho)

static const float    JERK_MIN = 0.05f, JERK_MAX = 16.0f;
static const uint16_t GAP_MIN = 300, GAP_MAX = 2000;
static const int32_t  STILL_LIMIT_LSB = 1140;    // cca 20 dps: prumer souctu |gyro - nula| pres 3 osy

// vychozi (a ulozitelne do Preferences) hodnoty; stejne jako profil 'normal' v appce.
// Klid pred razem je vypnuty: rychly vystrel z taseni (0,5-0,7 s) zadny klid nema, manipulaci filtruje appka.
static const float    JERK_DEF  = 2.0f;
static const uint16_t MIC_DEF   = 120;     // cvaknuti na desce 137+, taseni nejvys 96
static const uint16_t GAP_DEF   = 300;     // kratky, aby uchopeni neschovalo vystrel hned po nem
static const bool     STILL_DEF = false;
// zvysit, kdyz se maji ulozena nastaveni detekce znovu prevest na vychozi
static const uint8_t  SETTINGS_REV = 2;
static float    jerkG  = JERK_DEF;
static uint16_t micMin = MIC_DEF;
static uint16_t gapMs  = GAP_DEF;
static bool     stillOn = STILL_DEF;

static float barrel[3] = {1, 0, 0};   // osa hlavne v souradnicich desky
static bool  barrelOk = false;
static Preferences prefs;
static bool prefsDirty = false;
static uint32_t prefsDirtyAt = 0;

static bool diagOn = false;           // stavovy radek kazdou sekundu (prikaz d)
static bool notesOn = true;           // poznamky o zahozenych razech (prikaz n)

static_assert(RING_N >= SHOT_N + 16, "ring musi pojmout cele okno vystrelu");
static_assert(sizeof(float) == 4, "float musi mit 4 B");

// ====================================================================================
// IMU (z DryFireIDE.ino, overeno na hardwaru; zmeneno jen zpracovani chyb)
// ====================================================================================
static Twim imuBus(nrf54l15::TWIM30_BASE);
static bool imuBusStarted = false;
static bool imuOk = false;
static uint8_t imuFail = 0;
static uint32_t imuRetryAt = 0;

static bool imuWrite(uint8_t reg, uint8_t val) {
  const uint8_t b[2] = {reg, val};
  return imuBus.write(0x6A, b, 2, 300000UL);
}
static bool imuRead(uint8_t reg, uint8_t* dst, size_t n) {
  return imuBus.writeRead(0x6A, &reg, 1, dst, n, 400000UL);
}

static bool imuInit() {
  if (!imuBusStarted) {
    BoardControl::setImuMicEnabled(true);
    delay(30);
    imuBus.begin(kPinImuScl, kPinImuSda, TwimFrequency::k400k);
    imuBusStarted = true;
  }
  uint8_t who = 0;
  if (!imuRead(0x0F, &who, 1) || who != 0x6A) return false;
  return imuWrite(0x12, 0x44) &&      // CTRL3_C: BDU + auto-increment
         imuWrite(0x10, 0x6C) &&      // CTRL1_XL: 416 Hz, +-8 g
         imuWrite(0x11, 0x64);        // CTRL2_G: 416 Hz, +-500 dps
}

// kruhovy buffer
static Sample ring[RING_N];
static int head = 0, filled = 0;
static const Sample& past(int back) { return ring[(head + RING_N - 1 - back) % RING_N]; }

static void pushSample(const Sample& s) {
  ring[head] = s;
  head = (head + 1) % RING_N;
  if (filled < RING_N) filled++;
}

// vraci true, kdyz je nove cteni; false = nic noveho (nebo chyba sbernice, ta se pocita)
static bool readSample(Sample& s) {
  uint8_t status = 0, r[12];
  if (!imuRead(0x1E, &status, 1)) { if (imuFail < 255) imuFail++; return false; }
  if ((status & 0x03) != 0x03) { imuFail = 0; return false; }
  if (!imuRead(0x22, r, 12)) { if (imuFail < 255) imuFail++; return false; }
  imuFail = 0;
  memcpy(s.g, r, 6);
  memcpy(s.a, r + 6, 6);
  s.t = micros();
  return true;
}

// ====================================================================================
// Mikrofon (z DryFireIDE.ino, overeno): metrika = (max - min) / 100 na blok 10 ms
// ====================================================================================
static const size_t MIC_N = 160;
static Pdm mic;
alignas(4) static int16_t micBuf[3][MIC_N];
static uint8_t nextBuf = 1;
static int32_t micHist[5] = {0};      // poslednich 5 bloku = 50 ms
static uint8_t micPos = 0;
static int32_t micPeak = 0;
static bool capturing = false;

static void startMic() { nextBuf = 1; mic.startStream(micBuf[0], MIC_N); }

static void serviceMic() {
  Pdm::StreamEvent ev;
  if (!mic.pollStream(&ev)) return;
  if (ev.overflow || ev.busError) { startMic(); return; }
  if (ev.bufferRequested) {
    mic.queueStreamBuffer(micBuf[nextBuf]);
    nextBuf = (nextBuf + 1) % 3;
  }
  if (ev.releasedBuffer) {
    int32_t lo = 32767, hi = -32768;
    for (size_t i = 0; i < MIC_N; i++) {
      const int32_t v = ev.releasedBuffer[i];
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
    micHist[micPos] = (hi - lo) / 100;
    if (capturing && micHist[micPos] > micPeak) micPeak = micHist[micPos];
    micPos = (micPos + 1) % 5;
  }
}

// ====================================================================================
// Text na USB (nesmi rozbit radky F:)
// ====================================================================================
static TxChan chBle, chUsb;

static bool usbTextOk(size_t n) {
  return chUsb.lineLen == 0 && !chUsb.ready && Serial.availableForWrite() >= (int)(n + 2);
}

static void logLine(const char* s) {
  const size_t n = strlen(s);
  if (!usbTextOk(n)) return;           // zahodit radsi nez blokovat nebo prerusit F: radek
  Serial.write((const uint8_t*)s, n);
  Serial.write((const uint8_t*)"\n", 1);
}

static void logfmt(const char* fmt, ...) {
  char buf[200];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  logLine(buf);
}

// float bez printf("%f") (v newlib-nano nemusi byt zapnuty)
static void fmtF(char* d, size_t n, float v, int dec) {
  const bool neg = v < 0;
  if (neg) v = -v;
  const long scale = (dec <= 0) ? 1 : (dec == 1 ? 10 : (dec == 2 ? 100 : 1000));
  const long iv = (long)(v * (float)scale + 0.5f);
  if (dec <= 0) snprintf(d, n, "%s%ld", neg ? "-" : "", iv);
  else if (dec == 1) snprintf(d, n, "%s%ld.%01ld", neg ? "-" : "", iv / scale, iv % scale);
  else if (dec == 2) snprintf(d, n, "%s%ld.%02ld", neg ? "-" : "", iv / scale, iv % scale);
  else snprintf(d, n, "%s%ld.%03ld", neg ? "-" : "", iv / scale, iv % scale);
}

// ====================================================================================
// Nula gyra: prevezme se, kdykoli je deska 2 s v klidu (z DryFireIDE.ino, overeno)
// ====================================================================================
static float zero[3] = {0, 0, 0};
static bool zeroOk = false;
static bool zeroForce = false;        // prikaz 0x01: vynutit nove nulovani
static int32_t zSum[3];
static int16_t zLo[3], zHi[3];
static int zN = 0;

// 0 = zatim nic, 1 = nula nastavena, -1 = pohyb nebo nepravdepodobna nula
static int zeroStep(const int16_t g[3]) {
  for (int i = 0; i < 3; i++) {
    if (zN == 0) { zSum[i] = 0; zLo[i] = zHi[i] = g[i]; }
    zSum[i] += g[i];
    if (g[i] < zLo[i]) zLo[i] = g[i];
    if (g[i] > zHi[i]) zHi[i] = g[i];
  }
  for (int i = 0; i < 3; i++)
    if (zHi[i] - zLo[i] > 200) { zN = 0; return -1; }       // > 3,5 dps = pohyb
  if (++zN < 832) return 0;                                  // 2 s
  bool ok = true;
  for (int i = 0; i < 3; i++)
    if (abs(zSum[i] / zN) > 1140) ok = false;                // > 20 dps
  const int n = zN;
  zN = 0;
  if (!ok) return -1;
  for (int i = 0; i < 3; i++) zero[i] = (float)zSum[i] / n;
  return 1;
}

// ====================================================================================
// Vektory (z DryFireIDE.ino)
// ====================================================================================
static float dot(const float* a, const float* b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
static bool normalize(float* v) {
  const float n = sqrtf(dot(v, v));
  if (n < 0.3f) return false;
  for (int i = 0; i < 3; i++) v[i] /= n;
  return true;
}

// ====================================================================================
// Vystrely v RAM
// ====================================================================================
static ShotSlot slots[SLOTS];
static uint8_t slotNext = 0;
static uint16_t shotCounter = 0;      // id posledniho ulozeneho vystrelu (0 = zadny)

static ShotSlot* findSlot(uint16_t id) {
  for (int i = 0; i < SLOTS; i++)
    if (slots[i].valid && slots[i].meta.id == id) return &slots[i];
  return nullptr;
}

static uint8_t shotsInRam() {
  uint8_t n = 0;
  for (int i = 0; i < SLOTS; i++) if (slots[i].valid) n++;
  return n;
}

// ====================================================================================
// Baterie [ODHAD]: delic na desce + SAADC pres BoardControl::sampleBatteryMilliVolts.
// Procenta = linearne 3300..4200 mV (stejne jako sampleBatteryPercent v jadre).
// Na hardwaru neoverene. 255 = neznamo (zadna baterie, nebo cteni selhalo).
// ====================================================================================
static uint8_t batteryPct = 255;
static int32_t batteryMv = 0;
static uint32_t batteryAt = 0;
static bool batteryDone = false;

static void measureBattery() {
  int32_t mv = 0;
  if (BoardControl::sampleBatteryMilliVolts(&mv)) {
    batteryMv = mv;
    if (mv < 2500) batteryPct = 255;                 // pod 2,5 V: baterie neni pripojena [ODHAD]
    else if (mv <= 3300) batteryPct = 0;
    else if (mv >= 4200) batteryPct = 100;
    else batteryPct = (uint8_t)((mv - 3300) * 100 / 900);
  } else {
    batteryMv = 0;
    batteryPct = 255;
  }
  batteryDone = true;
}

// ====================================================================================
// BLE: vlastni GATT sluzba z docs/PROTOCOL.md
// ====================================================================================
static const uint8_t UUID_SVC[16]  = NDH_UUID_LE(0x01);
static const uint8_t UUID_CTRL[16] = NDH_UUID_LE(0x02);
static const uint8_t UUID_DATA[16] = NDH_UUID_LE(0x03);
static const uint8_t UUID_INFO[16] = NDH_UUID_LE(0x04);

static BLEService        dfService(UUID_SVC);
static BLECharacteristic chCtrl(UUID_CTRL);
static BLECharacteristic chData(UUID_DATA);
static BLECharacteristic chInfo(UUID_INFO);
static bool bleOk = false;

static const uint16_t BLE_MTU_WANTED = 247;
static uint16_t infoMtuShown = 0;
static bool bleWasActive = false;
static uint8_t mtuTries = 0;
static uint32_t mtuNextTryAt = 0;

// prikazy z BLE se jen zaradi do fronty, zpracuji se v loop()
static volatile uint8_t cmdHead = 0, cmdTail = 0;
static uint8_t cmdBuf[8][8];
static uint8_t cmdLen[8];

static void onCtrlWrite(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)conn_hdl; (void)chr;
  const uint8_t next = (cmdHead + 1) & 7;
  if (next == cmdTail || len == 0) return;           // fronta plna: prikaz se zahodi
  const uint8_t n = len > 8 ? 8 : (uint8_t)len;
  memcpy(cmdBuf[cmdHead], data, n);
  cmdLen[cmdHead] = n;
  cmdHead = next;
}

// nejvetsi ramec, ktery ted jde poslat jednou notifikaci: min(MTU - 3, delka datoveho paketu - 7)
// (jadro neumi fragmentovat, proto se bere i delka paketu; viz docs/FIRMWARE.md)
static uint16_t bleLimit() {
  if (!bleOk || !Bluefruit.connected()) return 0;
  uint16_t lim = Bluefruit.rawRadio().maxNotificationValueLength();
  if (lim > NDH_MAX_FRAME) lim = NDH_MAX_FRAME;
  return lim;
}

static bool bleActive() {
  return bleOk && Bluefruit.connected() && chData.notifyEnabled();
}

static void startAdv() {
  Bluefruit.Advertising.clearData();
  Bluefruit.ScanResponse.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(dfService);       // UUID sluzby v reklame (Web Bluetooth filtruje podle ni)
  Bluefruit.ScanResponse.addName();                  // jmeno "NDH-Zenit" se do reklamy s 128bit UUID nevejde
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

static void updateInfo(uint16_t mtu) {
  char s[48];
  snprintf(s, sizeof(s), "fw=%s;proto=%d;rate=416;mtu=%u", FW_STRING, NDH_PROTO_VERSION, (unsigned)mtu);
  chInfo.write(s);
  infoMtuShown = mtu;
}

static bool bleSetup() {
  Bluefruit.autoConnLed(false);                      // LED ridime my
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);      // chceme MTU 247 a dlouhe pakety
  if (!Bluefruit.begin(1, 0)) return false;
  Bluefruit.setName("NDH-Zenit");
  Bluefruit.setTxPower(0);

  if (dfService.begin() != ERROR_NONE) return false;

  // poradi je dulezite: begin() charakteristiky ji prida do posledni zahajene sluzby
  chCtrl.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP);
  chCtrl.setPermission(SECMODE_NO_ACCESS, SECMODE_OPEN);
  chCtrl.setMaxLen(16);
  chCtrl.setWriteCallback(onCtrlWrite);
  if (chCtrl.begin() != ERROR_NONE) return false;

  chData.setProperties(CHR_PROPS_NOTIFY);
  chData.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  chData.setMaxLen(NDH_MAX_FRAME);
  if (chData.begin() != ERROR_NONE) return false;

  chInfo.setProperties(CHR_PROPS_READ);
  chInfo.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  chInfo.setMaxLen(48);
  if (chInfo.begin() != ERROR_NONE) return false;
  updateInfo(23);

  startAdv();
  return true;
}

// ====================================================================================
// Prikazy
// ====================================================================================
static bool liveOn = false;

// vypnuti (prikaz 0x0A): prikaz jen nastavi priznak, vypne se az v servicePowerOff() v loop()
static bool powerOffReq = false;
static uint8_t powerOffSrc = 0;       // kanal, ze ktereho prikaz prisel (0 = BLE, 1 = USB)
static uint32_t powerOffReqAt = 0;
static const uint32_t POWEROFF_TX_WAIT_MS = 2000;   // nejdele tak dlouho se pocka na dokonceni odesilani vystrelu

// zadosti o odpoved (STATUS / ERROR) pro vsechny aktivni kanaly
static void wantStatusAll() { chBle.wantStatus = true; chUsb.wantStatus = true; }
static void wantErrorAll(uint8_t code) {
  chBle.errMask |= (uint8_t)(1u << code);
  chUsb.errMask |= (uint8_t)(1u << code);
}

static void enqueueShot(TxChan& c, uint16_t id) {
  if (c.pendN >= 8) {                                 // plna fronta: zahodit nejstarsi
    for (int i = 1; i < 8; i++) c.pend[i - 1] = c.pend[i];
    c.pendN = 7;
  }
  c.pend[c.pendN++] = id;
}

static void markPrefsDirty() { prefsDirty = true; prefsDirtyAt = millis(); }

static void saveSettings() {
  prefs.putFloat("jerk", jerkG);
  prefs.putUShort("mic", micMin);
  prefs.putUShort("gap", gapMs);
  prefs.putUChar("still", stillOn ? 1 : 0);
  prefs.putUChar("rev", SETTINGS_REV);
  prefsDirty = false;
}

static void loadSettings() {
  prefs.begin("dryfire", false);
  // osa hlavne: stejny klic jako v DryFireIDE.ino, drivejsi kalibrace zustane platna
  float b[3];
  barrelOk = prefs.getBytes("barrel", b, sizeof(b)) == sizeof(b);
  if (barrelOk) {
    const float n = sqrtf(dot(b, b));
    if (!(n > 0.9f && n < 1.1f)) barrelOk = false;    // nesmysl nebo NaN
  }
  if (barrelOk) memcpy(barrel, b, sizeof(barrel));
  // prahy ulozene starsim firmwarem se zahodi (zapsaly by zpet klid pred razem a odstup 1 s)
  if (prefs.getUChar("rev", 1) < SETTINGS_REV) { markPrefsDirty(); return; }
  const float j = prefs.getFloat("jerk", JERK_DEF);
  if (j >= JERK_MIN && j <= JERK_MAX) jerkG = j;
  micMin = prefs.getUShort("mic", MIC_DEF);
  uint16_t g = prefs.getUShort("gap", GAP_DEF);
  if (g < GAP_MIN) g = GAP_MIN;
  if (g > GAP_MAX) g = GAP_MAX;
  gapMs = g;
  stillOn = prefs.getUChar("still", STILL_DEF ? 1 : 0) != 0;
}

// --- kalibrace osy hlavne (neblokujici: vzorky se sbiraji z bezneho toku) ---
static const int   CAL_N = 416;                       // 1 s
static const float CAL_RANGE_G = 0.30f;               // [ODHAD] nejvetsi rozkmit jedne osy behem kalibrace
static bool calActive = false;
static int calN = 0;
static float calSum[3], calLo[3], calHi[3];
static uint32_t calStartMs = 0;

static void startBarrelCal() {
  calActive = true;
  calN = 0;
  calStartMs = millis();
}

static void failBarrelCal() {
  calActive = false;
  wantErrorAll(NDH_ERR_BARREL);
  wantStatusAll();
  logLine("Kalibrace osy hlavne selhala (pohyb nebo spatny smer). Drz desku v klidu, hlaven k zemi.");
}

static void barrelFeed(const Sample& s) {
  for (int i = 0; i < 3; i++) {
    const float v = s.a[i] * G_PER_LSB;
    if (calN == 0) { calSum[i] = 0; calLo[i] = calHi[i] = v; }
    calSum[i] += v;
    if (v < calLo[i]) calLo[i] = v;
    if (v > calHi[i]) calHi[i] = v;
  }
  if (++calN < CAL_N) return;
  float m[3];
  bool ok = true;
  for (int i = 0; i < 3; i++) {
    m[i] = calSum[i] / calN;
    if (calHi[i] - calLo[i] > CAL_RANGE_G) ok = false;
  }
  const float norm = sqrtf(dot(m, m));
  if (!(norm > 0.85f && norm < 1.15f)) ok = false;    // v klidu ma byt 1 g
  if (!ok) { failBarrelCal(); return; }
  float a[3] = {-m[0], -m[1], -m[2]};                 // hlaven dolu: osa hlavne = opak namerene gravitace
  if (!normalize(a)) { failBarrelCal(); return; }
  memcpy(barrel, a, sizeof(barrel));
  barrelOk = true;
  calActive = false;
  prefs.putBytes("barrel", barrel, sizeof(barrel));
  char x[16], y[16], z[16];
  fmtF(x, sizeof(x), barrel[0], 2); fmtF(y, sizeof(y), barrel[1], 2); fmtF(z, sizeof(z), barrel[2], 2);
  logfmt("Hlaven ulozena: %s %s %s", x, y, z);
  wantStatusAll();
}

static void startZeroForce() {
  zeroForce = true;
  zN = 0;
  logLine("Nulovani gyra: drz desku 2 s v klidu...");
}

// provede prikaz; src: 0 = BLE, 1 = USB (odpoved jde na kanal, ze ktereho prikaz prisel)
static void applyCommand(const NdhCommand& c, uint8_t src) {
  TxChan& me = (src == 0) ? chBle : chUsb;
  switch (c.code) {
    case NDH_CMD_ZERO:   startZeroForce(); return;     // vysledek (STATUS / ERROR) prijde po dokonceni
    case NDH_CMD_BARREL: startBarrelCal(); return;
    case NDH_CMD_JERK:
      if (c.f >= JERK_MIN && c.f <= JERK_MAX) { jerkG = c.f; markPrefsDirty(); }   // NaN a mimo rozsah se ignoruje
      break;
    case NDH_CMD_MIC:
      micMin = c.u16; markPrefsDirty();
      break;
    case NDH_CMD_GAP: {
      uint16_t g = c.u16;
      if (g < GAP_MIN) g = GAP_MIN;
      if (g > GAP_MAX) g = GAP_MAX;
      gapMs = g; markPrefsDirty();
      break;
    }
    case NDH_CMD_LIVE:
      liveOn = c.u8 != 0;
      break;
    case NDH_CMD_STILL:
      stillOn = c.u8 != 0; markPrefsDirty();
      break;
    case NDH_CMD_STATUS:
      break;
    case NDH_CMD_POWEROFF:
      if (c.u8 != NDH_POWEROFF_MAGIC) {                // jina hodnota = ignorovat (ochrana proti nahodnemu zapisu)
        logLine("POWER_OFF ignorovano: spatny parametr (ma byt 0xA5).");
        return;
      }
      if (!powerOffReq) {
        powerOffReq = true;
        powerOffSrc = src;
        powerOffReqAt = millis();
        logLine("POWER_OFF prijato, vypnu se po dokonceni zachytu a odesilani.");
      }
      return;                                          // zadny STATUS: deska se za chvili odpoji
    case NDH_CMD_RESEND:
      if (findSlot(c.u16)) { enqueueShot(me, c.u16); return; }
      me.errMask |= (uint8_t)(1u << NDH_ERR_UNKNOWN_SHOT);
      return;
    default:
      return;
  }
  me.wantStatus = true;                                // potvrzeni zmeny: aktualni STATUS
}

// ====================================================================================
// Detekce a zachyt vystrelu (kap. 6.2)
// ====================================================================================
static float prevA[3] = {0, 0, 0};
static bool havePrevA = false;
static int postCount = 0;
static float capJerk = 0;
static uint32_t trigMs = 0;
static uint32_t lastShotMs = 0;
static bool haveLastShot = false;
static uint32_t lastNoteMs = 0;
static uint32_t ledBlinkUntil = 0;

// statistika pro stavovy radek
static uint32_t stSamples = 0, stDropped = 0, stRejZero = 0, stRejGap = 0, stRejMove = 0, stRejMic = 0, stShots = 0;
static float stMaxJerk = 0, stMaxRot = 0;
static int32_t stMaxMic = 0;
static uint32_t stRefills = 0;

static void note(const char* why, float jerk, int32_t micv) {
  if (!notesOn) return;
  const uint32_t now = millis();
  if (now - lastNoteMs < 500) return;
  lastNoteMs = now;
  char j[16];
  fmtF(j, sizeof(j), jerk, 2);
  if (micv >= 0) logfmt("(raz %s g zahozen: %s, mikrofon=%ld)", j, why, (long)micv);
  else logfmt("(raz %s g zahozen: %s)", j, why);
}

// klid 200-500 ms pred razem (okno 83..207 vzorku zpet, jako v DryFireIDE.ino)
static bool stillBefore() {
  int32_t motion = 0;
  for (int b = 83; b < 208; b++)
    for (int i = 0; i < 3; i++) motion += abs((int32_t)past(b).g[i] - (int32_t)zero[i]);
  return motion / 125 < STILL_LIMIT_LSB;
}

static void finishCapture() {
  capturing = false;
  if (micPeak < (int32_t)micMin) {                     // raz bez cvaknuti = tuknuti, ne vystrel
    stRejMic++;
    note("bez zvuku", capJerk, micPeak);
    return;
  }

  ShotSlot& sl = slots[slotNext];
  slotNext = (uint8_t)((slotNext + 1) % SLOTS);
  // kdyz se prepisuje misto, ktere se prave posila, odesilani se zrusi (id uz nesedi)
  sl.valid = false;
  if (++shotCounter == 0) shotCounter = 1;

  for (int k = 0; k < SHOT_N; k++) {
    const Sample& s = past(SHOT_N - 1 - k);
    ndh_pack_sample(sl.data + k * NDH_SAMPLE_BYTES, s.g, s.a);
  }
  sl.crc = ndh_crc16(NDH_CRC_INIT, sl.data, sizeof(sl.data));

  // skutecna frekvence z casovych znacek (po vyplneni mezer rovnomerna)
  const uint32_t dt = past(0).t - past(SHOT_N - 1).t;
  float rate = dt ? (float)(SHOT_N - 1) * 1e6f / (float)dt : 416.0f;
  if (rate < 300.0f || rate > 500.0f) rate = 416.0f;

  NdhShotMeta& m = sl.meta;
  memset(&m, 0, sizeof(m));
  m.id = shotCounter;
  m.n = SHOT_N;
  m.t0 = NDH_SHOT_T0_INDEX;
  m.rate10 = (uint16_t)(rate * 10.0f + 0.5f);
  m.gyroDpsPerLsb = DPS_PER_LSB;
  m.accGPerLsb = G_PER_LSB;
  for (int i = 0; i < 3; i++) { m.bias[i] = zero[i]; m.axis[i] = barrel[i]; }
  m.peakJerkG = capJerk;
  m.peakMic = (uint16_t)(micPeak > 65535 ? 65535 : micPeak);
  m.tMs = trigMs;
  m.fw[0] = FW_MAJOR; m.fw[1] = FW_MINOR; m.fw[2] = FW_PATCH;
  sl.valid = true;

  lastShotMs = trigMs;
  haveLastShot = true;
  stShots++;
  ledBlinkUntil = millis() + 120;

  enqueueShot(chUsb, m.id);
  if (bleActive()) enqueueShot(chBle, m.id);

  char j[16];
  fmtF(j, sizeof(j), capJerk, 2);
  logfmt("Vystrel #%u  raz=%s g  mikrofon=%ld  rate=%u", (unsigned)m.id, j, (long)micPeak, (unsigned)(m.rate10 / 10));
}

// zivy prenos: 8 vzorku se zprumeruje (416 / 8 = 52 Hz), 4 takove vzorky = jeden paket
static int32_t liveSum[6];
static uint8_t liveCnt = 0, liveFilled = 0;
static uint8_t liveTmp[NDH_LIVE_SAMPLES * NDH_SAMPLE_BYTES];
static uint8_t livePkt[NDH_LIVE_SAMPLES * NDH_SAMPLE_BYTES];
static uint32_t liveSeq = 0;

static void liveFeed(const Sample& s) {
  for (int i = 0; i < 3; i++) { liveSum[i] += s.g[i]; liveSum[3 + i] += s.a[i]; }
  if (++liveCnt < 8) return;
  int16_t g[3], a[3];
  for (int i = 0; i < 3; i++) { g[i] = (int16_t)(liveSum[i] / 8); a[i] = (int16_t)(liveSum[3 + i] / 8); }
  for (int i = 0; i < 6; i++) liveSum[i] = 0;
  liveCnt = 0;
  ndh_pack_sample(liveTmp + liveFilled * NDH_SAMPLE_BYTES, g, a);
  if (++liveFilled >= NDH_LIVE_SAMPLES) {
    liveFilled = 0;
    memcpy(livePkt, liveTmp, sizeof(livePkt));
    liveSeq++;
  }
}

static void invalidateBuffer() {
  filled = 0;
  capturing = false;
  zN = 0;
  calN = 0;
  stRefills++;
}

// jeden vzorek do bufferu a do detekce; synthetic = dopocitany za vypadly vzorek
static void processSample(const Sample& s, bool synthetic) {
  pushSample(s);

  float jerk = 0;
  if (!synthetic) {
    float d2 = 0;
    for (int i = 0; i < 3; i++) {
      const float a = s.a[i] * G_PER_LSB;
      if (havePrevA) { const float d = a - prevA[i]; d2 += d * d; }
      prevA[i] = a;
    }
    havePrevA = true;
    jerk = sqrtf(d2);
    stSamples++;
    if (jerk > stMaxJerk) stMaxJerk = jerk;
    for (int i = 0; i < 3; i++) {
      const float r = fabsf((s.g[i] - zero[i]) * DPS_PER_LSB);
      if (r > stMaxRot) stMaxRot = r;
    }
    if (calActive) barrelFeed(s);
    if (liveOn) liveFeed(s);

    // nula gyra
    if (zeroForce) {
      const int r = zeroStep(s.g);
      if (r == 1) {
        zeroForce = false; zeroOk = true;
        logLine("Gyro vynulovano.");
        wantStatusAll();
      } else if (r == -1) {
        zeroForce = false;
        logLine("Nulovani gyra selhalo: hybala se deska. Poloz ji a zkus znovu.");
        wantErrorAll(NDH_ERR_ZERO);
        wantStatusAll();
      }
    } else if (!capturing) {
      if (zeroStep(s.g) == 1) {
        const bool first = !zeroOk;
        zeroOk = true;
        if (first) { logLine("Gyro vynulovano, muzes zacit."); wantStatusAll(); }
      }
    }
  }

  if (capturing) {
    if (jerk > capJerk) capJerk = jerk;
    if (++postCount >= POST_N) finishCapture();
    return;
  }
  if (synthetic || jerk < jerkG) return;

  // ras je dost silny: ostatni podminky z 6.2
  const uint32_t now = millis();
  if (!zeroOk) { stRejZero++; note("gyro neni vynulovano", jerk, -1); return; }
  if (filled < PRE_N) { note("buffer se jeste plni", jerk, -1); return; }
  if (haveLastShot && (uint32_t)(now - lastShotMs) < gapMs) { stRejGap++; note("odstup od minuleho", jerk, -1); return; }
  if (stillOn && !stillBefore()) { stRejMove++; note("pohyb pred razem", jerk, -1); return; }

  capturing = true;                                    // t = 0 je tento vzorek
  postCount = 0;
  capJerk = jerk;
  trigMs = now;
  zN = 0;
  micPeak = 0;
  for (int i = 0; i < 5; i++) if (micHist[i] > micPeak) micPeak = micHist[i];   // 50 ms pred razem
}

// vlozi vzorek; vypadle vzorky (smycka byla zdrzena) dopocita zopakovanim posledniho,
// aby osa casu zustala rovnomerna [ODHAD: na hardwaru neoverene]
static Sample lastS;
static bool haveLastS = false;

static void ingest(const Sample& s) {
  if (haveLastS) {
    const uint32_t dt = s.t - lastS.t;
    const int missing = (int)((dt + SAMPLE_PERIOD_US / 2) / SAMPLE_PERIOD_US) - 1;
    if (missing > 0) {
      stDropped += (uint32_t)missing;
      if (missing <= MAX_FILL) {
        Sample f = lastS;
        for (int i = 1; i <= missing; i++) {
          f.t = lastS.t + (uint32_t)(((uint64_t)dt * (uint64_t)i) / (uint64_t)(missing + 1));
          processSample(f, true);
        }
      } else {
        invalidateBuffer();                            // dlouha pauza: buffer neni souvisly
      }
    }
  }
  processSample(s, false);
  lastS = s;
  haveLastS = true;
}

static void serviceImu(uint32_t now) {
  if (!imuOk) {
    if ((int32_t)(now - imuRetryAt) >= 0) {
      imuRetryAt = now + 1000;
      if (imuInit()) {
        imuOk = true; imuFail = 0; haveLastS = false; havePrevA = false;
        invalidateBuffer();
        logLine("IMU v poradku.");
      } else {
        logLine("CHYBA: IMU nenalezeno (mas verzi Sense?)");
        wantErrorAll(NDH_ERR_IMU);
      }
    }
    return;
  }
  Sample s;
  if (readSample(s)) ingest(s);
  else if (imuFail > 100) {                            // sbernice dlouho nereaguje
    imuOk = false;
    imuRetryAt = now;
    wantErrorAll(NDH_ERR_IMU);
  }
  if (calActive && (uint32_t)(now - calStartMs) > 4000) failBarrelCal();
}

// ====================================================================================
// Odesilani (BLE a USB): ramce se skladaji po jednom a posilaji, jak je misto
// ====================================================================================
static NdhStatus makeStatus() {
  NdhStatus st;
  memset(&st, 0, sizeof(st));
  st.battery = batteryPct;
  st.cal = (uint8_t)((zeroOk ? 1 : 0) | (barrelOk ? 2 : 0));
  st.jerkG = jerkG;
  st.mic = micMin;
  st.gapMs = gapMs;
  st.live = liveOn ? 1 : 0;
  st.fw[0] = FW_MAJOR; st.fw[1] = FW_MINOR; st.fw[2] = FW_PATCH;
  st.shotsInRam = shotsInRam();
  st.lastId = shotCounter;
  for (int i = 0; i < 3; i++) st.axis[i] = barrel[i];
  st.uptimeMs = millis();                              // stejny cas jako tMs v SHOT_HEADER (oboji millis())
  return st;
}

static void resetChan(TxChan& c) {
  c.pendN = 0;
  c.busy = false;
  c.wantStatus = false;
  c.errMask = 0;
  c.ready = false;
  c.lineLen = 0;
  c.linePos = 0;
  c.needNl = false;
}

// sestavi dalsi ramec do c.frame; vraci true, kdyz je ramec pripraven
static bool buildNext(TxChan& c, uint16_t lim) {
  if (c.ready) return true;
  uint8_t* f = c.frame;

  if (c.errMask && lim >= NDH_ERROR_FRAME) {
    uint8_t code = 1;
    while (code < 8 && !(c.errMask & (1u << code))) code++;
    c.errMask &= (uint8_t)~(1u << code);
    c.frameLen = (uint16_t)ndh_build_error(f, c.seq++, code);
    c.ready = true;
    return true;
  }
  if (c.wantStatus && lim >= NDH_STATUS_FRAME) {
    c.wantStatus = false;
    c.frameLen = (uint16_t)ndh_build_status(f, c.seq++, makeStatus());
    c.ready = true;
    return true;
  }

  if (!c.busy && c.pendN > 0 && lim >= NDH_HEADER_FRAME) {
    // pouze vystrel, ktery je porad v RAM
    while (c.pendN > 0 && !findSlot(c.pend[0])) {
      for (int i = 1; i < c.pendN; i++) c.pend[i - 1] = c.pend[i];
      c.pendN--;
    }
    if (c.pendN > 0) {
      c.id = c.pend[0];
      for (int i = 1; i < c.pendN; i++) c.pend[i - 1] = c.pend[i];
      c.pendN--;
      c.busy = true;
      c.stage = 0;
      c.off = 0;
    }
  }

  if (c.busy) {
    ShotSlot* sl = findSlot(c.id);
    if (!sl) { c.busy = false; return false; }         // misto bylo prepsano
    if (c.stage == 0) {
      if (lim < NDH_HEADER_FRAME) return false;
      c.frameLen = (uint16_t)ndh_build_header(f, c.seq++, sl->meta);
      c.stage = 1;
      c.ready = true;
      return true;
    }
    if (c.stage == 1) {
      const uint16_t per = ndh_chunk_samples(lim);
      if (per == 0) return false;
      uint16_t cnt = (uint16_t)(SHOT_N - c.off);
      if (cnt > per) cnt = per;
      c.frameLen = (uint16_t)ndh_build_chunk(f, c.seq++, c.off, sl->data + c.off * NDH_SAMPLE_BYTES, cnt);
      c.off = (uint16_t)(c.off + cnt);
      if (c.off >= SHOT_N) c.stage = 2;
      c.ready = true;
      return true;
    }
    if (lim < NDH_END_FRAME) return false;
    c.frameLen = (uint16_t)ndh_build_end(f, c.seq++, c.id, sl->crc);
    c.busy = false;
    c.ready = true;
    return true;
  }

  // zivy prenos, jen kdyz kanal nic jineho nedela
  if (liveOn && c.liveSeen != liveSeq && lim >= NDH_LIVE_FRAME) {
    c.liveSeen = liveSeq;
    c.frameLen = (uint16_t)ndh_build_live(f, c.seq++, livePkt);
    c.ready = true;
    return true;
  }
  return false;
}

static void serviceBleTx(uint32_t now) {
  for (int n = 0; n < 6; n++) {                        // nekolik ramcu na pruchod, fronta jadra ma 8 mist
    const uint16_t lim = bleLimit();
    if (!buildNext(chBle, lim)) return;
    if (chData.notify(chBle.frame, chBle.frameLen)) {
      chBle.ready = false;
      chBle.lastProgressMs = now;
    } else {
      if ((uint32_t)(now - chBle.lastProgressMs) > 3000) {   // notifikace nejde 3 s: vystrel se zahodi z fronty
        chBle.ready = false;
        chBle.busy = false;
        chBle.lastProgressMs = now;
      }
      return;
    }
  }
}

static void serviceUsbTx(uint32_t now) {
  TxChan& c = chUsb;
  // 1) nejdriv dokoncit rozepsany radek
  if (c.lineLen == 0) {
    if (!buildNext(c, NDH_MAX_FRAME)) return;
    size_t p = 0;
    if (c.needNl) { c.line[p++] = '\n'; c.needNl = false; }
    c.line[p++] = 'F';
    c.line[p++] = ':';
    p += ndh_b64_encode(c.frame, c.frameLen, c.line + p);
    c.line[p++] = '\n';
    c.lineLen = (uint16_t)p;
    c.linePos = 0;
    c.ready = false;
    c.lastProgressMs = now;
  }
  // 2) poslat tolik, kolik se vejde, bez cekani
  const int avail = Serial.availableForWrite();
  if (avail > 0) {
    uint16_t n = (uint16_t)(c.lineLen - c.linePos);
    if (n > (uint16_t)avail) n = (uint16_t)avail;
    Serial.write((const uint8_t*)(c.line + c.linePos), n);
    c.linePos = (uint16_t)(c.linePos + n);
    c.lastProgressMs = now;
    if (c.linePos >= c.lineLen) { c.lineLen = 0; c.linePos = 0; }
  } else if ((uint32_t)(now - c.lastProgressMs) > 3000) {
    // USB nic neodebira (zadny hostitel?): radek zahodit, pristi zacne novym radkem
    c.needNl = c.linePos > 0;
    c.lineLen = 0;
    c.linePos = 0;
    c.busy = false;
    c.lastProgressMs = now;
  }
}

static void serviceTx(uint32_t now) {
  if (bleOk) {
    const bool active = bleActive();
    if (active && !bleWasActive) {                     // klient zapnul notifikace
      resetChan(chBle);
      chBle.seq = 0;
      chBle.liveSeen = liveSeq;
      chBle.wantStatus = true;                         // hned poslat STATUS
      chBle.lastProgressMs = now;
    } else if (!active && bleWasActive) {
      resetChan(chBle);
      liveOn = false;
    }
    bleWasActive = active;
    if (active) serviceBleTx(now);
  }
  serviceUsbTx(now);
}

// ====================================================================================
// BLE pomocne sluzby: prikazy z fronty, MTU, Info
// ====================================================================================
static void serviceBle(uint32_t now) {
  if (!bleOk) return;

  while (cmdTail != cmdHead) {
    NdhCommand c;
    if (ndh_parse_command(cmdBuf[cmdTail], cmdLen[cmdTail], &c)) applyCommand(c, 0);
    cmdTail = (cmdTail + 1) & 7;
  }

  if (!Bluefruit.connected()) {
    mtuTries = 0;
    mtuNextTryAt = now + 3000;
    return;
  }
  const uint16_t mtu = Bluefruit.rawRadio().currentAttMtu();
  if (mtu != infoMtuShown) updateInfo(mtu);

  // kdyz klient MTU/delku paketu sam nezvysil, zkusime to z desky [ODHAD: na hardwaru neoverene]
  if (bleLimit() < 180 && mtuTries < 4 && (int32_t)(now - mtuNextTryAt) >= 0) {
    mtuTries++;
    mtuNextTryAt = now + 2000;
    BLEConnection* conn = Bluefruit.Connection(0);
    if (conn) {
      conn->requestDataLengthUpdate();
      conn->requestMtuExchange(BLE_MTU_WANTED);
    }
  }
}

// ====================================================================================
// USB: prichozi radky (C:<base64> a textove prikazy)
// ====================================================================================
static char rxLine[96];
static uint8_t rxLen = 0;
static bool rxOver = false;
static uint32_t rxLastMs = 0;

static void printStatusText() {
  char j[16];
  fmtF(j, sizeof(j), jerkG, 2);
  logfmt("stav: fw=%s gyro=%s osa=%s prah_razu=%sg prah_zvuku=%u odstup=%ums klid=%s live=%s",
       FW_STRING, zeroOk ? "OK" : "CEKA", barrelOk ? "OK" : "CHYBI", j, (unsigned)micMin,
       (unsigned)gapMs, stillOn ? "zap" : "vyp", liveOn ? "zap" : "vyp");
  logfmt("      vystrelu_v_RAM=%u posledni_id=%u baterie=%u%% (%ld mV) ble=%s mtu=%u limit_ramce=%u",
       (unsigned)shotsInRam(), (unsigned)shotCounter, (unsigned)batteryPct, (long)batteryMv,
       !bleOk ? "nefunguje" : (Bluefruit.connected() ? (bleActive() ? "pripojeno" : "pripojeno, bez notifikaci") : "nepripojeno"),
       (unsigned)((bleOk && Bluefruit.connected()) ? Bluefruit.rawRadio().currentAttMtu() : 0), (unsigned)bleLimit());
}

static void printHelp() {
  logLine("NDH_Zenit " FW_STRING ". Prikazy: ? s d n z k t<g> m<n> o<ms> q0/1 l0/1 r<id> x v");
  logLine("  z=nulovat gyro  k=osa hlavne (hlaven k zemi)  t2.5=prah razu v g  m120=prah zvuku");
  logLine("  o300=odstup ms  q=podminka klidu  l=zivy prenos  r12=znovu poslat vystrel 12");
  logLine("  d=stavovy radek  n=poznamky o zahozenych razech  s=stav  x=vychozi prahy");
  logLine("  v=VYPNOUT desku (System OFF); probudi ji jen kratky stisk tlacitka USER");
}

static void handleText(char* s) {
  NdhCommand c;
  memset(&c, 0, sizeof(c));
  switch (s[0]) {
    case '?': printHelp(); return;
    case 's': printStatusText(); return;
    case 'd': diagOn = !diagOn; logfmt("stavovy radek %s", diagOn ? "zapnut" : "vypnut"); return;
    case 'n': notesOn = !notesOn; logfmt("poznamky o zahozenych razech %s", notesOn ? "zapnuty" : "vypnuty"); return;
    case 'z': c.code = NDH_CMD_ZERO; break;
    case 'k': c.code = NDH_CMD_BARREL; break;
    case 'x':
      jerkG = JERK_DEF; micMin = MIC_DEF; gapMs = GAP_DEF; stillOn = STILL_DEF; markPrefsDirty();
      wantStatusAll();
      logLine("Prahy vraceny na vychozi (osa hlavne zustala).");
      return;
    case 't':
      for (char* p = s; *p; p++) if (*p == ',') *p = '.';
      c.code = NDH_CMD_JERK; c.f = (float)atof(s + 1);
      break;
    case 'm': c.code = NDH_CMD_MIC; c.u16 = (uint16_t)atoi(s + 1); break;
    case 'o': c.code = NDH_CMD_GAP; c.u16 = (uint16_t)atoi(s + 1); break;
    case 'q': c.code = NDH_CMD_STILL; c.u8 = (uint8_t)(atoi(s + 1) != 0); break;
    case 'l': c.code = NDH_CMD_LIVE; c.u8 = (uint8_t)(atoi(s + 1) != 0); break;
    case 'r': c.code = NDH_CMD_RESEND; c.u16 = (uint16_t)atoi(s + 1); break;
    case 'v': c.code = NDH_CMD_POWEROFF; c.u8 = NDH_POWEROFF_MAGIC; break;
    default: return;
  }
  applyCommand(c, 1);
  if (c.code != NDH_CMD_ZERO && c.code != NDH_CMD_BARREL && c.code != NDH_CMD_RESEND &&
      c.code != NDH_CMD_POWEROFF) printStatusText();
}

static void handleLine(char* s, uint8_t n) {
  s[n] = 0;
  if (n >= 2 && s[0] == 'C' && s[1] == ':') {
    uint8_t buf[16];
    const int len = ndh_b64_decode(s + 2, (size_t)(n - 2), buf, sizeof(buf));
    NdhCommand c;
    if (len > 0 && ndh_parse_command(buf, (size_t)len, &c)) applyCommand(c, 1);
    return;
  }
  handleText(s);
}

static void serviceSerialIn(uint32_t now) {
  int budget = 64;
  while (budget-- > 0 && Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch < 0) break;
    rxLastMs = now;
    if (ch == '\n' || ch == '\r') {
      if (rxLen > 0 && !rxOver) handleLine(rxLine, rxLen);
      rxLen = 0;
      rxOver = false;
      continue;
    }
    if (rxLen < sizeof(rxLine) - 1) rxLine[rxLen++] = (char)ch;
    else rxOver = true;
  }
  // Serial Monitor s volbou "No line ending": textovy prikaz se provede po 60 ms ticha.
  // Radky C: (z Web Serial) se timeoutem nikdy nezpracuji, jen koncem radku.
  if (rxLen > 0 && (uint32_t)(now - rxLastMs) > 60) {
    const bool isC = rxLen >= 2 && rxLine[0] == 'C' && rxLine[1] == ':';
    if (!isC) {
      if (!rxOver) handleLine(rxLine, rxLen);
      rxLen = 0;
      rxOver = false;
    } else if ((uint32_t)(now - rxLastMs) > 2000) {      // neuplny radek C: se po 2 s zahodi
      rxLen = 0;
      rxOver = false;
    }
  }
}

// ====================================================================================
// LED (active-low): svieti = ceka na nulu nebo kalibraci osy, rychle blika = chyba IMU,
// kratke bliknuti po vystrelu
// ====================================================================================
static int ledLast = -1;

static void serviceLed(uint32_t now) {
  bool on;
  if (!imuOk) on = ((now / 150) % 2) == 0;
  else on = !zeroOk || !barrelOk;
  if ((int32_t)(ledBlinkUntil - now) > 0) on = !on;
  const int v = on ? LOW : HIGH;
  if (v != ledLast) { digitalWrite(LED_BUILTIN, v); ledLast = v; }
}

// ====================================================================================
// Stavovy radek, baterie, ukladani nastaveni
// ====================================================================================
static uint32_t lastDiagMs = 0;

static void serviceDiag(uint32_t now) {
  if (now - lastDiagMs < 1000) return;
  lastDiagMs = now;
  int32_t m = 0;
  for (int i = 0; i < 5; i++) if (micHist[i] > m) m = micHist[i];
  stMaxMic = m;
  if (diagOn) {
    char r[16], j[16], p[16];
    fmtF(r, sizeof(r), stMaxRot, 1);
    fmtF(j, sizeof(j), stMaxJerk, 2);
    fmtF(p, sizeof(p), jerkG, 2);
    logfmt("stav: vzorku=%lu gyro=%s osa=%s max_otaceni=%s max_raz=%s max_mikrofon=%ld prah=%s vypadlo=%lu zahozeno(nula/odstup/pohyb/zvuk)=%lu/%lu/%lu/%lu",
         (unsigned long)stSamples, zeroOk ? "OK" : "CEKA", barrelOk ? "OK" : "CHYBI", r, j, (long)stMaxMic, p,
         (unsigned long)stDropped, (unsigned long)stRejZero, (unsigned long)stRejGap,
         (unsigned long)stRejMove, (unsigned long)stRejMic);
  }
  stSamples = 0;
  stMaxJerk = 0;
  stMaxRot = 0;
}

static void serviceBattery(uint32_t now) {
  if (capturing || calActive || zeroForce) return;
  if (batteryDone && (uint32_t)(now - batteryAt) < 60000UL) return;
  batteryAt = now;
  measureBattery();                                    // blokuje cca 5+ ms, vypadle vzorky se dopocitaji
}

static void servicePrefs(uint32_t now) {
  if (prefsDirty && !capturing && (uint32_t)(now - prefsDirtyAt) > 2000) saveSettings();
}

// ====================================================================================
// Vypnuti: System OFF s probuzenim tlacitkem USER (prikaz 0x0A, USB text "p")
// Postup podle prikladu LowPowerSystemOffWakeButton z jadra (PowerManager::systemOffNoRetention,
// GPIO SENSE low na tlacitku). Po probuzeni deska nabehne jako po resetu (bez retence RAM),
// nastaveni zustane v Preferences. [NEOVERENO NA HARDWARU, spotreba v System OFF neprirenena]
// ====================================================================================
static PowerManager g_powerManager;
static_assert(kPinUserButton.port == 0, "probuzeni tlacitkem je pripravene jen pro port P0");

static void armButtonWake() {
  (void)Gpio::configure(kPinUserButton, GpioDirection::kInput, GpioPull::kDisabled);
  // probuzeni ze System OFF jde pres GPIO DETECT (SENSE), ne pres obycejne preruseni
  uint32_t cnf = NRF_P0->PIN_CNF[kPinUserButton.pin];
  cnf &= ~GPIO_PIN_CNF_SENSE_Msk;
  cnf |= (GPIO_PIN_CNF_SENSE_Low << GPIO_PIN_CNF_SENSE_Pos);
  NRF_P0->PIN_CNF[kPinUserButton.pin] = cnf;
}

static bool buttonHeld() {
  bool high = true;
  return Gpio::read(kPinUserButton, &high) && !high;   // tlacitko je active-low
}

static void powerOffNow() {
  logLine("Vypinam (System OFF). Probudit: kratky stisk tlacitka USER.");

  if (prefsDirty) saveSettings();                      // nastaveni musi prezit

  // BLE: zakazat znovu zapnuti reklamy, odpojit klienta a pockat (nejvyse 400 ms); bez spojeni se preskoci
  if (bleOk) {
    Bluefruit.Advertising.restartOnDisconnect(false);
    Bluefruit.Advertising.stop();
    BLEConnection* conn = Bluefruit.Connection(0);
    if (Bluefruit.connected() && conn) {
      delay(60);                                       // posledni notifikace z fronty jadra necha odejit
      conn->disconnect();
      const uint32_t t0 = millis();
      while (Bluefruit.connected() && (uint32_t)(millis() - t0) < 400) delay(5);
      Bluefruit.Advertising.stop();
    }
  }

  mic.stopStream();                                    // mikrofon (omezeny timeout v jadre)
  if (imuBusStarted && imuOk) {                        // IMU do power-down (CTRL1_XL, CTRL2_G = 0)
    imuWrite(0x10, 0x00);
    imuWrite(0x11, 0x00);
  }
  BoardControl::setImuMicEnabled(false);

  digitalWrite(LED_BUILTIN, HIGH);                     // LED je active-low: HIGH = zhasnuto
  ledLast = HIGH;
  delay(40);                                           // nechat dojet text na UART (bez Serial.flush, ktery by mohl viset)

  // kdyz je tlacitko drzeno, probuzeni by prislo hned: pockat na pusteni (nejvyse 2 s)
  const uint32_t t1 = millis();
  while (buttonHeld() && (uint32_t)(millis() - t1) < 2000) delay(10);
  delay(20);

  armButtonWake();
  g_powerManager.systemOffNoRetention();               // nevraci se
}

static void servicePowerOff(uint32_t now) {
  if (!powerOffReq) return;
  if (capturing) return;                               // zachyt vystrelu se nejdriv dokonci
  const TxChan& c = (powerOffSrc == 0) ? chBle : chUsb;
  const bool txBusy = c.busy || c.pendN > 0 || c.ready || c.lineLen > 0;
  if (txBusy && (uint32_t)(now - powerOffReqAt) < POWEROFF_TX_WAIT_MS) return;   // dosilat posledni vystrel
  powerOffNow();
}

// ====================================================================================
// setup / loop
// ====================================================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);                      // LED je active-low: LOW = svieti

  memset(&chBle, 0, sizeof(chBle));
  memset(&chUsb, 0, sizeof(chUsb));
  chBle.isBle = true;
  for (int i = 0; i < SLOTS; i++) slots[i].valid = false;

  loadSettings();

  imuOk = imuInit();                                   // neblokuje: pri chybe se zkousi znovu v loop()
  imuRetryAt = millis() + 1000;
  if (!imuOk) wantErrorAll(NDH_ERR_IMU);

  mic.begin(kPinMicClk, kPinMicData, true, 25U, PDM_RATIO_RATIO_Ratio80, PdmEdge::kLeftFalling);
  startMic();

  measureBattery();
  batteryAt = millis();

  bleOk = bleSetup();

  logfmt("NDH_Zenit %s (proto %d). Napis ? pro napovedu.", FW_STRING, NDH_PROTO_VERSION);
  logfmt("BLE: %s", bleOk ? "reklama zapnuta (NDH-Zenit)" : "SELHALO, pracuje jen USB");
  if (!imuOk) logLine("CHYBA: IMU nenalezeno (mas verzi Sense?)");
  if (!barrelOk) logLine("Osa hlavne neni zkalibrovana: hlaven k zemi a posli k");
  logLine("Nech desku 2 s v klidu...");
  chUsb.wantStatus = true;
  chUsb.lastProgressMs = millis();
}

void loop() {
  const uint32_t now = millis();
  serviceMic();
  serviceSerialIn(now);
  serviceBle(now);
  serviceImu(now);
  serviceTx(now);
  serviceLed(now);
  serviceDiag(now);
  serviceBattery(now);
  servicePrefs(now);
  servicePowerOff(now);
}
