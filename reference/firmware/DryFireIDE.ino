/*
  DryFireIDE - XIAO nRF54L15 Sense, evaluation directly in the Arduino IDE (115200)

  Commands (type into the Serial Monitor / Plotter and press Enter):
    d      status line on/off (off after start)
    k      barrel direction calibration: muzzle to the ground, hold still, send k
    g      toggle text <-> graph for the Serial Plotter (redraws the last shot right away)
    p      print the last shot again
    t2     detection sensitivity in g (smaller number = more sensitive)

  Score and advice are indicative only, not yet verified on data from a gun.
*/

#include <Arduino.h>
#include <Preferences.h>
#include "nrf54l15_hal.h"

using namespace xiao_nrf54l15;

// must be up here: the Arduino IDE inserts function declarations before the first function
struct Sample { int16_t g[3]; int16_t a[3]; uint32_t t; };

#define LEVAK 0                       // 1 = left-handed shooter (mirrors the advice)

static const int PRE_N  = 416;        // 1 s before the click (416 Hz)
static const int POST_N = 104;        // 0.25 s after
static const int RING_N = 600;
static const float DPS_PER_LSB = 0.0175f;
static const float G_PER_LSB   = 0.000244f;

static float thresholdG = 2.0f;       // measured click: shock about 9-11 g
static const int32_t MIC_MIN = 100;   // measured click: about 265-275, a tap below 20
static bool graphMode = false;
static bool diag = false;              // status line every second (command d)
static float barrel[3] = {1, 0, 0};   // barrel direction in board coordinates
static bool barrelOk = false;
static Preferences prefs;

// ---------- IMU ----------
static Twim imuBus(nrf54l15::TWIM30_BASE);
static bool imuWrite(uint8_t reg, uint8_t val) {
  const uint8_t b[2] = {reg, val};
  return imuBus.write(0x6A, b, 2, 300000UL);
}
static bool imuRead(uint8_t reg, uint8_t* dst, size_t n) {
  return imuBus.writeRead(0x6A, &reg, 1, dst, n, 400000UL);
}

static Sample ring[RING_N];
static int head = 0, filled = 0;
static const Sample& past(int back) { return ring[(head + RING_N - 1 - back) % RING_N]; }

static bool readSample(Sample& s) {
  uint8_t status = 0, r[12];
  if (!imuRead(0x1E, &status, 1) || (status & 0x03) != 0x03) return false;
  if (!imuRead(0x22, r, 12)) return false;
  memcpy(s.g, r, 6);
  memcpy(s.a, r + 6, 6);
  s.t = micros();
  return true;
}

static void pushSample(const Sample& s) {
  ring[head] = s;
  head = (head + 1) % RING_N;
  if (filled < RING_N) filled++;
}

// ---------- microphone (informative only) ----------
static const size_t MIC_N = 160;
static Pdm mic;
alignas(4) static int16_t micBuf[3][MIC_N];
static uint8_t nextBuf = 1;
static int32_t micHist[5] = {0};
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

// ---------- gyro zero: taken whenever the board is still for 2 s ----------
static float zero[3] = {0, 0, 0};
static bool zeroOk = false;
static void updateZero(const int16_t g[3]) {
  static int32_t sum[3];
  static int16_t lo[3], hi[3];
  static int n = 0;
  for (int i = 0; i < 3; i++) {
    if (n == 0) { sum[i] = 0; lo[i] = hi[i] = g[i]; }
    sum[i] += g[i];
    if (g[i] < lo[i]) lo[i] = g[i];
    if (g[i] > hi[i]) hi[i] = g[i];
  }
  for (int i = 0; i < 3; i++)
    if (hi[i] - lo[i] > 200) { n = 0; return; }
  if (++n < 832) return;
  bool ok = true;
  for (int i = 0; i < 3; i++)
    if (abs(sum[i] / n) > 1140) ok = false;
  if (ok) {
    for (int i = 0; i < 3; i++) zero[i] = (float)sum[i] / n;
    if (!zeroOk && !graphMode) Serial.println("Gyro vynulovano, muzes zacit.");
    zeroOk = true;
  }
  n = 0;
}

// ---------- vectors ----------
static float dot(const float* a, const float* b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
static void cross(const float* a, const float* b, float* o) {
  o[0] = a[1]*b[2] - a[2]*b[1];
  o[1] = a[2]*b[0] - a[0]*b[2];
  o[2] = a[0]*b[1] - a[1]*b[0];
}
static bool normalize(float* v) {
  const float n = sqrtf(dot(v, v));
  if (n < 0.3f) return false;
  for (int i = 0; i < 3; i++) v[i] /= n;
  return true;
}

// ---------- last shot ----------
static const int N = PRE_N + POST_N;
static float tx[N], ty[N];            // trace in mrad, + right, + up
static float dtS = 1.0f / 416;
static float lastJerk = 0;
static int32_t lastMic = 0;
static int shotNo = 0;
static float scoreSum = 0;
static bool haveShot = false;
static float mHold, mPress, mAfter, mDirX, mDirY;
static int mScore;
static float mImpX, mImpY;            // where the hit would go from the aim point, cm at 10 m

static int idx(float ms) {            // sample index at time ms from the click
  int i = PRE_N - 1 + (int)lroundf(ms / 1000.0f / dtS);
  return i < 0 ? 0 : (i >= N ? N - 1 : i);
}

static bool analyze() {
  float up[3] = {0, 0, 0};
  for (int b = POST_N + 104; b < POST_N + 208; b++)
    for (int i = 0; i < 3; i++) up[i] += past(b).a[i] * G_PER_LSB / 104;
  const float d = dot(up, barrel);
  for (int i = 0; i < 3; i++) up[i] -= d * barrel[i];
  if (!normalize(up)) {
    Serial.println("Hlaven miri temer svisle nebo spatna kalibrace (k).");
    return false;
  }
  float right[3];
  cross(barrel, up, right);

  dtS = (past(0).t - past(N - 1).t) / 1e6f / (N - 1);
  float x = 0, y = 0;
  for (int k = 0; k < N; k++) {
    const Sample& s = past(N - 1 - k);
    float w[3], v[3];
    for (int i = 0; i < 3; i++) w[i] = (s.g[i] - zero[i]) * DPS_PER_LSB * 0.0174533f;  // rad/s
    cross(w, barrel, v);              // where the muzzle is moving
    x += dot(v, right) * dtS * 1000;
    y += dot(v, up) * dtS * 1000;
    tx[k] = x;
    ty[k] = y;
  }
  const int brk = idx(-10);           // just before the striker hits
  const float bx = tx[brk], by = ty[brk];
  for (int k = 0; k < N; k++) { tx[k] -= bx; ty[k] -= by; }

  const int h0 = idx(-1000), h1 = idx(-250);
  float cx = 0, cy = 0, sq = 0;
  for (int k = h0; k < h1; k++) { cx += tx[k]; cy += ty[k]; }
  cx /= (h1 - h0);
  cy /= (h1 - h0);
  for (int k = h0; k < h1; k++) sq += (tx[k] - cx) * (tx[k] - cx) + (ty[k] - cy) * (ty[k] - cy);
  mHold = sqrtf(sq / (h1 - h0));
  mImpX = -cx;                        // aim point = average during aiming
  mImpY = -cy;

  mPress = 0;
  for (int k = h1; k <= brk; k++) mPress = max(mPress, hypotf(tx[k], ty[k]));
  mAfter = 0;
  for (int k = idx(30); k < N; k++) mAfter = max(mAfter, hypotf(tx[k], ty[k]));
  mDirX = -tx[idx(-100)];             // motion over the last 100 ms
  mDirY = -ty[idx(-100)];
  mScore = constrain((int)lroundf(100 - 3 * mPress), 0, 100);
  return true;
}

static const char* advice(int hour) {
  switch (hour) {
    case 12: return "Na konci jsi zvedl zapesti. Drz ho pevne a nehybej s nim.";
    case 1: case 2: return "Zatlacil jsi dlani, jako bys cekal ranu. Stisk drz porad stejne.";
    case 3: return "Tlacil jsi palcem, nebo mas na spousti moc prstu.";
    case 4: case 5: return "Pri mackani jsi stiskl celou ruku. Hybat se ma jen ukazovacek.";
    case 6: return "Na konci hlaven klesla. Necekej ranu a nesklapej zapesti.";
    case 7: case 8: return "Trhl jsi spousti. Mackej pomalu a plynule, rana te ma prekvapit.";
    case 9: return "Zkus dat na spoust o trochu vic prstu.";
    default: return "Zatlacil jsi zbran dopredu, jako bys cekal zpetny raz.";
  }
}

// centre (+) = where you aimed, X = where the hit would go
static void drawTarget() {
  const int W = 41, H = 17;
  char grid[H][W + 1];
  for (int r = 0; r < H; r++) { memset(grid[r], ' ', W); grid[r][W] = 0; grid[r][W/2] = '|'; }
  memset(grid[H/2], '-', W);
  grid[H/2][W/2] = '+';
  float span = max(4.0f, max(fabsf(mImpX), fabsf(mImpY)));
  for (int k = idx(-600); k <= idx(-10); k++)
    span = max(span, max(fabsf(tx[k] + mImpX), fabsf(ty[k] + mImpY)));
  for (int k = idx(-600); k <= idx(-10); k++) {
    const int c = W/2 + (int)lroundf((tx[k] + mImpX) / span * (W/2));
    const int r = H/2 - (int)lroundf((ty[k] + mImpY) / span * (H/2));
    grid[r][c] = k < idx(-250) ? '.' : 'o';
  }
  grid[H/2 - (int)lroundf(mImpY / span * (H/2))][W/2 + (int)lroundf(mImpX / span * (W/2))] = 'X';
  for (int r = 0; r < H; r++) Serial.println(grid[r]);
  Serial.print("+ kam jsi miril   X kam by sla rana   o mackani   (okraj = ");
  Serial.print(span, 0);
  Serial.println(" cm na 10 m)");
}

static void printImpact() {
  Serial.print("Rana by sla: ");
  const bool side = fabsf(mImpX) >= 1, vert = fabsf(mImpY) >= 1;
  if (!side && !vert) { Serial.println("na stred"); return; }
  if (side) {
    Serial.print(fabsf(mImpX), 0);
    Serial.print(mImpX > 0 ? " cm vpravo" : " cm vlevo");
  }
  if (side && vert) Serial.print(" a ");
  if (vert) {
    Serial.print(fabsf(mImpY), 0);
    Serial.print(mImpY > 0 ? " cm nahoru" : " cm dolu");
  }
  Serial.println("  (na 10 m)");
}

static void printText() {
  Serial.println();
  Serial.print("=== VYSTREL #"); Serial.print(shotNo);
  Serial.print("   SKORE "); Serial.print(mScore);
  Serial.print(" ze 100   (prumer "); Serial.print(scoreSum / shotNo, 0); Serial.println(")");
  printImpact();
  const float len = hypotf(mDirX, mDirY);
  if (len < 1.5f) {
    Serial.println("Spoust: cista, pred ranou jsi neuhnul.");
  } else {
    const float x = LEVAK ? -mDirX : mDirX;
    int hour = (int)lroundf(atan2f(x, mDirY) / 0.5235988f);
    hour = (hour + 12) % 12;
    if (hour == 0) hour = 12;
    Serial.print("Spoust: "); Serial.println(advice(hour));
  }
  drawTarget();
  if (diag) {
    Serial.print("klid="); Serial.print(mHold, 1);
    Serial.print(" mackani="); Serial.print(mPress, 1);
    Serial.print(" raz="); Serial.print(lastJerk, 2);
    Serial.print(" mikrofon="); Serial.println(lastMic);
  }
}

// 50 points of 20 ms = exactly one Serial Plotter screen
static void printGraph() {
  for (int p = 0; p < 50; p++) {
    const int ms = -750 + p * 20;
    const int k = idx(ms);
    Serial.print("vpravo:"); Serial.print(tx[k], 2);
    Serial.print(",nahoru:"); Serial.print(ty[k], 2);
    Serial.print(",mackani:"); Serial.print(ms >= -250 && ms < 0 ? 5 : 0);
    Serial.print(",vystrel:"); Serial.println(ms >= -10 && ms < 10 ? 10 : 0);
  }
}

static void report() { if (graphMode) printGraph(); else printText(); }

static void resetAfterPause() {       // nothing was measured during printing
  filled = 0;
  mic.stopStream();
  startMic();
}

static void calibrateBarrel() {
  float a[3] = {0, 0, 0};
  Sample s;
  const uint32_t start = millis();
  int n = 0;
  while (n < 200 && millis() - start < 2000) {
    if (!readSample(s)) continue;
    for (int i = 0; i < 3; i++) a[i] += s.a[i] * G_PER_LSB;
    n++;
  }
  if (n < 200) { Serial.println("Kalibrace selhala, zkus znovu."); return; }
  for (int i = 0; i < 3; i++) a[i] = -a[i] / n;   // muzzle down: up = opposite of the barrel
  if (!normalize(a)) { Serial.println("Kalibrace selhala, zkus znovu."); return; }
  memcpy(barrel, a, sizeof(barrel));
  barrelOk = true;
  prefs.putBytes("barrel", barrel, sizeof(barrel));
  Serial.print("Hlaven ulozena: ");
  for (int i = 0; i < 3; i++) { Serial.print(barrel[i], 2); Serial.print(' '); }
  Serial.println();
}

static void handleCommand() {
  if (!Serial.available()) return;
  delay(10);
  char cmd[16] = {0};
  int n = 0;
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (n < 15 && c != '\r' && c != '\n') cmd[n++] = c;
  }
  if (cmd[0] == 'k') calibrateBarrel();
  else if (cmd[0] == 'g') { graphMode = !graphMode; if (haveShot) report(); else if (!graphMode) Serial.println("textovy rezim"); }
  else if (cmd[0] == 'd') { diag = !diag; return; }
  else if (cmd[0] == 'p') { if (haveShot) report(); }
  else if (cmd[0] == 't') {
    for (char* c = cmd; *c; c++) if (*c == ',') *c = '.';
    const float v = atof(cmd + 1);
    if (v >= 0.05f && v <= 8.0f) thresholdG = v;
    Serial.print("citlivost "); Serial.print(thresholdG, 2); Serial.println(" g");
  } else return;
  resetAfterPause();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  BoardControl::setImuMicEnabled(true);
  delay(30);
  imuBus.begin(kPinImuScl, kPinImuSda, TwimFrequency::k400k);
  uint8_t who = 0;
  while (!imuRead(0x0F, &who, 1) || who != 0x6A) { Serial.println("CHYBA: IMU nenalezeno"); delay(1000); }
  imuWrite(0x12, 0x44);
  imuWrite(0x10, 0x6C);               // 416 Hz, +-8 g
  imuWrite(0x11, 0x64);               // 416 Hz, +-500 dps

  prefs.begin("dryfire", false);
  barrelOk = prefs.getBytes("barrel", barrel, sizeof(barrel)) == sizeof(barrel);

  mic.begin(kPinMicClk, kPinMicData, true, 25U, PDM_RATIO_RATIO_Ratio80, PdmEdge::kLeftFalling);
  startMic();

  Serial.println("DryFireIDE. Prikazy: k, g, p, d, t2");
  if (!barrelOk) Serial.println("Nejdriv kalibrace: hlaven k zemi a posli k");
  Serial.println("Nech 2 s v klidu...");
}

void loop() {
  static int16_t prevA[3] = {0, 0, 0};
  static int postCount = 0;
  static uint32_t lastShot = 0, lastNote = 0;

  handleCommand();
  serviceMic();

  // status line: shows whether sampling runs and how strong the signals are
  static uint32_t lastDiag = 0;
  static int samples = 0;
  static float maxJerk = 0, maxRot = 0;
  static int32_t maxMic = 0;
  for (int i = 0; i < 5; i++) maxMic = max(maxMic, micHist[i]);
  if (millis() - lastDiag >= 1000) {
    if (diag && !graphMode) {
      Serial.print("stav: vzorku="); Serial.print(samples);
      Serial.print(" gyro="); Serial.print(zeroOk ? "OK" : "CEKA");
      Serial.print(" max_otaceni="); Serial.print(maxRot, 1);
      Serial.print(" max_raz="); Serial.print(maxJerk, 2);
      Serial.print(" max_mikrofon="); Serial.print(maxMic);
      Serial.print(" prah="); Serial.println(thresholdG, 2);
    }
    lastDiag = millis();
    samples = 0;
    maxJerk = 0;
    maxRot = 0;
    maxMic = 0;
  }

  Sample s;
  if (!readSample(s)) return;
  pushSample(s);

  float d2 = 0;
  for (int i = 0; i < 3; i++) {
    const float d = ((int32_t)s.a[i] - prevA[i]) * G_PER_LSB;
    d2 += d * d;
    prevA[i] = s.a[i];
  }
  const float jerk = sqrtf(d2);

  samples++;
  if (jerk > maxJerk) maxJerk = jerk;
  for (int i = 0; i < 3; i++) maxRot = max(maxRot, fabsf((s.g[i] - zero[i]) * DPS_PER_LSB));

  if (!capturing) {
    updateZero(s.g);
    if (!zeroOk || filled < RING_N || millis() - lastShot < 1500 || jerk < 0.4f * thresholdG) return;
    int32_t motion = 0;               // motion 0.5 to 0.2 s before the shock
    for (int b = 83; b < 208; b++)
      for (int i = 0; i < 3; i++) motion += abs(past(b).g[i] - (int32_t)zero[i]);
    const bool still = motion / 125 < 1140;   // < about 20 dps
    if (jerk >= thresholdG && still) {
      capturing = true;
      postCount = 0;
      lastJerk = jerk;
      micPeak = 0;
      for (int i = 0; i < 5; i++) micPeak = max(micPeak, micHist[i]);
    } else if (!graphMode && millis() - lastNote > 500) {
      lastNote = millis();
      Serial.print(still ? "(slaby raz " : "(raz za pohybu, ignoruji: ");
      Serial.print(jerk, 2);
      Serial.println(" g)");
    }
    return;
  }

  if (jerk > lastJerk) lastJerk = jerk;
  if (++postCount < POST_N) return;

  capturing = false;
  lastMic = micPeak;
  if (lastMic < MIC_MIN) {            // shock without sound = a tap, not a click
    if (!graphMode) {
      Serial.print("(raz bez cvaknuti, ignoruji: mikrofon=");
      Serial.print(lastMic);
      Serial.println(")");
    }
    return;
  }
  if (!barrelOk && !graphMode) Serial.println("POZOR: bez kalibrace (k) smery nesedi.");
  if (analyze()) {
    haveShot = true;
    shotNo++;
    scoreSum += mScore;
    report();
  }
  lastShot = millis();
  resetAfterPause();
}
