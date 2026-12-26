// Host test of the NDH Zenit protocol (no board, no Arduino).
//
// Build and run (from the repository root):
//   g++ -std=c++11 -Wall -Wextra -o /tmp/crc_check firmware/tests/crc_check.cpp && /tmp/crc_check
//
// Checks: CRC-16/CCITT-FALSE ("123456789" = 0x29B1), base64 (RFC 4648 vectors),
// UUIDs (reversed array = canonical string from docs/PROTOCOL.md), field lengths and offsets
// of frames per docs/PROTOCOL.md, shot assembly and CRC over all samples, commands.
// Exits with code 0 if everything matches, otherwise 1.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../NDH_Zenit/protocol.h"

static int g_fail = 0;
static int g_ok = 0;

#define CHECK(cond, ...)                                  \
  do {                                                    \
    if (cond) { g_ok++; }                                 \
    else { g_fail++; printf("FAIL: "); printf(__VA_ARGS__); printf("  [%s:%d]\n", __FILE__, __LINE__); } \
  } while (0)

static void test_crc() {
  const uint8_t s[] = {'1','2','3','4','5','6','7','8','9'};
  const uint16_t c = ndh_crc16(NDH_CRC_INIT, s, 9);
  CHECK(c == 0x29B1, "CRC(123456789) = 0x%04X, expected 0x29B1", c);
  // computing in parts must give the same result as at once
  uint16_t p = NDH_CRC_INIT;
  p = ndh_crc16(p, s, 4);
  p = ndh_crc16(p, s + 4, 5);
  CHECK(p == 0x29B1, "CRC in parts = 0x%04X", p);
  // empty data = init
  CHECK(ndh_crc16(NDH_CRC_INIT, s, 0) == 0xFFFF, "CRC of empty data");
  // compare with a slow bitwise implementation on random data
  srand(12345);
  uint8_t buf[6240];
  for (size_t i = 0; i < sizeof(buf); i++) buf[i] = (uint8_t)(rand() & 0xFF);
  uint16_t slow = 0xFFFF;
  for (size_t i = 0; i < sizeof(buf); i++) {
    slow ^= (uint16_t)(buf[i] << 8);
    for (int b = 0; b < 8; b++) slow = (slow & 0x8000) ? (uint16_t)((slow << 1) ^ 0x1021) : (uint16_t)(slow << 1);
  }
  CHECK(slow == ndh_crc16(NDH_CRC_INIT, buf, sizeof(buf)), "table CRC != bitwise CRC on 6240 B");
}

static void b64_case(const char* plain, const char* expect) {
  char out[64];
  const size_t n = ndh_b64_encode((const uint8_t*)plain, strlen(plain), out);
  CHECK(strcmp(out, expect) == 0 && n == strlen(expect), "base64('%s') = '%s', expected '%s'", plain, out, expect);
  uint8_t back[64];
  const int m = ndh_b64_decode(expect, strlen(expect), back, sizeof(back));
  CHECK(m == (int)strlen(plain) && memcmp(back, plain, strlen(plain)) == 0, "base64 decoding '%s'", expect);
}

static void test_base64() {
  b64_case("", "");
  b64_case("f", "Zg==");
  b64_case("fo", "Zm8=");
  b64_case("foo", "Zm9v");
  b64_case("foob", "Zm9vYg==");
  b64_case("fooba", "Zm9vYmE=");
  b64_case("foobar", "Zm9vYmFy");
  // without padding and with a line end
  uint8_t o[8];
  CHECK(ndh_b64_decode("Zm9vYg", 6, o, sizeof(o)) == 4, "decode without padding");
  CHECK(ndh_b64_decode("Zm9vYg==\r\n", 10, o, sizeof(o)) == 4, "decode with CRLF");
  CHECK(ndh_b64_decode("Zm9v!g", 6, o, sizeof(o)) == -1, "decode bad character");
  CHECK(ndh_b64_decode("Z", 1, o, sizeof(o)) == -1, "decode bad length");
  CHECK(ndh_b64_decode("Zm9vYmFy", 8, o, 3) == -1, "decode small buffer");
  // random data: round trip of 1..40 bytes
  srand(7);
  for (int n = 1; n <= 40; n++) {
    uint8_t d[40], r[40];
    char e[80];
    for (int i = 0; i < n; i++) d[i] = (uint8_t)(rand() & 0xFF);
    const size_t l = ndh_b64_encode(d, n, e);
    CHECK(l == (size_t)(4 * ((n + 2) / 3)), "base64 length for %d B", n);
    CHECK(ndh_b64_decode(e, l, r, sizeof(r)) == n && memcmp(d, r, n) == 0, "round trip base64 %d B", n);
  }
}

static void uuid_str(const uint8_t le[16], char* out) {
  uint8_t b[16];
  for (int i = 0; i < 16; i++) b[i] = le[15 - i];
  snprintf(out, 37, "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
           b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
}

static void test_uuid() {
  const uint8_t svc[16] = NDH_UUID_LE(0x01);
  const uint8_t ctl[16] = NDH_UUID_LE(0x02);
  const uint8_t dat[16] = NDH_UUID_LE(0x03);
  const uint8_t inf[16] = NDH_UUID_LE(0x04);
  char s[37];
  uuid_str(svc, s); CHECK(strcmp(s, "d5b00001-dce6-481c-8339-f16796477682") == 0, "service UUID: %s", s);
  uuid_str(ctl, s); CHECK(strcmp(s, "d5b00002-dce6-481c-8339-f16796477682") == 0, "UUID Control: %s", s);
  uuid_str(dat, s); CHECK(strcmp(s, "d5b00003-dce6-481c-8339-f16796477682") == 0, "UUID Data: %s", s);
  uuid_str(inf, s); CHECK(strcmp(s, "d5b00004-dce6-481c-8339-f16796477682") == 0, "UUID Info: %s", s);
}

static float f32at(const uint8_t* p) { return ndh_get_f32(p); }

static void test_header() {
  NdhShotMeta m;
  memset(&m, 0, sizeof(m));
  m.id = 0x1234; m.n = NDH_SHOT_SAMPLES; m.t0 = NDH_SHOT_T0_INDEX; m.rate10 = 4160;
  m.gyroDpsPerLsb = 0.0175f; m.accGPerLsb = 0.000244f;
  m.bias[0] = 12.5f; m.bias[1] = -7.25f; m.bias[2] = 300.0f;
  m.peakJerkG = 9.75f; m.peakMic = 271; m.tMs = 0xA1B2C3D4u;
  m.fw[0] = 0; m.fw[1] = 1; m.fw[2] = 0;
  m.axis[0] = 0.0f; m.axis[1] = -0.5f; m.axis[2] = 0.75f;
  uint8_t f[80];
  memset(f, 0xEE, sizeof(f));
  const size_t len = ndh_build_header(f, 7, m);
  CHECK(len == 58, "delka SHOT_HEADER = %zu", len);
  CHECK(f[0] == 0x01 && f[1] == 7, "header type/sequence");
  const uint8_t* p = f + 2;
  CHECK(p[0] == 'D' && p[1] == 'F' && p[2] == 1, "magic and version");
  CHECK(ndh_get_u16(p + 3) == 0x1234, "id");
  CHECK(ndh_get_u16(p + 5) == 520, "n");
  CHECK(ndh_get_u16(p + 7) == 415, "t0 index");
  CHECK(ndh_get_u16(p + 9) == 4160, "rate10");
  CHECK(f32at(p + 11) == 0.0175f, "gyro LSB");
  CHECK(f32at(p + 15) == 0.000244f, "accel LSB");
  CHECK(f32at(p + 19) == 12.5f && f32at(p + 23) == -7.25f && f32at(p + 27) == 300.0f, "bias");
  CHECK(f32at(p + 31) == 9.75f, "peak jerk");
  CHECK(ndh_get_u16(p + 35) == 271, "peak mic");
  CHECK(ndh_get_u32(p + 37) == 0xA1B2C3D4u, "time since power-on");
  CHECK(p[41] == 0 && p[42] == 1 && p[43] == 0, "FW version");
  CHECK(f32at(p + 44) == 0.0f && f32at(p + 48) == -0.5f && f32at(p + 52) == 0.75f, "barrel axis");
  CHECK(f[58] == 0xEE, "header did not write past the end");
  // fixed bytes: id 0x1234 little-endian = 34 12
  CHECK(p[3] == 0x34 && p[4] == 0x12, "id is little-endian");
  // 0.0175f = 0x3C8F5C29 -> 29 5C 8F 3C
  CHECK(p[11] == 0x29 && p[12] == 0x5C && p[13] == 0x8F && p[14] == 0x3C, "float32 LE bytes");
}

static void test_status_live_error_end() {
  NdhStatus s;
  memset(&s, 0, sizeof(s));
  s.battery = 255; s.cal = 3; s.jerkG = 2.0f; s.mic = 100; s.gapMs = 1000; s.live = 1;
  s.fw[1] = 2; s.shotsInRam = 5; s.lastId = 0xBEEF; s.axis[0] = 1; s.axis[1] = 0; s.axis[2] = -1;
  s.uptimeMs = 0xA1B2C3D4u;
  uint8_t f[64];
  memset(f, 0xEE, sizeof(f));
  CHECK(NDH_STATUS_PAYLOAD == 33 && NDH_STATUS_FRAME == 35, "STATUS constants (33 B payload, 35 B frame)");
  CHECK(ndh_build_status(f, 9, s) == 35, "STATUS length");
  CHECK(f[35] == 0xEE, "STATUS did not write past the end");
  CHECK(f[0] == 0x10 && f[1] == 9, "status type/sequence");
  const uint8_t* p = f + 2;
  CHECK(p[0] == 255 && p[1] == 3, "battery and calibration");
  CHECK(f32at(p + 2) == 2.0f, "shock threshold");
  CHECK(ndh_get_u16(p + 6) == 100 && ndh_get_u16(p + 8) == 1000, "sound threshold and gap");
  CHECK(p[10] == 1, "live");
  CHECK(p[11] == 0 && p[12] == 2 && p[13] == 0, "FW version in STATUS");
  CHECK(p[14] == 5, "number of shots in RAM");
  CHECK(ndh_get_u16(p + 15) == 0xBEEF, "last id");
  CHECK(f32at(p + 17) == 1.0f && f32at(p + 21) == 0.0f && f32at(p + 25) == -1.0f, "axis in STATUS");
  CHECK(ndh_get_u32(p + 29) == 0xA1B2C3D4u, "uptime_ms in STATUS (offset 29)");
  // little-endian: D4 C3 B2 A1 at frame offsets 31..34
  CHECK(f[31] == 0xD4 && f[32] == 0xC3 && f[33] == 0xB2 && f[34] == 0xA1, "uptime_ms is little-endian");

  uint8_t smp[48];
  for (int i = 0; i < 48; i++) smp[i] = (uint8_t)i;
  CHECK(ndh_build_live(f, 1, smp) == 50 && f[0] == 0x20 && memcmp(f + 2, smp, 48) == 0, "LIVE");
  CHECK(ndh_build_error(f, 2, NDH_ERR_UNKNOWN_SHOT) == 3 && f[0] == 0x30 && f[2] == 4, "ERROR");
  CHECK(ndh_build_end(f, 3, 0x1234, 0xABCD) == 6 && f[0] == 3 && ndh_get_u16(f + 2) == 0x1234 &&
        ndh_get_u16(f + 4) == 0xABCD, "SHOT_END");
}

// assembles a shot from frames exactly as the app will: consecutive chunks without gaps + CRC
static void test_shot_assembly(uint16_t frameLimit) {
  static uint8_t data[NDH_SHOT_SAMPLES * NDH_SAMPLE_BYTES];
  for (int k = 0; k < NDH_SHOT_SAMPLES; k++) {
    int16_t g[3] = {(int16_t)(k), (int16_t)(-k), (int16_t)(k * 3)};
    int16_t a[3] = {(int16_t)(1000 + k), (int16_t)(-2000), (int16_t)(32767 - k)};
    ndh_pack_sample(data + k * NDH_SAMPLE_BYTES, g, a);
  }
  const uint16_t crc = ndh_crc16(NDH_CRC_INIT, data, sizeof(data));

  const uint16_t per = ndh_chunk_samples(frameLimit);
  CHECK(per >= 1, "at least 1 sample per chunk for limit %u", frameLimit);
  static uint8_t rx[NDH_SHOT_SAMPLES * NDH_SAMPLE_BYTES];
  memset(rx, 0, sizeof(rx));
  uint16_t off = 0;
  int frames = 0;
  uint8_t seq = 0;
  bool seqOk = true, sizeOk = true;
  while (off < NDH_SHOT_SAMPLES) {
    uint16_t cnt = NDH_SHOT_SAMPLES - off;
    if (cnt > per) cnt = per;
    uint8_t f[NDH_MAX_FRAME + 16];
    const size_t len = ndh_build_chunk(f, seq++, off, data + off * NDH_SAMPLE_BYTES, cnt);
    if (len > frameLimit) sizeOk = false;
    // "receive"
    if (f[0] != NDH_T_SHOT_CHUNK) seqOk = false;
    const uint16_t rOff = ndh_get_u16(f + 2);
    const uint16_t rCnt = (uint16_t)((len - 4) / NDH_SAMPLE_BYTES);
    if (rOff != off) seqOk = false;
    memcpy(rx + rOff * NDH_SAMPLE_BYTES, f + 4, (size_t)rCnt * NDH_SAMPLE_BYTES);
    off = (uint16_t)(off + rCnt);
    frames++;
  }
  CHECK(sizeOk, "no frame exceeded limit %u", frameLimit);
  CHECK(seqOk, "chunk offsets are continuous (limit %u)", frameLimit);
  CHECK(memcmp(rx, data, sizeof(data)) == 0, "assembled shot = original data (limit %u)", frameLimit);
  CHECK(ndh_crc16(NDH_CRC_INIT, rx, sizeof(rx)) == crc, "CRC of the assembled shot (limit %u)", frameLimit);
  printf("  frame limit %3u B -> %2u samples per chunk -> %3d chunks\n", frameLimit, per, frames);
  // t=0 is at index 415: sample 415 has g[0] = 415
  const uint8_t* t0 = data + NDH_SHOT_T0_INDEX * NDH_SAMPLE_BYTES;
  CHECK(ndh_get_u16(t0) == 415, "sample at index t0");
}

static void test_commands() {
  NdhCommand c;
  uint8_t d[8];
  d[0] = 0x01; CHECK(ndh_parse_command(d, 1, &c) && c.code == 0x01, "cmd 01");
  d[0] = 0x02; CHECK(ndh_parse_command(d, 1, &c) && c.code == 0x02, "cmd 02");
  d[0] = 0x07; CHECK(ndh_parse_command(d, 1, &c) && c.code == 0x07, "cmd 07");
  d[0] = 0x03; ndh_put_f32(d + 1, 2.5f);
  CHECK(ndh_parse_command(d, 5, &c) && c.code == 3 && c.f == 2.5f, "cmd 03 f32");
  CHECK(!ndh_parse_command(d, 4, &c), "cmd 03 short");
  d[0] = 0x04; ndh_put_u16(d + 1, 150);
  CHECK(ndh_parse_command(d, 3, &c) && c.u16 == 150, "cmd 04");
  d[0] = 0x05; ndh_put_u16(d + 1, 700);
  CHECK(ndh_parse_command(d, 3, &c) && c.u16 == 700, "cmd 05");
  d[0] = 0x08; ndh_put_u16(d + 1, 0x1234);
  CHECK(ndh_parse_command(d, 3, &c) && c.u16 == 0x1234, "cmd 08");
  CHECK(!ndh_parse_command(d, 2, &c), "cmd 08 short");
  d[0] = 0x06; d[1] = 1;
  CHECK(ndh_parse_command(d, 2, &c) && c.u8 == 1, "cmd 06");
  d[0] = 0x09; d[1] = 0;
  CHECK(ndh_parse_command(d, 2, &c) && c.code == 9 && c.u8 == 0, "cmd 09");
  d[0] = 0x0A; d[1] = NDH_POWEROFF_MAGIC;
  CHECK(ndh_parse_command(d, 2, &c) && c.code == 0x0A && c.u8 == 0xA5, "cmd 0A POWER_OFF with magic 0xA5");
  d[1] = 0x00;
  CHECK(ndh_parse_command(d, 2, &c) && c.code == 0x0A && c.u8 != NDH_POWEROFF_MAGIC, "cmd 0A with another parameter parses (the sketch ignores it)");
  CHECK(!ndh_parse_command(d, 1, &c), "cmd 0A without a parameter");
  d[0] = 0x55;
  CHECK(!ndh_parse_command(d, 1, &c), "unknown command");
  CHECK(!ndh_parse_command(d, 0, &c), "empty command");

  // the whole string as on USB: C:<base64>
  uint8_t cmd[5];
  cmd[0] = 0x05; ndh_put_u16(cmd + 1, 500);
  char b64[16];
  ndh_b64_encode(cmd, 3, b64);
  uint8_t back[8];
  const int n = ndh_b64_decode(b64, strlen(b64), back, sizeof(back));
  CHECK(n == 3 && ndh_parse_command(back, n, &c) && c.code == 5 && c.u16 == 500, "C:%s -> gap 500 ms", b64);
}

int main() {
  printf("NDH Zenit protocol, host test\n");
  test_crc();
  test_base64();
  test_uuid();
  test_header();
  test_status_live_error_end();
  printf("shot assembly:\n");
  test_shot_assembly(20);                    // MTU 23 without length extension (but the header does not fit)
  test_shot_assembly(100);
  test_shot_assembly(244);                   // MTU 247
  test_shot_assembly(NDH_MAX_FRAME);
  test_commands();
  printf("%d checks passed, %d failed\n", g_ok, g_fail);
  printf(g_fail == 0 ? "RESULT: OK\n" : "RESULT: FAIL\n");
  return g_fail == 0 ? 0 : 1;
}
