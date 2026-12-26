/*
  protocol.h - NDH Zenit binary protocol v1 (docs/PROTOCOL.md), no Arduino dependency.

  This header is compiled twice: in the Arduino sketch (NDH_Zenit.ino) and on a computer
  (firmware/tests/crc_check.cpp, g++), so it contains nothing from the Arduino core.
  All numbers on the wire are little-endian, written byte by byte (machine independent).

  Nothing here judges motion. Only frame encoding and decoding, CRC and base64.
*/
#ifndef NDH_PROTOCOL_H
#define NDH_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

// ---------- protocol constants ----------
#define NDH_PROTO_VERSION    1
#define NDH_SHOT_SAMPLES     520     // 416 before t=0 (including the t=0 sample at index 415) + 104 after
#define NDH_SHOT_T0_INDEX    415
#define NDH_SAMPLE_BYTES     12      // gx,gy,gz,ax,ay,az as int16 LE
#define NDH_LIVE_SAMPLES     4

// frame types (Data)
#define NDH_T_SHOT_HEADER    0x01
#define NDH_T_SHOT_CHUNK     0x02
#define NDH_T_SHOT_END       0x03
#define NDH_T_STATUS         0x10
#define NDH_T_LIVE           0x20
#define NDH_T_ERROR          0x30

// commands (Control)
#define NDH_CMD_ZERO         0x01
#define NDH_CMD_BARREL       0x02
#define NDH_CMD_JERK         0x03
#define NDH_CMD_MIC          0x04
#define NDH_CMD_GAP          0x05
#define NDH_CMD_LIVE         0x06
#define NDH_CMD_STATUS       0x07
#define NDH_CMD_RESEND       0x08
#define NDH_CMD_STILL        0x09    // added beyond the specification, see PROTOCOL.md
#define NDH_CMD_POWEROFF     0x0A    // power off (System OFF); the u8 parameter must be NDH_POWEROFF_MAGIC
#define NDH_POWEROFF_MAGIC   0xA5    // any other value (or a missing parameter) = the command is ignored

// error codes (ERROR)
#define NDH_ERR_IMU          1
#define NDH_ERR_ZERO         2
#define NDH_ERR_BARREL       3
#define NDH_ERR_UNKNOWN_SHOT 4
#define NDH_ERR_FULL         5

// payload and whole-frame lengths (frame = type + sequence + payload)
#define NDH_HEADER_PAYLOAD   56
#define NDH_STATUS_PAYLOAD   33      // 29 B older firmware (0.1.x) + u32 uptime_ms at the end
#define NDH_LIVE_PAYLOAD     48
#define NDH_END_PAYLOAD      4
#define NDH_ERROR_PAYLOAD    1
#define NDH_HEADER_FRAME     (2 + NDH_HEADER_PAYLOAD)   // 58
#define NDH_STATUS_FRAME     (2 + NDH_STATUS_PAYLOAD)   // 35
#define NDH_LIVE_FRAME       (2 + NDH_LIVE_PAYLOAD)     // 50
#define NDH_END_FRAME        (2 + NDH_END_PAYLOAD)      // 6
#define NDH_ERROR_FRAME      (2 + NDH_ERROR_PAYLOAD)    // 3
#define NDH_MAX_FRAME        244     // largest frame the firmware ever sends (MTU 247 - 3)

// UUIDs (128-bit) in "little-endian" byte order, as Bluefruit52Lib wants them (BLEUuid from an array).
// Canonical form: d5b0000X-dce6-481c-8339-f16796477682, X = 1 service, 2 Control, 3 Data, 4 Info.
// The host test (crc_check.cpp) checks that the reversed array gives exactly the canonical string.
#define NDH_UUID_TAIL \
  0x82, 0x76, 0x47, 0x96, 0x67, 0xF1, 0x39, 0x83, 0x1C, 0x48, 0xE6, 0xDC
#define NDH_UUID_LE(n) { NDH_UUID_TAIL, (n), 0x00, 0xB0, 0xD5 }

// ---------- structures ----------
// shot metadata (what goes into SHOT_HEADER)
struct NdhShotMeta {
  uint16_t id;
  uint16_t n;            // number of samples
  uint16_t t0;           // index of the t = 0 sample
  uint16_t rate10;       // sample rate x 10 (4160 = 416.0 Hz)
  float    gyroDpsPerLsb;
  float    accGPerLsb;
  float    bias[3];      // gyro zero in LSB
  float    peakJerkG;
  uint16_t peakMic;
  uint32_t tMs;          // time since power-on at t = 0
  uint8_t  fw[3];
  float    axis[3];      // barrel axis in board coordinates
};

// STATUS contents
struct NdhStatus {
  uint8_t  battery;      // %, 255 = unknown
  uint8_t  cal;          // bit0 gyro zero, bit1 barrel axis, bit2 cant
  float    jerkG;
  uint16_t mic;
  uint16_t gapMs;
  uint8_t  live;
  uint8_t  fw[3];
  uint8_t  shotsInRam;
  uint16_t lastId;
  float    axis[3];
  uint32_t uptimeMs;     // millis() when the frame was built (same clock as NdhShotMeta::tMs)
};

// parsed command from Control / from a C: line
struct NdhCommand {
  uint8_t  code;
  float    f;            // 0x03
  uint16_t u16;          // 0x04, 0x05, 0x08
  uint8_t  u8;           // 0x06, 0x09, 0x0A
};

// ---------- little-endian helpers ----------
static inline void ndh_put_u16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)(v >> 8);
}
static inline void ndh_put_u32(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)((v >> 8) & 0xFF);
  p[2] = (uint8_t)((v >> 16) & 0xFF);
  p[3] = (uint8_t)((v >> 24) & 0xFF);
}
static inline void ndh_put_f32(uint8_t* p, float v) {
  uint32_t u;
  memcpy(&u, &v, 4);               // float is IEEE 754 on both ARM and the computer
  ndh_put_u32(p, u);
}
static inline uint16_t ndh_get_u16(const uint8_t* p) {
  return (uint16_t)(p[0] | (p[1] << 8));
}
static inline uint32_t ndh_get_u32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline float ndh_get_f32(const uint8_t* p) {
  const uint32_t u = ndh_get_u32(p);
  float v;
  memcpy(&v, &u, 4);
  return v;
}

// ---------- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no xorout) ----------
// nibble-wise (16 entries): small in flash and negligibly fast for 6240 B.
#define NDH_CRC_INIT 0xFFFF
static inline uint16_t ndh_crc16(uint16_t crc, const uint8_t* d, size_t n) {
  static const uint16_t tbl[16] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF
  };
  for (size_t i = 0; i < n; i++) {
    crc = (uint16_t)((crc << 4) ^ tbl[(crc >> 12) ^ (d[i] >> 4)]);
    crc = (uint16_t)((crc << 4) ^ tbl[(crc >> 12) ^ (d[i] & 0x0F)]);
  }
  return crc;
}

// ---------- base64 (RFC 4648, '=' at the end, no line wrapping) ----------
// output length is 4 * ceil(n / 3); for n bytes out must be at least 4 * ((n + 2) / 3) + 1 (NUL).
static inline size_t ndh_b64_encode(const uint8_t* in, size_t n, char* out) {
  static const char A[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  size_t o = 0, i = 0;
  while (i + 3 <= n) {
    const uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8) | in[i + 2];
    out[o++] = A[(v >> 18) & 63];
    out[o++] = A[(v >> 12) & 63];
    out[o++] = A[(v >> 6) & 63];
    out[o++] = A[v & 63];
    i += 3;
  }
  if (n - i == 1) {
    const uint32_t v = (uint32_t)in[i] << 16;
    out[o++] = A[(v >> 18) & 63];
    out[o++] = A[(v >> 12) & 63];
    out[o++] = '=';
    out[o++] = '=';
  } else if (n - i == 2) {
    const uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8);
    out[o++] = A[(v >> 18) & 63];
    out[o++] = A[(v >> 12) & 63];
    out[o++] = A[(v >> 6) & 63];
    out[o++] = '=';
  }
  out[o] = 0;
  return o;
}

static inline int ndh_b64_val(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

// returns the number of bytes, or -1 on error (illegal character, bad length, not enough room).
// Ignores trailing spaces and line ends; the trailing '=' is optional.
static inline int ndh_b64_decode(const char* in, size_t n, uint8_t* out, size_t cap) {
  while (n > 0 && (in[n - 1] == '\n' || in[n - 1] == '\r' || in[n - 1] == ' ')) n--;
  while (n > 0 && in[n - 1] == '=') n--;
  if (n % 4 == 1) return -1;
  size_t o = 0;
  uint32_t acc = 0;
  int bits = 0;
  for (size_t i = 0; i < n; i++) {
    const int v = ndh_b64_val(in[i]);
    if (v < 0) return -1;
    acc = (acc << 6) | (uint32_t)v;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      if (o >= cap) return -1;
      out[o++] = (uint8_t)((acc >> bits) & 0xFF);
    }
  }
  return (int)o;
}

// ---------- a sample on the wire ----------
// g[3], a[3] (int16) -> 12 B little-endian
static inline void ndh_pack_sample(uint8_t* out, const int16_t g[3], const int16_t a[3]) {
  for (int i = 0; i < 3; i++) {
    ndh_put_u16(out + 2 * i, (uint16_t)g[i]);
    ndh_put_u16(out + 6 + 2 * i, (uint16_t)a[i]);
  }
}

// how many samples fit into one SHOT_CHUNK when a frame may be at most maxFrame bytes.
// frame = type + sequence + offset(u16) + samples; rounded down to whole samples.
static inline uint16_t ndh_chunk_samples(uint16_t maxFrame) {
  if (maxFrame < 4 + NDH_SAMPLE_BYTES) return 0;
  return (uint16_t)((maxFrame - 4) / NDH_SAMPLE_BYTES);
}

// ---------- frame building (returns the total frame length including type and sequence) ----------
static inline size_t ndh_build_header(uint8_t* o, uint8_t seq, const NdhShotMeta& m) {
  o[0] = NDH_T_SHOT_HEADER;
  o[1] = seq;
  uint8_t* p = o + 2;
  p[0] = 'D';
  p[1] = 'F';
  p[2] = NDH_PROTO_VERSION;
  ndh_put_u16(p + 3, m.id);
  ndh_put_u16(p + 5, m.n);
  ndh_put_u16(p + 7, m.t0);
  ndh_put_u16(p + 9, m.rate10);
  ndh_put_f32(p + 11, m.gyroDpsPerLsb);
  ndh_put_f32(p + 15, m.accGPerLsb);
  for (int i = 0; i < 3; i++) ndh_put_f32(p + 19 + 4 * i, m.bias[i]);
  ndh_put_f32(p + 31, m.peakJerkG);
  ndh_put_u16(p + 35, m.peakMic);
  ndh_put_u32(p + 37, m.tMs);
  p[41] = m.fw[0];
  p[42] = m.fw[1];
  p[43] = m.fw[2];
  for (int i = 0; i < 3; i++) ndh_put_f32(p + 44 + 4 * i, m.axis[i]);
  return NDH_HEADER_FRAME;
}

// samples = count * 12 B already in wire format; offset = index of the first sample in the chunk
static inline size_t ndh_build_chunk(uint8_t* o, uint8_t seq, uint16_t offset,
                                     const uint8_t* samples, uint16_t count) {
  o[0] = NDH_T_SHOT_CHUNK;
  o[1] = seq;
  ndh_put_u16(o + 2, offset);
  memcpy(o + 4, samples, (size_t)count * NDH_SAMPLE_BYTES);
  return 4 + (size_t)count * NDH_SAMPLE_BYTES;
}

static inline size_t ndh_build_end(uint8_t* o, uint8_t seq, uint16_t id, uint16_t crc) {
  o[0] = NDH_T_SHOT_END;
  o[1] = seq;
  ndh_put_u16(o + 2, id);
  ndh_put_u16(o + 4, crc);
  return NDH_END_FRAME;
}

static inline size_t ndh_build_status(uint8_t* o, uint8_t seq, const NdhStatus& s) {
  o[0] = NDH_T_STATUS;
  o[1] = seq;
  uint8_t* p = o + 2;
  p[0] = s.battery;
  p[1] = s.cal;
  ndh_put_f32(p + 2, s.jerkG);
  ndh_put_u16(p + 6, s.mic);
  ndh_put_u16(p + 8, s.gapMs);
  p[10] = s.live ? 1 : 0;
  p[11] = s.fw[0];
  p[12] = s.fw[1];
  p[13] = s.fw[2];
  p[14] = s.shotsInRam;
  ndh_put_u16(p + 15, s.lastId);
  for (int i = 0; i < 3; i++) ndh_put_f32(p + 17 + 4 * i, s.axis[i]);
  ndh_put_u32(p + 29, s.uptimeMs);
  return NDH_STATUS_FRAME;
}

// samples = 4 * 12 B
static inline size_t ndh_build_live(uint8_t* o, uint8_t seq, const uint8_t* samples) {
  o[0] = NDH_T_LIVE;
  o[1] = seq;
  memcpy(o + 2, samples, NDH_LIVE_SAMPLES * NDH_SAMPLE_BYTES);
  return NDH_LIVE_FRAME;
}

static inline size_t ndh_build_error(uint8_t* o, uint8_t seq, uint8_t code) {
  o[0] = NDH_T_ERROR;
  o[1] = seq;
  o[2] = code;
  return NDH_ERROR_FRAME;
}

// ---------- commands ----------
// returns true if the command is known and has enough bytes; extra data is ignored
static inline bool ndh_parse_command(const uint8_t* d, size_t n, NdhCommand* c) {
  if (n < 1) return false;
  memset(c, 0, sizeof(*c));
  c->code = d[0];
  switch (d[0]) {
    case NDH_CMD_ZERO:
    case NDH_CMD_BARREL:
    case NDH_CMD_STATUS:
      return true;
    case NDH_CMD_JERK:
      if (n < 5) return false;
      c->f = ndh_get_f32(d + 1);
      return true;
    case NDH_CMD_MIC:
    case NDH_CMD_GAP:
    case NDH_CMD_RESEND:
      if (n < 3) return false;
      c->u16 = ndh_get_u16(d + 1);
      return true;
    case NDH_CMD_LIVE:
    case NDH_CMD_STILL:
    case NDH_CMD_POWEROFF:
      if (n < 2) return false;
      c->u8 = d[1];
      return true;
    default:
      return false;
  }
}

#endif  // NDH_PROTOCOL_H
