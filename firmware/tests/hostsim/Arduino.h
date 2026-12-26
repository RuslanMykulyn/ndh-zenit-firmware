// Mock Arduino core for the host simulation (firmware/tests/hostsim). Not the real core:
// only as much as NDH_Zenit.ino uses. The simulation drives time (g_now_us).
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <math.h>
#include <string>
#include <deque>

#define LED_BUILTIN 16
#define LOW 0
#define HIGH 1
#define OUTPUT 1

inline uint64_t g_now_us = 0;
inline int g_led = -1;
inline uint32_t millis() { return (uint32_t)(g_now_us / 1000); }
inline uint32_t micros() { return (uint32_t)g_now_us; }
inline void delay(uint32_t ms) { g_now_us += (uint64_t)ms * 1000; }
inline void delayMicroseconds(uint32_t us) { g_now_us += us; }
inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int v) { if (pin == LED_BUILTIN) g_led = v; }

// serial line: output is collected into a string, the UART "drains" 11520 B/s with a 512 B ring queue
struct MockSerial {
  std::string out;
  std::deque<char> in;
  uint64_t lastDrainUs = 0;
  double pending = 0;
  void begin(int) {}
  void drain() {
    const uint64_t dt = g_now_us - lastDrainUs;
    lastDrainUs = g_now_us;
    pending -= (double)dt * 11520.0 / 1e6;
    if (pending < 0) pending = 0;
  }
  int availableForWrite() { drain(); int f = 512 - (int)pending; return f < 0 ? 0 : f; }
  size_t write(const uint8_t* b, size_t n) {
    drain();
    out.append((const char*)b, n);
    pending += (double)n;
    return n;
  }
  int available() { return (int)in.size(); }
  int read() { if (in.empty()) return -1; char c = in.front(); in.pop_front(); return (unsigned char)c; }
  void feed(const std::string& s) { for (char c : s) in.push_back(c); }
};
inline MockSerial Serial;
