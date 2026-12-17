#pragma once
#include "Arduino.h"
#include <map>
#include <vector>
#include <string>
// ulozeni drzi "pres restart" (globalni mapa)
inline std::map<std::string, std::vector<uint8_t>> g_prefs;
class Preferences {
 public:
  bool begin(const char*, bool = false) { return true; }
  size_t putBytes(const char* k, const void* v, size_t n) { g_prefs[k] = std::vector<uint8_t>((const uint8_t*)v, (const uint8_t*)v + n); return n; }
  size_t getBytes(const char* k, void* v, size_t n) const {
    auto it = g_prefs.find(k); if (it == g_prefs.end()) return 0;
    size_t m = it->second.size() < n ? it->second.size() : n; memcpy(v, it->second.data(), m); return m; }
  size_t putFloat(const char* k, float v) { return putBytes(k, &v, 4); }
  size_t putUShort(const char* k, uint16_t v) { return putBytes(k, &v, 2); }
  size_t putUChar(const char* k, uint8_t v) { return putBytes(k, &v, 1); }
  float getFloat(const char* k, float d = 0) const { float v = d; getBytes(k, &v, 4); return v; }
  uint16_t getUShort(const char* k, uint16_t d = 0) const { uint16_t v = d; getBytes(k, &v, 2); return v; }
  uint8_t getUChar(const char* k, uint8_t d = 0) const { uint8_t v = d; getBytes(k, &v, 1); return v; }
};
