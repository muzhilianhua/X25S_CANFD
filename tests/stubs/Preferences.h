#pragma once
// Host stand-in for Arduino-ESP32 Preferences (NVS). Storage is process-global so
// tests can "reboot" by re-running setup(); helpers inject corrupt/short blobs.
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>
inline std::map<std::string, std::vector<uint8_t>> &testNvs() {
  static std::map<std::string, std::vector<uint8_t>> store;
  return store;
}
inline bool testNvsFailWrites = false;
class Preferences {
  std::string ns_;
  bool open_ = false, readOnly_ = true;
  std::string key(const char *k) const { return ns_ + "/" + k; }
public:
  bool begin(const char *name, bool readOnly = false, const char * = nullptr) {
    ns_ = name; readOnly_ = readOnly; open_ = true; return true;
  }
  void end() { open_ = false; }
  size_t getBytesLength(const char *k) {
    auto it = testNvs().find(key(k)); return open_ && it != testNvs().end() ? it->second.size() : 0;
  }
  size_t getBytes(const char *k, void *buf, size_t len) {
    auto it = testNvs().find(key(k));
    if (!open_ || it == testNvs().end() || it->second.size() > len) return 0;
    std::memcpy(buf, it->second.data(), it->second.size()); return it->second.size();
  }
  size_t putBytes(const char *k, const void *buf, size_t len) {
    if (!open_ || readOnly_ || testNvsFailWrites) return 0;
    const auto *p = static_cast<const uint8_t *>(buf);
    testNvs()[key(k)] = std::vector<uint8_t>(p, p + len); return len;
  }
  bool remove(const char *k) { return testNvs().erase(key(k)) > 0; }
  bool clear() { testNvs().clear(); return true; }
};
