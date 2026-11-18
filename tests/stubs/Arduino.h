#pragma once
#include <cstdint>
#include <cstddef>
#include <cassert>
#include <deque>
#include <string>
inline uint32_t testMillis = 0;
inline int testStopLevel = 0;
inline uint32_t millis() { return testMillis; }
inline void delay(uint32_t ms) { testMillis += ms; }
constexpr int LOW = 0, INPUT_PULLUP = 2;
inline void pinMode(int, int) {}
inline int digitalRead(int) { return testStopLevel; }
struct TestSerial {
  std::deque<char> input;
  std::string output;
  int freeBytes = 0;
  uint32_t timeout = 100;
  size_t writeCalls = 0;
  void begin(unsigned) {}
  void setTxTimeoutMs(uint32_t value) { timeout = value; }
  int available() const { return int(input.size()); }
  int read() { char c = input.front(); input.pop_front(); return c; }
  void send(const char *s) { while (*s) input.push_back(*s++); }
  int availableForWrite() const { return freeBytes; }
  size_t write(const uint8_t *data, size_t n) {
    assert(timeout == 0 && n <= size_t(freeBytes));
    ++writeCalls; freeBytes -= int(n);
    output.append(reinterpret_cast<const char *>(data), n);
    return n;
  }
};
inline TestSerial Serial;
