#pragma once
#include <algorithm>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

// One producer (the control loop). Formatting only enqueues; no USB/UART calls.
// Drop complete writes when full. Pump at most 64 bytes after safety processing.
template <size_t Capacity = 8192> class NonBlockingLog {
  char bytes_[Capacity]{};
  size_t head_ = 0, size_ = 0;
  uint32_t dropped_ = 0;
  bool append(const char *s, size_t n, bool newline = false) {
    const size_t total = n + (newline ? 1 : 0);
    if (total > Capacity - size_) { ++dropped_; return false; }
    for (size_t i=0; i<n; ++i) bytes_[(head_ + size_ + i) % Capacity] = s[i];
    if (newline) bytes_[(head_ + size_ + n) % Capacity] = '\n';
    size_ += total;
    return true;
  }
public:
  size_t pending() const { return size_; }
  static constexpr size_t capacity() { return Capacity; }
  uint32_t dropped() const { return dropped_; }
  bool println(const char *s = "") { return append(s, std::strlen(s), true); }
  bool printf(const char *format, ...) {
    char line[2048];
    va_list args; va_start(args, format);
    const int n = std::vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    if (n < 0 || size_t(n) >= sizeof(line)) { ++dropped_; return false; }
    return append(line, size_t(n));
  }
  // Sink must have nonblocking writes (USB TX timeout=0) and a single writer.
  template <class Sink> size_t pump(Sink &sink, size_t budget = 64) {
    if (!size_ || !budget) return 0;
    const int available = sink.availableForWrite();
    if (available <= 0) return 0;
    const size_t n = std::min(std::min(size_, Capacity-head_),
                              std::min(budget, size_t(available)));
    const size_t written = std::min(n, sink.write(reinterpret_cast<const uint8_t *>(bytes_ + head_), n));
    head_ = (head_ + written) % Capacity; size_ -= written;
    return written;
  }
};
