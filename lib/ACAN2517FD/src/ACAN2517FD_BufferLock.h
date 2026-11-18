#pragma once
// Local patch: short queue operations share a cross-core lock on ESP32.
// The host test uses the same scoped-lock interface with a standard mutex.
#if defined(ARDUINO_ARCH_ESP32)
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
class ACANFDBufferLock {
  mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
public:
  void lock() const { portENTER_CRITICAL(&mux_); }
  void unlock() const { portEXIT_CRITICAL(&mux_); }
};
#elif defined(ACAN2517FD_HOST_TEST)
#include <mutex>
class ACANFDBufferLock {
  mutable std::mutex mutex_;
public:
  void lock() const { mutex_.lock(); }
  void unlock() const { mutex_.unlock(); }
};
#else
// Other Arduino architectures retain the upstream external interrupt guards.
class ACANFDBufferLock {
public:
  void lock() const {}
  void unlock() const {}
};
#endif
class ACANFDBufferGuard {
  const ACANFDBufferLock &lock_;
public:
  explicit ACANFDBufferGuard(const ACANFDBufferLock &lock) : lock_(lock) { lock_.lock(); }
  ~ACANFDBufferGuard() { lock_.unlock(); }
  ACANFDBufferGuard(const ACANFDBufferGuard &) = delete;
  ACANFDBufferGuard &operator=(const ACANFDBufferGuard &) = delete;
};
