#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <ACAN2517FDSettings.h>
#include <ACAN2517FD_CANFDMessage.h>
#include <vector>
struct ACAN2517FDFilters {
  void appendPassAllFilter(void *) {}
  void appendFrameFilter(int, uint16_t, void *) {}
};
struct ACAN2517FD {
  struct Sent { CANFDMessage frame; uint32_t at; };
  std::deque<CANFDMessage> received;
  std::vector<Sent> sent;
  bool accept = true;
  ACAN2517FD(int, TestSPI &, int) {}
  uint32_t begin(const ACAN2517FDSettings &s, void (*)(), const ACAN2517FDFilters &) {
    assert(s.mReceiveTimestamps); return 0;
  }
  void isr() {}
  bool receive(CANFDMessage &m) {
    if (received.empty()) return false;
    m = received.front(); received.pop_front(); return true;
  }
  bool tryToSend(const CANFDMessage &m) { sent.push_back({m,millis()}); return accept; }
  uint32_t errorCounters() const { return 0; }
  uint32_t diagInfos(unsigned) const { return 0; }
  uint8_t hardwareReceiveBufferOverflowCount() const { return 0; }
  unsigned currentOperationMode() const { return 0; }
};
