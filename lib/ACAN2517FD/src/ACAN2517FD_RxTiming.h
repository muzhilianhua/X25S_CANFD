#pragma once
#include <ACAN2517FD_CANFDMessage.h>
#include <cstddef>
#include <cstdint>

namespace acan2517fd {
inline uint32_t rxWord(const uint8_t *p) {
  return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
// DS20006027B registers 3-11/12, FIFO RXTSEN and table 3-6.
// The hardware time base runs at 1 MHz, timestamped at SOF (conservative).
inline uint32_t timestampControl(uint32_t sysClockHz) {
  return (1UL << 16) | (sysClockHz / 1000000UL - 1);
}
inline uint32_t receiveMillis(uint32_t hostBeforeReadMs, uint32_t tbcNow, uint32_t stamp) {
  const uint32_t ageUs = tbcNow - stamp; // Hardware counter wrap is intentional.
  return hostBeforeReadMs - (ageUs / 1000 + (ageUs % 1000 != 0));
}
inline bool decodeRxObject(const uint8_t *object, size_t bytes, bool timestamped,
                           uint32_t hostBeforeReadMs, uint32_t tbcNow, CANFDMessage &out) {
  const size_t header = timestamped ? 12 : 8;
  if (bytes < header) return false;
  const uint32_t id = rxWord(object), flags = rxWord(object + 4);
  static constexpr uint8_t lengths[] = {0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};
  CANFDMessage m;
  m.len = lengths[flags & 15];
  if (header + m.len > bytes) return false;
  m.ext = (flags & (1UL << 4)) != 0;
  m.id = m.ext ? ((id >> 11) & 0x3FFFF) | ((id & 0x7FF) << 18) : id & 0x7FF;
  m.idx = uint8_t((flags >> 11) & 31);
  m.type = (flags & (1UL << 5)) ? CANFDMessage::CAN_REMOTE :
           !(flags & (1UL << 7)) ? CANFDMessage::CAN_DATA :
           !(flags & (1UL << 6)) ? CANFDMessage::CANFD_NO_BIT_RATE_SWITCH :
                                  CANFDMessage::CANFD_WITH_BIT_RATE_SWITCH;
  for (unsigned i=0; i<m.len; ++i) m.data[i] = object[header+i];
  if (timestamped) {
    m.rxMillis = receiveMillis(hostBeforeReadMs, tbcNow, rxWord(object + 8));
    m.rxTimestampValid = true;
  }
  out = m;
  return true;
}
} // namespace acan2517fd
