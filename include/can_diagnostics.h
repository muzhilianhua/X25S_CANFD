#pragma once
#include <cstdint>

// MCP2518FD DS20006027B, registers 3-20 and 3-22. Read-only interpretation.
struct CanDiagnostics {
  uint8_t rec, tec;
  bool txPassive, rxPassive, busOff, noAck, dataError, nominalError, dlcMismatch;
};
inline CanDiagnostics decodeCanDiagnostics(uint32_t trec, uint32_t bdiag1) {
  return {static_cast<uint8_t>(trec), static_cast<uint8_t>(trec >> 8),
          bool(trec & (1UL << 20)), bool(trec & (1UL << 19)), bool(trec & (1UL << 21)),
          bool(bdiag1 & (1UL << 18)), bool(bdiag1 & 0x3B000000UL),
          bool(bdiag1 & 0x003B0000UL), bool(bdiag1 & (1UL << 31))};
}
