#pragma once
#include "can_settings.h"

namespace bench {
inline ACAN2517FDSettings::Oscillator oscillator(uint32_t mhz) {
  return mhz == 40 ? ACAN2517FDSettings::OSC_40MHz : ACAN2517FDSettings::OSC_20MHz;
}
// Five equal dominant bits at 10 kbit/s last 0.5 ms, below ATA6563's
// minimum TXD dominant timeout (0.8 ms). CAN stuffing inserts recessive bits.
constexpr uint32_t METER_BITRATE = 10000;
constexpr uint32_t METER_LIMIT_MS = 30000;
inline ACAN2517FDSettings meterSettings(uint32_t mhz, bool externalOutput = false) {
  ACAN2517FDSettings s(oscillator(mhz), METER_BITRATE, DataBitRateFactor::x1);
  // Each change is applied by a full controller reset/begin, not a direct REQOP
  // transition between loopback modes. Startup defaults to TXCAN high.
  s.mRequestedMode = externalOutput ? ACAN2517FDSettings::ExternalLoopBack
                                    : ACAN2517FDSettings::InternalLoopBack;
  s.mControllerTransmitFIFOPayload = ACAN2517FDSettings::PAYLOAD_8;
  s.mControllerReceiveFIFOPayload = ACAN2517FDSettings::PAYLOAD_8;
  s.mControllerReceiveFIFOSize = 8;
  s.mDriverReceiveFIFOSize = 8;
  s.mDriverTransmitFIFOSize = 0;
  s.mControllerTransmitFIFOSize = 1;
  return s;
}
struct Profile { uint32_t nominal; DataBitRateFactor factor; };
inline constexpr Profile PROFILES[] = {
  {1000000, DataBitRateFactor::x4}, // Manufacturer's documented setting first.
  {1000000, DataBitRateFactor::x2},
  {1000000, DataBitRateFactor::x1},
  {500000, DataBitRateFactor::x8},
  {500000, DataBitRateFactor::x4},
  {500000, DataBitRateFactor::x2},
  {250000, DataBitRateFactor::x4}
};
constexpr unsigned PROFILE_COUNT = sizeof(PROFILES) / sizeof(PROFILES[0]);
constexpr uint32_t PROFILE_MS = 5000;
inline ACAN2517FDSettings receiverSettings(uint32_t mhz, unsigned profile) {
  const auto &p = PROFILES[profile]; // Caller bounds-checks index.
  ACAN2517FDSettings s(oscillator(mhz), p.nominal, p.factor);
  // Receives and ACKs valid frames, but no Data/Remote/Error/Overload frames.
  // Unlike ListenOnly, it can provide the motor's missing ACK in a two-node bus.
  s.mRequestedMode = ACAN2517FDSettings::RestrictedOperation;
  s.mControllerReceiveFIFOPayload = ACAN2517FDSettings::PAYLOAD_64;
  s.mControllerReceiveFIFOSize = 16;
  s.mDriverReceiveFIFOSize = 32;
  s.mDriverTransmitFIFOSize = 0;
  s.mControllerTransmitFIFOSize = 1;
  s.mControllerTransmitFIFOPayload = ACAN2517FDSettings::PAYLOAD_8;
  return s;
}
} // namespace bench
