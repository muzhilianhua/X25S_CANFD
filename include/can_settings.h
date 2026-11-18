#pragma once
#include <ACAN2517FDSettings.h>

// Shared by firmware and host tests; no hardware accesses here.
inline ACAN2517FDSettings makeCanSettings(uint32_t oscillatorMHz, bool diagnosticRx = false) {
  const auto oscillator = oscillatorMHz == 40 ? ACAN2517FDSettings::OSC_40MHz
                                             : ACAN2517FDSettings::OSC_20MHz;
  ACAN2517FDSettings settings(oscillator, 1000000, DataBitRateFactor::x4);
  // Exact manufacturer timings: 1M/4M, both sample points 80%, prescaler=1.
  settings.mBitRatePrescaler = 1;
  settings.mArbitrationPhaseSegment1 = oscillatorMHz * 4 / 5 - 1;
  settings.mArbitrationPhaseSegment2 = oscillatorMHz / 5;
  settings.mArbitrationSJW = settings.mArbitrationPhaseSegment2;
  settings.mDataPhaseSegment1 = oscillatorMHz / 5 - 1;
  settings.mDataPhaseSegment2 = oscillatorMHz / 20;
  settings.mDataSJW = settings.mDataPhaseSegment2;
  settings.mTDCO = settings.mDataPhaseSegment1;
  settings.mISOCRCEnabled = true;
  settings.mReceiveTimestamps = true;
  settings.mRequestedMode = ACAN2517FDSettings::NormalFD;
  settings.mDriverTransmitFIFOSize = 0;
  settings.mControllerTransmitFIFOSize = 1;
  settings.mControllerTransmitFIFOPayload = ACAN2517FDSettings::PAYLOAD_12;
  settings.mControllerTransmitFIFORetransmissionAttempts = ACAN2517FDSettings::ThreeAttempts;
  settings.mControllerTXQSize = 1;
  settings.mControllerTXQBufferPayload = ACAN2517FDSettings::PAYLOAD_8;
  settings.mControllerTXQBufferPriority = 31;
  settings.mControllerTXQBufferRetransmissionAttempts = ACAN2517FDSettings::ThreeAttempts;
  settings.mControllerReceiveFIFOPayload = diagnosticRx ? ACAN2517FDSettings::PAYLOAD_64
                                                       : ACAN2517FDSettings::PAYLOAD_20;
  settings.mControllerReceiveFIFOSize = 16;
  settings.mDriverReceiveFIFOSize = 32;
  return settings;
}
