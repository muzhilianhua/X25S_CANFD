#include "can_settings.h"
#include "can_diagnostics.h"
#include "bench_settings.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
int main() {
  for (uint32_t crystal : {20U, 40U}) {
    auto s = makeCanSettings(crystal);
    assert(s.CANBitSettingConsistency() == 0);
    assert(s.actualArbitrationBitRate() == 1000000 && s.exactArbitrationBitRate());
    assert(s.actualDataBitRate() == 4000000 && s.exactDataBitRate());
    assert(s.arbitrationSamplePointFromBitStart() == 80 && s.dataSamplePointFromBitStart() == 80);
    assert(s.mISOCRCEnabled && s.ramUsage() <= 2048 && s.mReceiveTimestamps);
    auto noTimestamp=s; noTimestamp.mReceiveTimestamps=false;
    assert(s.ramUsage()==noTimestamp.ramUsage()+4*s.mControllerReceiveFIFOSize);
    assert(s.mControllerTransmitFIFOPayload == ACAN2517FDSettings::PAYLOAD_12);
    assert(s.mControllerReceiveFIFOPayload == ACAN2517FDSettings::PAYLOAD_20);
    auto wide = makeCanSettings(crystal, true);
    assert(wide.mControllerReceiveFIFOPayload == ACAN2517FDSettings::PAYLOAD_64);
    assert(wide.ramUsage() <= 2048 && wide.CANBitSettingConsistency() == 0);
    std::printf("PASS CAN timing: %u MHz crystal, ISO FD 1M/4M, 80%%/80%%, RAM=%u bytes\n",
                crystal, s.ramUsage());
  }
  auto d = decodeCanDiagnostics(0, 0);
  assert(d.tec == 0 && d.rec == 0 && !d.busOff && !d.noAck && !d.dataError && !d.nominalError);
  d = decodeCanDiagnostics(0x00381234, (1UL << 18) | (1UL << 27) | (1UL << 31));
  assert(d.rec == 0x34 && d.tec == 0x12 && d.busOff && d.rxPassive && d.txPassive);
  assert(d.noAck && d.dataError && d.dlcMismatch && !d.nominalError);
  d = decodeCanDiagnostics(0, 1UL << 16);
  assert(d.nominalError && !d.noAck && !d.dataError);
  d = decodeCanDiagnostics(0, 1UL << 23); // Historical bus-off is not a nominal bit error.
  assert(!d.nominalError && !d.dataError && !d.noAck);
  // User's 2026-11-16 capture, after fitting both terminations.
  d = decodeCanDiagnostics(0x00108000, 0x00040000);
  assert(d.rec == 0 && d.tec == 128 && d.txPassive && !d.rxPassive && !d.busOff);
  assert(d.noAck && !d.nominalError && !d.dataError && !d.dlcMismatch);
  std::puts("PASS CAN diagnostics: error counter and ACK/data/nominal/DLC bit decoding");
  for (uint32_t crystal : {20U,40U}) {
    auto meter = bench::meterSettings(crystal);
    assert(meter.CANBitSettingConsistency()==0 && meter.actualArbitrationBitRate()==10000);
    assert(meter.mRequestedMode==ACAN2517FDSettings::InternalLoopBack);
    auto output = bench::meterSettings(crystal,true);
    assert(output.mRequestedMode==ACAN2517FDSettings::ExternalLoopBack);
    assert(output.actualArbitrationBitRate()==10000 && output.CANBitSettingConsistency()==0);
    assert(meter.mCLKOPin==ACAN2517FDSettings::CLKO_DIVIDED_BY_10);
    assert(5000000UL/bench::METER_BITRATE < 800); // 5 dominant bits < 800 us TXD timeout.
    for (unsigned i=0;i<bench::PROFILE_COUNT;++i) {
      auto receiver = bench::receiverSettings(crystal,i);
      assert(receiver.CANBitSettingConsistency()==0 && receiver.ramUsage()<=2048);
      assert(receiver.exactArbitrationBitRate() && receiver.exactDataBitRate());
      assert(receiver.actualArbitrationBitRate()==bench::PROFILES[i].nominal);
      assert(receiver.actualDataBitRate()==bench::PROFILES[i].nominal*uint8_t(bench::PROFILES[i].factor));
      assert(receiver.mRequestedMode==ACAN2517FDSettings::RestrictedOperation && receiver.mISOCRCEnabled);
    }
  }
  std::puts("PASS bench settings: 10 kbit/s meter, dominant timing, receive-only profiles and CLKO divisor");
}
