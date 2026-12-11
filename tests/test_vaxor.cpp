#include <apps.h>
#include <controller.h>
#include <cassert>
#include <cstdio>
#include <limits>
#include <vector>
#include <algorithm>
#include <string>

using namespace vaxor;
struct FakeTransport : Transport {
  std::vector<Frame> frames;
  bool accept = true;
  bool send(const Frame &f) override { frames.push_back(f); return accept; }
};
// Family and calibration byte of the simulated drive; family tests switch them.
Family testFamily = Family::Vaxor2530;
uint8_t testCalibration = 0;
Frame feedback(bool status, Mode mode = Mode::Mit, uint8_t state = 3,
               int32_t pos = 0, double rpm = 0, uint32_t fault = 0, uint8_t node = 1) {
  const Family fam = testFamily;
  Frame f; f.id = status ? statusId(node, fam) : replyId(node, fam); f.len = status ? 20 : 12;
  put16(f.data, commandId(node, fam)); put32(f.data + 2, uint32_t(int64_t(pos) + 0x80000000LL));
  put16(f.data + 6, uint16_t(std::llround(rpm * 10) + 32768));
  put16(f.data + 8, 32768);
  if (status) {
    put16(f.data + 10, 0x8078); put32(f.data + 12, fault);
    f.data[16] = state; f.data[17] = testCalibration; f.data[18] = uint8_t(mode);
    f.data[19] = expectedMotorType(fam);
  }
  return f;
}
void advanceToArmed(Controller &c, FakeTransport &tx, Mode mode, uint32_t t = 0) {
  c.receive(feedback(true, mode), t);
  if (mode != Mode::Mit) {
    assert(c.mode(mode, t));
    c.receive(feedback(true, mode), t + 1); c.tick(t + 1);
    assert(c.stage() == Stage::Idle);
  }
  assert(c.arm(t + 2)); assert(c.stage() == Stage::WaitStop);
  const auto before = tx.frames.size();
  c.tick(t + 3); assert(c.stage() == Stage::WaitStop); // Old STOP status cannot enable.
  assert(tx.frames.size() == before);
  c.receive(feedback(true, mode), t + 4); c.tick(t + 4);
  assert(c.stage() == Stage::WaitSeed);
  assert(tx.frames.back().len == 12);
  c.receive(feedback(false, mode), t + 5); c.tick(t + 5);
  assert(c.stage() == Stage::WaitRun);
  assert(tx.frames.back().len == 8 && tx.frames.back().data[0] == 1);
  c.receive(feedback(true, mode, 4), t + 6); c.tick(t + 6);
  assert(c.stage() == Stage::Armed);
}
void protocolTests() {
  Frame f;
  Target t; t.position = 65537; t.kp = .008; t.kd = 1;
  const uint8_t manual[] = {1,0,1,0x80,0,0x80,0x20,3,0x64,0,0,0x80};
  assert(encodeTarget(1, t, f) && f.id == 0x505 && f.len == 12);
  assert(std::equal(f.data, f.data + 12, manual));
  t.kp = t.kd = 0; t.current = 100.0 * 11 / 4096;
  assert(encodeTarget(1, t, f) && f.data[10] == 0x64 && f.data[11] == 0x80);
  t = Target{}; t.position = -1; t.rpm = -1; t.current = -11.0 / 4096;
  assert(encodeTarget(60, t, f) && f.id == 0x5F1);
  assert(get32(f.data) == 0x7FFFFFFF && get16(f.data + 4) == 32758 && get16(f.data + 10) == 32767);
  t.position = MAX_POSITION; assert(encodeTarget(1, t, f));
  t.position = -MAX_POSITION; assert(encodeTarget(1, t, f));
  t.position = MAX_POSITION + 1; assert(!encodeTarget(1, t, f));
  t = Target{}; t.rpm = 3000; assert(encodeTarget(1, t, f));
  t.rpm = -3000; assert(encodeTarget(1, t, f));
  t.rpm = 3000.1; assert(!encodeTarget(1, t, f));
  t = Target{}; t.current = std::numeric_limits<double>::quiet_NaN(); assert(!encodeTarget(1, t, f));
  t = Target{}; t.kp = -1; assert(!encodeTarget(1, t, f));
  t = Target{}; t.kd = 655.36; assert(!encodeTarget(1, t, f));
  t = Target{}; assert(!encodeTarget(0, t, f) && !encodeTarget(61, t, f));
  assert(encodeControl(1, Mode::Position, false, f) && f.id == 0x506 && f.len == 8);
  assert(f.data[0] == 0 && f.data[1] == 0 && f.data[2] == 2);
  assert(!encodeControl(1, static_cast<Mode>(3), true, f));
  Feedback d; f = feedback(true, Mode::Speed, 4, -1234, -5.5, 0x10);
  assert(decode(1, f, d) && d.position == -1234 && d.rpm == -5.5 && d.current == 0);
  assert(d.isStatus && d.mode == Mode::Speed && d.fault == 0x10 && d.motorType == 2 && d.voltageRaw == 0x8078);
  assert(!decode(2, f, d));
  f.len = 12; assert(!decode(1, f, d)); // Wrong status length.
  f = feedback(false); assert(decode(1, f, d) && !d.isStatus);
  f.data[0] = 9; assert(!decode(1, f, d)); // Wrong embedded node ID.
  f = feedback(true); f.data[18] = 3; assert(!decode(1, f, d));
  int32_t counts = 0; assert(countsFromDegrees(360, counts) && counts == 2097152);
  assert(!countsFromDegrees(std::numeric_limits<double>::infinity(), counts));
  std::puts("PASS protocol: manufacturer vectors, negative offsets, limits, IDs, malformed feedback");
}
void sessionTests() {
  for (const auto mode : {Mode::Mit, Mode::Speed, Mode::Position}) {
    FakeTransport tx; Controller c(1, tx);
    assert(!c.arm(0) && !c.mode(mode, 0));
    c.tick(1); assert(tx.frames.empty()); // Boot/idle sends no motor traffic.
    advanceToArmed(c, tx, mode);
    Target t; assert(c.targetAtDelta(mode == Mode::Speed ? 0 : 1, t));
    if (mode == Mode::Mit) { t.kp = .008; t.kd = 1; }
    if (mode == Mode::Speed) t.rpm = 1;
    assert(c.setTarget(t, 100, 10));
    assert(!c.setTarget(t, 100, 11)); // Cannot keep extending a running test.
    assert(!c.mode(Mode::Speed, 11)); // Mode changes while armed rejected.
    c.tick(20); assert(tx.frames.back().len == 12);
    c.receive(feedback(true, mode, 4), 109); c.tick(110);
    assert(c.stage() == Stage::Stopping && tx.frames.back().data[0] == 0);
    c.receive(feedback(true, mode, 3), 111); c.tick(111);
    assert(c.stage() == Stage::Idle);
    for (const auto &frame : tx.frames) {
      assert(frame.id == commandId(1) || frame.id == controlId(1));
      if (frame.len == 8) assert(frame.data[1] == 0); // No zero/calibration.
    }
  }
  std::puts("PASS sessions: all 3 modes, fresh stop/seed/run gates, bounded test, no implicit zero");
}
void splitFeedbackTests() {
  FakeTransport tx; Controller c(1, tx);
  assert(!c.replySample().seen && !c.statusSample().seen);
  assert(!c.replySample().fresh(0, 150) && !c.statusSample().fresh(0, 150));

  // A frame received at millis=0 is real data, not an unseen/default sample.
  const Frame status = feedback(true, Mode::Mit, 3, 2159235, .2);
  assert(c.receive(status, 0));
  assert(c.statusSample().seen && c.statusSample().count == 1);
  assert(c.statusSample().fresh(0, 150) && c.statusSample().rxMs == 0);
  assert(!c.replySample().seen);

  Frame reply = feedback(false, Mode::Mit, 3, 2162153, -3.2);
  put16(reply.data + 8, 32768 + 7);
  assert(c.receive(reply, 10));
  assert(!c.measurement().isStatus && c.measurement().position == 2162153);
  assert(c.replySample().count == 1 && c.replySample().rxMs == 10);
  assert(std::abs(c.replySample().value.rpm + 3.2) < 1e-9);
  assert(c.replySample().value.current == 7 * 11.0 / 4096);
  assert(c.replySample().raw.id == 0x705 && c.replySample().raw.len == 12);
  assert(std::equal(reply.data, reply.data + reply.len, c.replySample().raw.data));
  assert(c.statusSample().value.position == 2159235 && c.statusSample().rxMs == 0);

  // New status data must not refresh or overwrite an old reply after stopping.
  assert(c.receive(feedback(true, Mode::Mit, 3, 2159000, .1), 20));
  assert(c.measurement().isStatus && c.measurement().position == 2159000);
  assert(c.statusSample().count == 2 && c.statusSample().rxMs == 20);
  assert(c.replySample().count == 1 && c.replySample().value.position == 2162153);
  assert(c.replySample().fresh(160, 150));
  assert(!c.replySample().fresh(161, 150));
  assert(c.statusSample().fresh(161, 150));

  // Invalid/other-node frames must not change raw bytes, counters, or timestamps.
  reply.data[0] = 0;
  assert(!c.receive(reply, 30));
  assert(!c.receive(feedback(true, Mode::Mit, 3, 0, 0, 0, 2), 31));
  assert(c.replySample().count == 1 && c.replySample().rxMs == 10);
  assert(c.replySample().raw.data[0] == 5);
  assert(c.statusSample().count == 2 && c.statusSample().rxMs == 20);
  assert(c.stage() == Stage::Idle && tx.frames.empty()); // Recording sends nothing.

  FakeTransport wrapTx; Controller wrap(1, wrapTx);
  assert(wrap.receive(status, 0xFFFFFFF0U));
  assert(wrap.statusSample().age(15) == 31 && wrap.statusSample().fresh(15, 150));
  assert(wrap.statusSample().age(135) == 151 && !wrap.statusSample().fresh(135, 150));
  std::puts("PASS split feedback: interleaving, independent ages/counts/raw bytes, unseen data, invalid frames, rollover");
}
void safetyTests() {
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    Target t; c.targetAtDelta(6, t); assert(!c.setTarget(t, 1000, 8));
    c.targetAtDelta(1, t); t.current = .11; assert(!c.setTarget(t, 1000, 8));
    t.current = 0; t.rpm = 11; assert(!c.setTarget(t, 1000, 8));
    t.rpm = 0; t.kp = .009; assert(!c.setTarget(t, 1000, 8));
    t.kp = 0; assert(!c.setTarget(t, 3001, 8));
    c.tick(200); assert(c.stage() == Stage::Stopping);
    assert(std::string(c.reason()) == "feedback timeout");
    const Frame &stopFrame = tx.frames[tx.frames.size() - 2]; // then the neutral target
    assert(stopFrame.len == 8 && stopFrame.data[0] == 0 && tx.frames.back().len == 12);
    c.tick(900); assert(c.stage() == Stage::Fault);
    assert(!c.clear(900));
    c.receive(feedback(true), 901); assert(c.clear(901));
    assert(c.stage() == Stage::Idle && !c.testing()); // Never auto resumes.
  }
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    c.receive(feedback(true, Mode::Mit, 5, 0, 0, 4), 10);
    assert(c.stage() == Stage::Stopping);
    c.receive(feedback(true), 11); c.tick(11); assert(c.stage() == Stage::Fault);
    assert(c.clear(12));
  }
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    Frame high = feedback(false); put16(high.data + 8, 32768 + 300);
    c.receive(high, 10); c.receive(feedback(false), 10); c.tick(10);
    assert(c.stage() == Stage::Stopping); // Good later samples cannot erase a trip.
  }
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    int32_t p; countsFromDegrees(31, p);
    c.receive(feedback(false, Mode::Mit, 4, p), 10); assert(c.stage() == Stage::Stopping);
  }
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    // Replies must not hide a missing 20-byte status/fault stream.
    c.receive(feedback(false), 160); c.tick(160); assert(c.stage() == Stage::Stopping);
  }
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    tx.accept = false; c.tick(12); assert(c.stage() == Stage::Stopping);
  }
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    c.receive(feedback(true, Mode::Speed, 4), 10); c.tick(10);
    assert(c.stage() == Stage::Stopping);
  }
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    c.receive(feedback(true, Mode::Mit, 4), 10007); c.tick(10007);
    assert(c.stage() == Stage::Stopping); // Session timeout even without a target command.
  }
  {
    FakeTransport tx; Controller c(1, tx); const uint32_t t = 0xFFFFFFF0;
    advanceToArmed(c, tx, Mode::Speed, t);
    Target target; c.targetAtDelta(0, target); target.rpm = -1;
    assert(c.setTarget(target, 100, t + 8));
    c.receive(feedback(true, Mode::Speed, 4), t + 109); c.tick(t + 109);
    assert(c.stage() == Stage::Stopping); // millis rollover.
  }
  {
    FakeTransport tx; Controller c(1, tx);
    Frame wrongType = feedback(true); wrongType.data[19] = 1;
    c.receive(wrongType, 0); assert(!c.arm(1));
  }
  {
    FakeTransport tx; Controller c(1, tx);
    c.receive(feedback(true), 0); assert(c.arm(1));
    c.receive(feedback(true), 2); c.tick(2);
    assert(c.stage() == Stage::WaitSeed);
    for (uint32_t now = 20; now <= 620; now += 20) {
      c.receive(feedback(true), now); c.tick(now);
    }
    assert(c.stage() == Stage::Stopping); // Status alone cannot acknowledge the seed.
    for (const auto &f : tx.frames) if (f.len == 8) assert(f.data[0] == 0);
  }
  {
    FakeTransport tx; Controller c(1, tx);
    c.receive(feedback(true), 0); assert(c.arm(1));
    c.receive(feedback(true), 2); c.tick(2);
    c.receive(feedback(false), 3); c.tick(3); assert(c.stage() == Stage::WaitRun);
    Target t; assert(c.targetAtDelta(1, t)); assert(!c.setTarget(t, 100, 4));
    // A fresh status that remains STOPPED cannot report successful arm.
    c.receive(feedback(true), 4); c.tick(4); assert(c.stage() == Stage::WaitRun);
    c.stop(5); c.tick(25); assert(c.stage() == Stage::Stopping);
    c.receive(feedback(true), 26); c.tick(26); assert(c.stage() == Stage::Idle);
  }
  std::puts("PASS safety: limits, stale status, faults, current/travel excursions, TX failure, mode drift, timeouts, rollover");
}

void queuedFeedbackTests() {
  {
    FakeTransport tx; Controller c(1,tx); advanceToArmed(c,tx,Mode::Mit);
    const size_t before=tx.frames.size();
    assert(!c.receive(feedback(true,Mode::Mit,4),200,20));
    c.tick(200);
    assert(c.stage()==Stage::Stopping && !c.fresh(200));
    assert(c.statusSample().rxMs==6);
    // Only stops and neutral targets (rpm 0, kp=kd=0, zero current) after the trip.
    for(size_t i=before;i<tx.frames.size();++i) {
      const Frame &f=tx.frames[i];
      const bool neutral=f.len==12 && get16(f.data+4)==0x8000 && get16(f.data+6)==0 &&
                         get16(f.data+8)==0 && get16(f.data+10)==0x8000;
      assert((f.len==8 && f.data[0]==0) || neutral);
    }
  }
  for(uint32_t base : {0U,0xFFFFFFF0U}) {
    FakeTransport tx; Controller c(1,tx);
    c.receive(feedback(true),base); assert(c.arm(base+10));
    c.receive(feedback(true),base+11,base+9); c.tick(base+11); assert(c.stage()==Stage::WaitStop);
    c.receive(feedback(true),base+12,base+10); c.tick(base+12); assert(c.stage()==Stage::WaitStop);
    c.receive(feedback(true),base+13,base+11); c.tick(base+13); assert(c.stage()==Stage::WaitSeed);
    c.receive(feedback(false),base+14,base+12); c.tick(base+14); assert(c.stage()==Stage::WaitSeed);
    c.receive(feedback(false),base+15,base+13); c.tick(base+15); assert(c.stage()==Stage::WaitSeed);
    c.receive(feedback(false),base+16,base+14); c.tick(base+16); assert(c.stage()==Stage::WaitRun);
    c.receive(feedback(true,Mode::Mit,4),base+17,base+15); c.tick(base+17); assert(c.stage()==Stage::WaitRun);
    c.receive(feedback(true,Mode::Mit,4),base+18,base+16); c.tick(base+18); assert(c.stage()==Stage::WaitRun);
    c.receive(feedback(true,Mode::Mit,4),base+19,base+17); c.tick(base+19); assert(c.stage()==Stage::Armed);
    c.stop(base+20);
    c.receive(feedback(true),base+21,base+19); c.tick(base+21); assert(c.stage()==Stage::Stopping);
    c.receive(feedback(true),base+22,base+20); c.tick(base+22); assert(c.stage()==Stage::Stopping);
    c.receive(feedback(true),base+23,base+21); c.tick(base+23); assert(c.stage()==Stage::Idle);
  }
  {
    FakeTransport tx; Controller c(1,tx); advanceToArmed(c,tx,Mode::Mit);
    tx.accept=false; c.stop(10);
    c.receive(feedback(true),11); c.tick(11); assert(c.stage()==Stage::Stopping);
    tx.accept=true; c.tick(30);
    c.receive(feedback(true),31,20); c.tick(31); assert(c.stage()==Stage::Stopping);
    c.receive(feedback(true),32,31); c.tick(32); assert(c.stage()==Stage::Idle);
  }
  std::puts("PASS queued feedback: expired RX cannot revive control, pre-request/same-ms stop/seed/run gates, rejected-stop retry and millis rollover");
}
Frame withCurrent(Frame f, int16_t counts) { put16(f.data + 8, uint16_t(32768 + counts)); return f; }
void tripDetailTests() {
  const int16_t overA = 200; // 200 * 11/4096 = 0.537 A > 0.5 A default limit.
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Position);
    Target t; c.targetAtDelta(1, t); assert(c.setTarget(t, 1000, 8));
    int32_t p; countsFromDegrees(0.5, p);
    c.receive(feedback(false, Mode::Position, 4, p, 12), 9);   // peak rpm 12, within limits
    c.receive(feedback(false, Mode::Position, 4, 0, 31), 10);  // speed only
    assert(c.stage() == Stage::Stopping && std::string(c.reason()) == "feedback speed limit");
    assert(c.tripSample().valid && !c.tripSample().isStatus);
    assert(std::abs(c.tripSample().rpm - 31) < 1e-9 && c.tripSample().current == 0);
    assert(std::abs(c.peaks().rpm - 31) < 1e-9 && std::abs(c.peaks().deltaDeg - 0.5) < 1e-3);
    assert(c.peaks().samples == 2);
    // Later excursions after the first trip neither replace the reason nor the sample.
    c.receive(withCurrent(feedback(false, Mode::Position, 4, 0, 99), overA), 11);
    assert(std::string(c.reason()) == "feedback speed limit" && std::abs(c.tripSample().rpm - 31) < 1e-9);
    assert(c.peaks().samples == 2); // Peaks stop at the end of the test.
    c.receive(feedback(true, Mode::Position), 12); c.tick(12); assert(c.stage() == Stage::Fault);
    assert(c.clear(13) && !c.tripSample().valid);
  }
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    c.receive(withCurrent(feedback(true, Mode::Mit, 4), -overA), 10);
    assert(std::string(c.reason()) == "feedback current limit");
    assert(c.tripSample().isStatus && c.tripSample().current < -0.5);
  }
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    c.receive(withCurrent(feedback(false, Mode::Mit, 4, 0, -40), overA), 10);
    assert(std::string(c.reason()) == "feedback current+speed limit");
  }
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    c.tick(200); assert(std::string(c.reason()) == "feedback timeout" && !c.tripSample().valid);
  }
  {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Speed);
    Target t; c.targetAtDelta(0, t); t.rpm = 5; assert(c.setTarget(t, 1000, 8));
    c.receive(feedback(false, Mode::Speed, 4, 0, 6), 9);
    assert(c.peaks().samples == 1 && c.peaks().rpm == 6);
    c.stop(10); c.receive(feedback(true, Mode::Speed), 11); c.tick(11); assert(c.stage() == Stage::Idle);
    c.receive(feedback(true, Mode::Speed), 12); assert(c.arm(13) && c.peaks().samples == 0); // New session resets.
  }
  std::puts("PASS trip detail: split current/speed reasons, first tripping frame kept, per-test peaks and resets");
}
// Scripted live source: ramps position by `step` counts per period, records dt.
struct RampSource : TargetSource {
  int32_t step = 0; double kp = 0, kd = 0, ff = 0; LiveStep mode = LiveStep::Send;
  std::vector<uint32_t> dts; unsigned calls = 0;
  LiveStep next(const LiveContext &ctx, Target &out) override {
    ++calls; dts.push_back(ctx.dtMs);
    out = ctx.previous; out.position += step; out.kp = kp; out.kd = kd; out.current = ff;
    return mode;
  }
  const char *faultReason() const override { return "ramp fault"; }
};
// Feed fresh reply + status frames and tick once per ms from t0 to t1 (exclusive).
void runLive(Controller &c, uint32_t t0, uint32_t t1, int32_t pos = 0, bool hb = true) {
  for (uint32_t t = t0; t < t1; ++t) {
    c.receive(feedback(false, Mode::Mit, 4, pos), t);
    if (t % 20 == 0) c.receive(feedback(true, Mode::Mit, 4, pos), t);
    if (hb) c.hostAlive(t);
    c.tick(t);
    if (c.stage() != Stage::Armed) return;
  }
}
void liveTests() {
  {
    FakeTransport tx; Controller c(1, tx); RampSource src;
    assert(!c.startLive(&src, 0)); // Not armed.
    advanceToArmed(c, tx, Mode::Mit);
    assert(!c.startLive(nullptr, 7));
    c.receive(feedback(false, Mode::Mit, 4), 7);
    assert(c.startLive(&src, 7) && c.testing() && c.run() == Run::Live);
    Target t; c.targetAtDelta(1, t); assert(!c.setTarget(t, 1000, 8)); // One run at a time.
    Limits l; assert(!c.setLimits(l)); // Never while armed.
    src.step = 100; // ~0.017 deg per period.
    const size_t before = tx.frames.size();
    runLive(c, 8, 60);
    assert(c.stage() == Stage::Armed && src.calls >= 9);
    assert(tx.frames.size() > before && tx.frames.back().len == 12);
    for (size_t i = 1; i < src.dts.size(); ++i) assert(src.dts[i] >= 5 && src.dts[i] <= 6);
    assert(c.target().position == int32_t(src.calls) * 100);
    // Past the 10 s arm session: live is governed by liveMaxMs, not sessionMs.
    src.step = 0; runLive(c, 60, 10100);
    assert(c.stage() == Stage::Armed);
  }
  {
    FakeTransport tx; Controller c(1, tx); RampSource src; advanceToArmed(c, tx, Mode::Mit);
    c.receive(feedback(false, Mode::Mit, 4), 7); assert(c.startLive(&src, 7));
    runLive(c, 8, 600, 0, false); // Host silent > 500 ms.
    assert(c.stage() == Stage::Stopping && std::string(c.reason()) == "host heartbeat lost");
  }
  {
    Limits l; l.liveMaxMs = 200;
    FakeTransport tx; Controller c(1, tx, l); RampSource src; advanceToArmed(c, tx, Mode::Mit);
    c.receive(feedback(false, Mode::Mit, 4), 7); assert(c.startLive(&src, 7));
    runLive(c, 8, 400);
    assert(c.stage() == Stage::Stopping && std::string(c.reason()) == "none"); // Normal end.
    const Frame &stopFrame = tx.frames[tx.frames.size() - 2]; // then the neutral target
    assert(!c.testing() && stopFrame.len == 8 && stopFrame.data[0] == 0 && tx.frames.back().len == 12);
  }
  const auto expectTrip = [](RampSource src, const char *why) {
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    c.receive(feedback(false, Mode::Mit, 4), 7); assert(c.startLive(&src, 7));
    runLive(c, 8, 100);
    assert(c.stage() == Stage::Stopping);
    if (std::string(c.reason()) != why) { std::printf("got '%s' want '%s'\n", c.reason(), why); assert(false); }
  };
  { RampSource s; s.kp = 0.009; expectTrip(s, "live target outside limits"); }
  { RampSource s; s.step = 400000; expectTrip(s, "live target outside limits"); }   // > targetDeg (5)
  { Limits l; RampSource s; s.step = 25000; // 4.3 deg/period within targetDeg but too fast for 2 deg slew
    FakeTransport tx; l.liveStepDeg = 2; Controller c(1, tx, l); advanceToArmed(c, tx, Mode::Mit);
    c.receive(feedback(false, Mode::Mit, 4), 7); assert(c.startLive(&s, 7)); runLive(c, 8, 50);
    assert(std::string(c.reason()) == "live target step too large"); }
  { // 3.4 deg/period ramp against a rotor that never moves: one period over the
    // ceiling is tolerated, the second consecutive one trips.
    Limits l; l.targetDeg = 100; RampSource src; src.step = 20000; src.kp = 0.008;
    FakeTransport tx; Controller c(1, tx, l); advanceToArmed(c, tx, Mode::Mit);
    c.receive(feedback(false, Mode::Mit, 4), 7); assert(c.startLive(&src, 7));
    runLive(c, 8, 100);
    if (std::string(c.reason()) != "live predicted current too high" || src.calls != 2) std::printf("got %s calls %u\n", c.reason(), src.calls);
    assert(std::string(c.reason()) == "live predicted current too high" && src.calls == 2); }
  { // A single over-ceiling period (cogging-noise spike) does not trip.
    struct Spike : RampSource {
      LiveStep next(const LiveContext &ctx, Target &out) override {
        RampSource::next(ctx, out); out.position = ctx.anchor + (calls == 3 ? 40000 : 0); out.kp = 0.008;
        return LiveStep::Send;
      }
    } src;
    Limits l; l.targetDeg = 100; FakeTransport tx; Controller c(1, tx, l); advanceToArmed(c, tx, Mode::Mit);
    c.receive(feedback(false, Mode::Mit, 4), 7); assert(c.startLive(&src, 7));
    runLive(c, 8, 100);
    assert(c.stage() == Stage::Armed && src.calls > 10); }
  { // Prediction advances the stale reply at the filtered speed: a rotor tracking a
    // 300 rpm ramp is not mistaken for a one-period tracking error.
    Target t; t.position = 0; t.rpm = 300; t.kp = 0.008;
    Feedback m; m.position = -countsFromRotorDeg(300 * 0.006 * 7.5); m.rpm = 300;
    assert(std::abs(predictedLiveCurrent(t, m, 300, 7.5)) < 1e-3);
    assert(std::abs(predictedMitCurrent(t, m)) > 0.25); }
  { RampSource s; s.mode = LiveStep::Fault; expectTrip(s, "ramp fault"); }
  {
    FakeTransport tx; Controller c(1, tx); RampSource src; src.mode = LiveStep::Stop; advanceToArmed(c, tx, Mode::Mit);
    c.receive(feedback(false, Mode::Mit, 4), 7); assert(c.startLive(&src, 7));
    runLive(c, 8, 50); assert(c.stage() == Stage::Stopping && std::string(c.reason()) == "none");
  }
  {
    FakeTransport tx; Controller c(1, tx); RampSource src; advanceToArmed(c, tx, Mode::Speed);
    c.receive(feedback(false, Mode::Speed, 4), 7); assert(!c.startLive(&src, 7)); // MIT only.
  }
  {
    FakeTransport tx; Controller c(1, tx); RampSource src; advanceToArmed(c, tx, Mode::Mit);
    c.receive(feedback(false, Mode::Mit, 4), 7); assert(c.startLive(&src, 7));
    for (uint32_t t = 8; t < 300 && c.stage() == Stage::Armed; ++t) { // Status keeps flowing, replies stop.
      if (t % 20 == 0) c.receive(feedback(true, Mode::Mit, 4), t);
      c.hostAlive(t); c.tick(t);
    }
    assert(std::string(c.reason()) == "live feedback stale" || std::string(c.reason()) == "feedback timeout");
  }
  {
    FakeTransport tx; Controller c(1, tx); Limits l; l.feedbackA = 0.9;
    assert(c.setLimits(l) && c.limits().feedbackA == 0.9); // Idle: allowed.
  }
  std::puts("PASS live: MIT-only start, per-period source with measured dt, own deadline beyond session, heartbeat, envelope/slew/predicted-current trips, stop/fault from source, stale replies, setLimits gating");
}
// X20 drive-integrated (16-20mm family): manual payloads, node-derived IDs and
// status Data19 = 6 as measured on the bench 2026-12-05, calibration gate.
// Bench 2026-12-05: the CAN controller silently stopped sending; the drive (no CAN
// timeout) kept the last torque target. Stops are never given up while unconfirmed.
bool isStop(const Frame &f) { return f.len == 8 && f.data[0] == 0; }
bool isNeutral(const Frame &f) {
  static const uint8_t zero[6] = {0x00, 0x80, 0, 0, 0, 0};
  return f.len == 12 && f.data[4] == zero[0] && f.data[5] == zero[1] && f.data[6] == 0 &&
         f.data[7] == 0 && f.data[8] == 0 && f.data[9] == 0 && f.data[10] == 0 && f.data[11] == 0x80;
}
size_t countIf(const std::vector<Frame> &v, bool (*pred)(const Frame &)) {
  return size_t(std::count_if(v.begin(), v.end(), pred));
}
void stopFallbackTests() {
  {
    // Trip: stop first, then a neutral MIT target (no torque) in the same tick.
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    tx.frames.clear(); c.trip("target TX rejected", 10);
    assert(tx.frames.size() == 2 && isStop(tx.frames[0]) && isNeutral(tx.frames[1]));
    assert(!c.stopConfirmed() && std::string(c.cause()) == "target TX rejected");
    // Lost bus: nothing confirms. Resend every 20 ms while STOPPING ...
    for (uint32_t t = 11; t <= 610; ++t) c.tick(t);
    assert(c.stage() == Stage::Stopping);
    c.tick(611); assert(c.stage() == Stage::Fault);
    assert(std::string(c.reason()) == "STOP UNCONFIRMED (target TX rejected): remove motor power");
    assert(std::string(c.cause()) == "target TX rejected" && !c.stopConfirmed());
    // ... and keep going in FAULT instead of falling silent.
    const size_t stops = countIf(tx.frames, isStop), neutral = countIf(tx.frames, isNeutral);
    assert(stops >= 30 && neutral >= 30);
    for (uint32_t t = 612; t <= 2000; ++t) c.tick(t);
    assert(countIf(tx.frames, isStop) - stops >= 69 && countIf(tx.frames, isNeutral) - neutral >= 69);
    assert(!c.clear(2000)); // Drive still unknown: cannot clear.
    // Bus back (controller re-initialised): a newer stopped status ends the resend.
    c.receive(feedback(true, Mode::Mit, 3), 2001); c.tick(2001);
    assert(c.stage() == Stage::Fault && c.stopConfirmed());
    assert(std::string(c.reason()) == "target TX rejected (stop confirmed late)");
    const size_t total = tx.frames.size();
    for (uint32_t t = 2002; t <= 2100; ++t) { c.receive(feedback(true, Mode::Mit, 3), t); c.tick(t); }
    assert(tx.frames.size() == total);
    assert(c.clear(2100) && std::string(c.reason()) == "none" && std::string(c.cause()) == "none");
  }
  {
    // A drive still reporting RUNNING never confirms; the fallback continues.
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    c.trip("host heartbeat lost", 10);
    for (uint32_t t = 11; t <= 1500; ++t) { c.receive(feedback(true, Mode::Mit, 4), t); c.tick(t); }
    assert(c.stage() == Stage::Fault && !c.stopConfirmed());
    const size_t before = countIf(tx.frames, isStop);
    for (uint32_t t = 1501; t <= 1600; ++t) { c.receive(feedback(true, Mode::Mit, 4), t); c.tick(t); }
    assert(countIf(tx.frames, isStop) - before == 5);
    // A manual stop restarts the timed STOPPING window and still confirms.
    c.stop(1601); assert(c.stage() == Stage::Stopping);
    c.receive(feedback(true, Mode::Mit, 3), 1602); c.tick(1602);
    assert(c.stage() == Stage::Fault && c.stopConfirmed());
  }
  {
    // Normal confirmed stop: no fallback traffic afterwards, reason unchanged.
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    c.trip("travel limit", 10);
    c.receive(feedback(true, Mode::Mit, 3), 11); c.tick(11);
    assert(c.stage() == Stage::Fault && c.stopConfirmed() && std::string(c.reason()) == "travel limit");
    const size_t total = tx.frames.size();
    for (uint32_t t = 12; t <= 1000; ++t) c.tick(t);
    assert(tx.frames.size() == total);
  }
  {
    // Manual stop that is never confirmed: cause is the stop request itself.
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Mit);
    c.stop(10); for (uint32_t t = 11; t <= 700; ++t) c.tick(t);
    assert(c.stage() == Stage::Fault &&
           std::string(c.reason()) == "STOP UNCONFIRMED (stop request): remove motor power");
  }
  {
    // Position mode: stop frames only, never a target built from a stale position.
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Position);
    tx.frames.clear(); c.trip("feedback timeout", 10);
    for (uint32_t t = 11; t <= 1000; ++t) c.tick(t);
    assert(c.stage() == Stage::Fault && !tx.frames.empty());
    assert(std::all_of(tx.frames.begin(), tx.frames.end(), isStop));
  }
  {
    // Speed mode: the neutral target is zero speed.
    FakeTransport tx; Controller c(1, tx); advanceToArmed(c, tx, Mode::Speed);
    tx.frames.clear(); c.trip("feedback timeout", 10);
    assert(tx.frames.size() == 2 && isStop(tx.frames[0]) && isNeutral(tx.frames[1]));
  }
  std::puts("PASS stop fallback: neutral target, resend in FAULT until confirmed, first cause kept, no position-mode target");
}
void family1620Tests() {
  const Family F = Family::Vaxor1620;
  assert(commandId(1, F) == 0x505 && controlId(1, F) == 0x506 && replyId(1, F) == 0x705 && statusId(1, F) == 0x706);
  assert(expectedMotorType(F) == 6 && expectedMotorType(Family::Vaxor2530) == 2);
  Frame f; Target t;
  // Manual section 3.1 / 4 payload examples, byte for byte.
  t.position = 65537; t.kp = 0.002; t.kd = 0.4;
  const uint8_t position[] = {0x01,0x00,0x01,0x80,0x00,0x80,0xC8,0x00,0x28,0x00,0x00,0x80};
  assert(encodeTarget(1, t, f, F) && f.id == 0x505 && f.len == 12 && std::equal(f.data, f.data + 12, position));
  t = Target{}; t.position = 65537; t.current = 200.0 * 11 / 4096;
  const uint8_t current[] = {0x01,0x00,0x01,0x80,0x00,0x80,0x00,0x00,0x00,0x00,0xC8,0x80};
  assert(encodeTarget(1, t, f, F) && std::equal(f.data, f.data + 12, current));
  t = Target{}; t.position = 0x10000001; t.rpm = 2000;
  const uint8_t speed[] = {0x01,0x00,0x00,0x90,0x20,0xCE,0x00,0x00,0x00,0x00,0x00,0x80};
  assert(encodeTarget(1, t, f, F) && std::equal(f.data, f.data + 12, speed));
  const uint8_t run[] = {1,0,0,0,0,0,0,0}, stopSpeed[] = {0,0,1,0,0,0,0,0}, stopPos[] = {0,0,2,0,0,0,0,0};
  assert(encodeControl(1, Mode::Mit, true, f, F) && f.id == 0x506 && f.len == 8 && std::equal(f.data, f.data + 8, run));
  assert(encodeControl(1, Mode::Speed, false, f, F) && std::equal(f.data, f.data + 8, stopSpeed));
  assert(encodeControl(1, Mode::Position, false, f, F) && std::equal(f.data, f.data + 8, stopPos));
  Feedback d;
  { // Status frame captured from the X20 on the bench (diagnostic firmware, LAST_RX).
    const uint8_t raw[] = {0x05,0x05,0x00,0x21,0x0B,0x80,0x00,0x80,0xFE,0x7F,
                           0x78,0x00,0x00,0x00,0x00,0x00,0x03,0x00,0x00,0x06};
    Frame bench; bench.id = 0x706; bench.len = 20; std::copy(raw, raw + 20, bench.data);
    assert(decode(1, bench, d, F) && d.isStatus && d.position == 0x0B2100 && d.rpm == 0 &&
           std::abs(d.current + 2 * 11.0 / 4096) < 1e-12 && d.voltageRaw == 0x0078 && d.fault == 0 &&
           d.state == 3 && d.calibration == 0 && d.mode == Mode::Mit && d.motorType == 6);
    FakeTransport tx; Controller c(1, tx, Limits{}, F);
    c.receive(bench, 0); assert(c.fresh(1) && c.arm(1));
    FakeTransport tx2; Controller x25(1, tx2); // The X25S firmware must refuse this motor.
    x25.receive(bench, 0); assert(!x25.arm(1));
  }
  testFamily = F;
  f = feedback(true); assert(f.id == 0x706 && f.data[19] == 6 && decode(1, f, d, F) && d.isStatus);
  { // Full arm handshake with motor type 6 on the node-derived IDs.
    FakeTransport tx; Controller c(1, tx, Limits{}, F);
    advanceToArmed(c, tx, Mode::Mit);
    for (const auto &frame : tx.frames) assert(frame.id == 0x505 || frame.id == 0x506);
    // A status claiming the 25-30mm motor type is a mismatch: stop.
    Frame wrong = feedback(true, Mode::Mit, 4); wrong.data[19] = 2;
    c.receive(wrong, 10); assert(c.stage() == Stage::Stopping && std::string(c.reason()) == "motor fault/state/type");
  }
  { // The manual's Data19 = 0 is not accepted either.
    FakeTransport tx; Controller c(1, tx, Limits{}, F);
    Frame zero = feedback(true); zero.data[19] = 0;
    c.receive(zero, 0); assert(!c.arm(1));
  }
  for (const uint8_t cal : {0, 1, 2, 3}) { // calibrating (1) or failed (3) blocks enable
    testCalibration = cal;
    FakeTransport tx; Controller c(1, tx, Limits{}, F);
    c.receive(feedback(true), 0);
    assert(c.arm(1) == (cal == 0 || cal == 2));
  }
  { // The 25-30mm family keeps its previous behaviour (no calibration gate).
    testFamily = Family::Vaxor2530; testCalibration = 3;
    FakeTransport tx; Controller c(1, tx);
    c.receive(feedback(true), 0); assert(c.arm(1));
  }
  testFamily = Family::Vaxor2530; testCalibration = 0;
  std::puts("PASS 16-20mm family (X20): manual payloads, node IDs, bench status frame, type 6 only, cross-family rejection, calibration gate");
}
int main() { protocolTests(); splitFeedbackTests(); sessionTests(); safetyTests(); queuedFeedbackTests(); tripDetailTests(); liveTests(); family1620Tests(); stopFallbackTests(); }

