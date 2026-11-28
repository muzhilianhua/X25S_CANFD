#include <apps.h>
#include <params.h>
#include "motor_model.h"
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

using namespace vaxor;
struct FakeTransport : Transport {
  std::vector<Frame> frames;
  bool send(const Frame &f) override { frames.push_back(f); return true; }
};
Limits benchLimits(uint32_t livePeriodMs = 1) {
  Limits l;
  l.livePeriodMs = livePeriodMs;
  l.targetDeg = 3600; l.travelDeg = 42000; l.commandRpm = 2000; l.feedbackRpm = 3000;
  l.feedforwardA = 0.5; l.feedbackA = 1.0; l.kp = 0.008; l.kd = 1;
  return l;
}
AppEnv benchEnv() {
  AppEnv e; e.cmdRpm = 2000; e.targetDeg = 3600; e.ffCapA = 0.5; return e;
}
// Controller + model closed loop at 1 ms ticks with 0.1 ms plant substeps.
struct Bench {
  FakeTransport tx;
  Controller c;
  MotorModel mm;
  uint32_t t = 100;
  size_t seen = 0;
  explicit Bench(Limits l = benchLimits()) : c(1, tx, l) {}
  double maxAmps = 0; // peak drive current seen by the plant (not just sampled)
  void ms(bool hb = true) {
    // Like the real drive, the reply reports the state just before the new target
    // takes effect, i.e. the end of the previous period (bench 2026-11-27).
    bool reply = false;
    Frame replyFrame;
    for (; seen < tx.frames.size(); ++seen) {
      if (mm.control(tx.frames[seen], 1)) continue;
      const Frame before = mm.feedback(1, false);
      if (mm.decodeTarget(tx.frames[seen], 1)) { reply = true; replyFrame = before; }
    }
    for (int k = 0; k < 10; ++k) { mm.step(1e-4); maxAmps = std::max(maxAmps, std::abs(mm.amps)); }
    if (reply) c.receive(replyFrame, t);
    if (t % 20 == 0) c.receive(mm.feedback(1, true), t);
    if (hb) c.hostAlive(t);
    c.tick(t);
    ++t;
  }
  void run(uint32_t n) { for (uint32_t i = 0; i < n && c.stage() != Stage::Fault; ++i) ms(); }
  void arm() {
    for (int i = 0; i < 40; ++i) ms();
    assert(c.arm(t));
    for (int i = 0; i < 200 && c.stage() != Stage::Armed; ++i) ms();
    assert(c.stage() == Stage::Armed);
  }
  double outDeg() const { return (mm.deg - protocolDegrees(c.anchor())) / 50.0; }
};

void paramTests() {
  static const ParamDef defs[] = {
    {"a", "x", 0, 10, 5, false},
    {"b", "n", 0, 10, 2, true},
  };
  const ParamRule rule = [](const double *v) -> const char * { return v[0] > v[1] ? nullptr : "a must exceed b"; };
  ParamSet<2> p(defs, 3, rule);
  assert(p.get(0) == 5 && p.get(1) == 2 && p.find("b") == 1 && p.find("zz") == -1);
  assert(std::string(p.set(0, 11)) == "out of range");
  assert(std::string(p.set(1, 2.5)) == "out of range");          // integer
  assert(std::string(p.set(1, 6)) == "a must exceed b");         // cross rule
  assert(p.set(0, 9) == nullptr && p.set(1, 6) == nullptr);
  uint8_t blob[ParamSet<2>::BLOB_SIZE];
  assert(p.serialize(blob, sizeof(blob)) == sizeof(blob));
  ParamSet<2> q(defs, 3, rule);
  assert(q.deserialize(blob, sizeof(blob)) == nullptr && q.get(0) == 9 && q.get(1) == 6);
  ParamSet<2> other(defs, 4, rule);
  assert(std::string(other.deserialize(blob, sizeof(blob))) == "blob header" && other.get(0) == 5);
  assert(std::string(q.deserialize(blob, sizeof(blob) - 1)) == "blob size");
  uint8_t bad[sizeof(blob)]; std::memcpy(bad, blob, sizeof(blob)); bad[14] ^= 1;
  assert(std::string(q.deserialize(bad, sizeof(bad))) == "blob crc");
  // A CRC-valid blob carrying an out-of-range value is still rejected.
  std::memcpy(bad, blob, sizeof(blob));
  const double fifty = 50; std::memcpy(bad + ParamSet<2>::HEADER, &fifty, sizeof(double));
  const uint32_t crc = crc32(bad, ParamSet<2>::HEADER + 2 * sizeof(double));
  for (int i = 0; i < 4; ++i) bad[ParamSet<2>::HEADER + 16 + i] = uint8_t(crc >> (8 * i));
  assert(std::string(q.deserialize(bad, sizeof(bad))) == "a" && q.get(0) == 9);
  std::puts("PASS params: range/integer/cross-rule set, blob roundtrip, size/header/crc/value rejection");
}

void compensationTests() {
  CompParams p;
  assert(frictionAmps(p, 0, 1) == 0);
  assert(std::abs(frictionAmps(p, 1000, 1) - 0.236) < 1e-3 && std::abs(frictionAmps(p, -1000, 1) + 0.236) < 1e-3);
  assert(std::abs(frictionAmps(p, 1000, 0.75) - 0.75 * 0.236) < 1e-3);
  assert(coggingAmps(p, 10, 150) == 0 && coggingAmps(p, 10, -200) == 0); // faded out
  const double at = coggingAmps(p, 12.3 + 100 * 0.006 * 8, 0);
  assert(std::abs(coggingAmps(p, 12.3, 100) - at * (1 - 100.0 / 150)) < 1e-12); // lookahead + fade
  // 9x dominates: half a 9x period (20 deg) flips the main term.
  CompParams only9 = p; only9.cogA[1] = only9.cogA[2] = 0;
  assert(std::abs(coggingAmps(only9, 5, 0) + coggingAmps(only9, 25, 0)) < 1e-9);
  bool clip = false;
  assert(clampAbs(0.5, 0.3, clip) == 0.3 && clip);
  std::puts("PASS compensation: tanh friction, gain, cogging lookahead/fade, 9x periodicity, clamp");
}

void servoTests() {
  Bench b; b.arm();
  ServoApp app; app.start(benchEnv()); app.set("goal", 2.0); // output deg = 100 deg rotor
  b.ms(); assert(b.c.startLive(&app, b.t));
  b.run(2500);
  if (b.c.stage() != Stage::Armed) std::printf("servo stage %s reason %s t=%u out=%.3f\n", stageName(b.c.stage()), b.c.reason(), b.t, b.outDeg());
  assert(b.c.stage() == Stage::Armed);
  assert(std::abs(app.position() - 2.0) < 1e-9);
  if (std::abs(b.outDeg() - 2.0) > 0.05) { std::printf("servo err %.4f out deg\n", b.outDeg() - 2.0); assert(false); }
  app.set("goal", -1.0); b.run(2500);
  assert(b.c.stage() == Stage::Armed && std::abs(b.outDeg() + 1.0) < 0.05);
  app.set("goal", 1e6); assert(app.flags() & APP_GOAL_CLIPPED && app.goal() < 72);
  b.c.stop(b.t); b.run(100); assert(b.c.stage() == Stage::Idle);
  std::puts("PASS servo: trapezoid reaches +2/-1 output deg within 0.05 deg, no trip, goal clamp, clean stop");
}

void torqueTests() {
  {
    Bench b; b.arm();
    TorqueApp app; app.cfg.windowDeg = 3; app.start(benchEnv()); app.set("tau", 0.25);
    b.ms(); assert(b.c.startLive(&app, b.t));
    b.run(3000);
    assert(b.c.stage() == Stage::Armed);
    assert(b.outDeg() > 2.5 && b.outDeg() < 3.6); // pushed into the window, then torque withheld
    assert(app.flags() & APP_WINDOW);
  }
  {
    Bench b; b.arm();
    TorqueApp app; app.cfg.vmaxRpm = 100; app.cfg.kd = 0; app.start(benchEnv()); app.set("tau", 0.3);
    b.ms(); assert(b.c.startLive(&app, b.t));
    b.run(2000);
    assert(b.c.stage() == Stage::Fault && std::string(b.c.reason()) == "torque app speed limit");
  }
  std::puts("PASS torque: commanded torque moves the joint, window withholds torque, app speed trip");
}

void admittanceTests() {
  {
    Bench b; b.arm();
    AdmittanceApp app; app.start(benchEnv());
    b.ms(); assert(b.c.startLive(&app, b.t));
    b.run(1000);
    assert(b.c.stage() == Stage::Armed && std::abs(b.outDeg()) < 0.5); // no drift without force
    b.mm.extNm = 0.5 / (50 * 0.6); // 0.5 N*m at the output
    b.run(4000);
    assert(b.c.stage() == Stage::Armed);
    const double pushed = b.outDeg();
    if (!(pushed > 4 && pushed < 16)) { std::printf("admit pushed %.3f deg\n", pushed); assert(false); }
    b.mm.extNm = 0;
    b.run(5000);
    assert(b.c.stage() == Stage::Armed);
    if (!(std::abs(b.outDeg()) < 0.4 * pushed)) { std::printf("admit released %.3f deg\n", b.outDeg()); assert(false); }
  }
  {
    Bench b; b.arm();
    AdmittanceApp app; app.cfg.k = 0; app.start(benchEnv());
    b.ms(); assert(b.c.startLive(&app, b.t)); b.run(50);
    assert(std::string(b.c.reason()) == "admittance needs M>0 and K>0");
  }
  std::puts("PASS admittance: no drift at rest, yields to 0.5 N*m push, springs back on release, rejects K=0");
}

// Regressions from the 2026-11-25 bench log.
void benchLogRegressions() {
  { // Torque app at zero command must not self-excite (rotor buzzed at +-120 rpm).
    Bench b; b.arm();
    TorqueApp app; app.start(benchEnv());
    b.ms(); assert(b.c.startLive(&app, b.t));
    double maxRpm = 0;
    for (int i = 0; i < 2000; ++i) { b.ms(); maxRpm = std::max(maxRpm, std::abs(b.mm.rpm)); }
    if (maxRpm > 5) { std::printf("torque idle chatter %.1f rpm\n", maxRpm); assert(false); }
    assert(b.c.stage() == Stage::Armed && std::abs(b.outDeg()) < 0.05);
  }
  { // Ramping torque into the window, then far beyond it: no trip, window flag, holds.
    Bench b; b.arm();
    TorqueApp app; app.start(benchEnv());
    b.ms(); assert(b.c.startLive(&app, b.t));
    for (int k = 1; k <= 30; ++k) { app.set("tau", 0.02 * k); b.run(200); }
    assert(b.c.stage() == Stage::Armed);
    if (!(b.outDeg() > 29 && b.outDeg() < 36)) { std::printf("torque window out %.2f\n", b.outDeg()); assert(false); }
    assert(app.flags() & APP_WINDOW);
    app.set("tau", -0.3); b.run(1500);               // reverse torque leaves the window
    assert(b.c.stage() == Stage::Armed && b.outDeg() < 29);
  }
  { // Large torque with a wide window: soft speed limit instead of a trip.
    Bench b; b.arm();
    TorqueApp app; app.cfg.windowDeg = 150; app.start(benchEnv()); app.set("tau", 0.6);
    b.ms(); assert(b.c.startLive(&app, b.t));
    double maxFilt = 0; bool limited = false;
    for (int i = 0; i < 1500 && b.c.stage() == Stage::Armed; ++i) {
      b.ms(); maxFilt = std::max(maxFilt, std::abs(b.c.rpmFiltered())); limited |= (app.flags() & APP_SPEED_CLIPPED) != 0;
    }
    if (b.c.stage() != Stage::Armed) { std::printf("torque soft limit tripped: %s\n", b.c.reason()); assert(false); }
    if (!(maxFilt < 1.2 * 600 && limited)) { std::printf("soft limit maxFilt %.0f limited %d\n", maxFilt, limited); assert(false); }
  }
  { // Servo far and fast (tripped above ~20 deg/s before): completes, at worst saturating.
    Bench b; b.arm();
    ServoApp app; app.cfg.vmaxDps = 40; app.cfg.accDps2 = 400; app.start(benchEnv()); app.set("goal", 60);
    b.ms(); assert(b.c.startLive(&app, b.t));
    b.run(5000);
    if (b.c.stage() != Stage::Armed) { std::printf("servo 60deg: %s\n", b.c.reason()); assert(false); }
    if (std::abs(b.outDeg() - 60) > 0.1) { std::printf("servo 60deg err %.3f\n", b.outDeg() - 60); assert(false); }
  }
  { // Admittance: a 1.0 N*m push exceeds the current budget -> yields, no trip, springs back.
    Bench b; b.arm();
    AdmittanceApp app; app.start(benchEnv());
    b.ms(); assert(b.c.startLive(&app, b.t));
    b.run(500);
    // Hand model as in the simulator: 1.0 N*m fading to zero over 20 deg of output travel.
    const double from = b.mm.deg;
    bool sat = false;
    for (int i = 0; i < 3000 && b.c.stage() == Stage::Armed; ++i) {
      const double travel = std::abs(b.mm.deg - from) / 50.0;
      b.mm.extNm = travel >= 20 ? 0 : 1.0 * (1 - travel / 20) / (50 * 0.6);
      b.ms(); sat |= (app.flags() & APP_CURRENT_SAT) != 0;
    }
    if (b.c.stage() != Stage::Armed) { std::printf("admit 1.0Nm: %s\n", b.c.reason()); assert(false); }
    const double pushed = b.outDeg();
    b.mm.extNm = 0; b.run(5000);
    if (b.c.stage() != Stage::Armed) { std::printf("admit release: %s\n", b.c.reason()); assert(false); }
    if (!(pushed > 4 && std::abs(b.outDeg()) < 0.5 * pushed)) { std::printf("admit pushed %.2f released %.2f sat %d\n", pushed, b.outDeg(), sat); assert(false); }
  }
  std::puts("PASS bench-log regressions: torque idle no chatter, window hold + reverse, soft speed limit, servo 60deg@40dps, admittance 1 N*m yield");
}
// 2026-11-27 log: the drive holds p_des between targets, so current saw-tooths with
// peak-to-peak Kp*speed*period; replies sample its trough (servo at 250 rpm, 5 ms:
// mean reply current -0.33 A against +0.14 A of friction) and status frames caught
// peaks above 1 A. A 1 ms live period shrinks the saw-tooth 5x.
// Raw constant-speed MIT ramp with no app-side budget: isolates the drive's
// hold-p_des-between-targets saw-tooth from the protections that now hide it.
struct RampSource : TargetSource {
  double rpm = 250, kp = 0.008, kd = 1, ffA = 0.14;
  LiveStep next(const LiveContext &ctx, Target &out) override {
    const double deg = rpm * 6.0 * ctx.elapsedMs / 1000.0;
    out.position = ctx.anchor + countsFromRotorDeg(deg);
    out.rpm = rpm; out.kp = kp; out.kd = kd; out.current = ffA;
    return LiveStep::Send;
  }
};
struct Cruise { double meanReplyA, peakA; };
Cruise rampCruise(uint32_t periodMs) {
  Limits l = benchLimits(periodMs); l.feedbackA = 3; // observe, do not trip
  Bench b(l); b.arm();
  RampSource src; b.ms(); assert(b.c.startLive(&src, b.t));
  b.run(400); b.maxAmps = 0;
  double sum = 0; int n = 0; uint32_t seq = b.c.replySample().count;
  for (int i = 0; i < 1000 && b.c.stage() == Stage::Armed; ++i) {
    b.ms();
    if (b.c.replySample().count != seq) { sum += b.c.replySample().value.current; ++n; seq = b.c.replySample().count; }
  }
  assert(b.c.stage() == Stage::Armed && n > 100);
  return {sum / n, b.maxAmps};
}
void sawtoothTests() {
  // 250 rpm, Kp 0.008: Kp' * v * T = 7.17 A/rad * 26.2 rad/s * T -> 0.94 A p-p at 5 ms.
  const Cruise r5 = rampCruise(5), r1 = rampCruise(1);
  std::printf("  250 rpm ramp: 5 ms mean reply %.3f A peak %.3f A | 1 ms mean reply %.3f A peak %.3f A\n",
              r5.meanReplyA, r5.peakA, r1.meanReplyA, r1.peakA);
  assert(r5.meanReplyA < -0.1 && r5.peakA > 0.9); // reply samples the trough, peaks hidden
  // 1 ms: ~0.19 A p-p around friction; what remains of the peak is uncompensated cogging.
  assert(r1.meanReplyA > 0 && r1.peakA < 0.6 * r5.peakA);
  { // Servo at 5 ms: the peak-horizon prediction saturates instead of tripping.
    Bench b(benchLimits(5)); b.arm();
    ServoApp app; app.cfg.vmaxDps = 30; app.cfg.accDps2 = 400; app.start(benchEnv()); app.set("goal", 40);
    b.ms(); assert(b.c.startLive(&app, b.t));
    b.run(3000);
    assert(b.c.stage() == Stage::Armed && b.maxAmps < 1.0);
  }
  { // Servo at 1 ms: 50 deg/s (tripped at 1.09 A on the bench with 5 ms) reaches the goal.
    Bench b(benchLimits(1)); b.arm();
    ServoApp app; app.cfg.vmaxDps = 50; app.cfg.accDps2 = 400; app.start(benchEnv()); app.set("goal", 60);
    b.ms(); assert(b.c.startLive(&app, b.t));
    b.run(2500);
    if (b.c.stage() != Stage::Armed || b.maxAmps >= 0.9 || std::abs(b.outDeg() - 60) > 0.1) {
      std::printf("50 deg/s: stage %d peak %.3f out %.3f\n", int(b.c.stage()), b.maxAmps, b.outDeg()); assert(false);
    }
  }
  { // Speed tests ramp instead of stepping 0 -> 1000 rpm.
    Limits l = benchLimits(); l.speedRampRpmS = 4000;
    Bench b(l); b.mm.mode = 1;
    for (int i = 0; i < 40; ++i) b.ms();
    assert(b.c.mode(Mode::Speed, b.t));
    for (int i = 0; i < 100 && b.c.stage() != Stage::Idle; ++i) b.ms();
    assert(b.c.arm(b.t));
    for (int i = 0; i < 200 && b.c.stage() != Stage::Armed; ++i) b.ms();
    Target t; assert(b.c.targetAtDelta(0, t)); t.rpm = 1000;
    assert(b.c.setTarget(t, 1000, b.t));
    b.run(100); const double at100 = b.c.target().rpm;
    b.run(200);
    assert(at100 > 300 && at100 < 500 && b.c.target().rpm == 1000);
  }
  { // Admittance virtual speed is capped (pushes drove it to 600-1160 rpm).
    Bench b; b.arm();
    AdmittanceApp app; app.cfg.vmaxRpm = 300; app.start(benchEnv());
    b.ms(); assert(b.c.startLive(&app, b.t));
    const double from = b.mm.deg; double maxCmd = 0;
    for (int i = 0; i < 3000 && b.c.stage() == Stage::Armed; ++i) {
      const double travel = std::abs(b.mm.deg - from) / 50.0;
      b.mm.extNm = travel >= 20 ? 0 : 0.8 * (1 - travel / 20) / (50 * 0.6);
      b.ms(); maxCmd = std::max(maxCmd, std::abs(b.c.target().rpm));
    }
    assert(b.c.stage() == Stage::Armed && maxCmd <= 300.5);
  }
  std::puts("PASS saw-tooth: trough sampling reproduced at 5 ms, 1 ms period shrinks it, servo saturates at 5 ms, 50 deg/s servo at 1 ms, speed ramp, admittance speed cap");
}
int main() { paramTests(); compensationTests(); servoTests(); torqueTests(); admittanceTests(); benchLogRegressions(); sawtoothTests(); }
