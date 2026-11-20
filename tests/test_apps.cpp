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
Limits benchLimits() {
  Limits l;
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
  void ms(bool hb = true) {
    bool reply = false;
    for (; seen < tx.frames.size(); ++seen) {
      if (!mm.control(tx.frames[seen], 1) && mm.decodeTarget(tx.frames[seen], 1)) reply = true;
    }
    for (int k = 0; k < 10; ++k) mm.step(1e-4);
    if (reply) c.receive(mm.feedback(1, false), t);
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

int main() { paramTests(); compensationTests(); servoTests(); torqueTests(); admittanceTests(); }
