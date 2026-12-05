#pragma once
// Bench-fitted rigid-rotor model of the X25S-UZ50 drive for host tests and the
// pty simulator. Rotor side only. It answers the manual V20260204 frames like
// the real controller: a 12-byte reply per target frame, 20-byte status every
// 20 ms, MIT current law, internal speed/position loops (position limited to
// 3000 rpm), friction with stiction, and cogging as a conservative torque.
#include <compensation.h>
#include <protocol.h>
#include <algorithm>
#include <cmath>

namespace vaxor {
struct MotorModel {
  // Plant
  double J = 1.27e-6;     // kg*m^2, rotor + reflected gearbox (catalog 12.7 g*cm^2)
  double kt = 0.042;      // N*m/A
  double iMax = 3.2;      // A, catalog max stall current
  double stictionA = 0.13;
  CompParams truth;       // friction + cogging used as the "real" disturbance
  double extNm = 0;       // external rotor torque (+ pushes forward)
  // Drive state
  double deg = 372.94, rpm = 0, amps = 0;
  uint8_t state = 3, mode = 0;
  Target target;
  bool haveTarget = false;
  double speedInteg = 0;

  static double rad(double deg) { return deg * PI_D / 180.0; }
  static double rpmToRadS(double r) { return r * PI_D / 30.0; }

  bool decodeTarget(const Frame &f, uint8_t node) {
    if (f.id != commandId(node) || f.len != 12) return false;
    Target t;
    t.position = static_cast<int32_t>(int64_t(get32(f.data)) - 0x80000000LL);
    t.rpm = (int32_t(get16(f.data + 4)) - 32768) / 10.0;
    t.kp = get16(f.data + 6) / 100000.0;
    t.kd = get16(f.data + 8) / 100.0;
    t.current = (int32_t(get16(f.data + 10)) - 32768) * 11.0 / 4096;
    target = t; haveTarget = true;
    return true;
  }
  bool control(const Frame &f, uint8_t node) {
    if (f.id != controlId(node) || f.len != 8) return false;
    if (f.data[0] == 0) { state = 3; mode = f.data[2] <= 2 ? f.data[2] : mode; speedInteg = 0; }
    else if (state == 3) state = 4;
    return true;
  }
  int32_t counts() const { return static_cast<int32_t>(std::llround(deg * COUNTS_PER_TURN / 360.0)); }
  Frame feedback(uint8_t node, bool status) const {
    Frame f; f.id = status ? statusId(node) : replyId(node); f.len = status ? 20 : 12;
    put16(f.data, commandId(node));
    put32(f.data + 2, static_cast<uint32_t>(int64_t(counts()) + 0x80000000LL));
    put16(f.data + 6, static_cast<uint16_t>(std::llround(rpm * 10) + 32768));
    put16(f.data + 8, static_cast<uint16_t>(std::llround(amps * 4096 / 11) + 32768));
    if (status) {
      put16(f.data + 10, 0x0078);
      f.data[16] = state; f.data[17] = 0; f.data[18] = mode; f.data[19] = expectedMotorType();
    }
    return f;
  }
  // Internal speed/position loops (modes 1 and 2).
  double command(double dt) {
    if (state != 4 || !haveTarget) return 0;
    const double pdeg = protocolDegrees(target.position);
    double wantRpm = target.rpm;
    if (mode == 2) wantRpm = std::clamp((pdeg - deg) * 40.0, -3000.0, 3000.0); // P position loop
    const double err = wantRpm - rpm;
    speedInteg = std::clamp(speedInteg + err * dt * 2.0, -2.0, 2.0);
    return 0.004 * err + speedInteg;
  }
  void step(double dt) {
    double i = 0;
    if (state == 4 && haveTarget && mode == 0) {
      i = target.kp / 0.001115 * rad(protocolDegrees(target.position) - deg) +
          target.kd / 85.636 * rpmToRadS(target.rpm - rpm) + target.current;
    } else {
      i = command(dt);
    }
    i = std::clamp(i, -iMax, iMax);
    amps = state == 4 ? i : 0;
    const double cog = -kt * coggingAmps(noFade(), deg, 0); // conservative, opposes "+" where positive
    const double drive = kt * amps + extNm + cog;
    const double visc = kt * truth.fricB * std::abs(rpm) / 1000.0;
    const double coul = kt * truth.fricC;
    if (std::abs(rpm) < 0.5 && std::abs(drive) <= kt * stictionA) { rpm = 0; return; }
    const double sgn = std::abs(rpm) > 1e-9 ? (rpm > 0 ? 1.0 : -1.0) : (drive > 0 ? 1.0 : -1.0);
    const double net = drive - sgn * (coul + visc);
    double w = rpmToRadS(rpm) + net / J * dt;
    if (std::abs(rpm) > 1e-9 && (w > 0) != (rpm > 0)) w = 0; // friction cannot reverse motion
    rpm = w * 30.0 / PI_D;
    deg += rpm * 6.0 * dt;
  }

private:
  CompParams noFade() const { CompParams p = truth; p.fadeRpm = 1e12; p.latencyMs = 0; p.cogGain = 1; return p; }
};
} // namespace vaxor
