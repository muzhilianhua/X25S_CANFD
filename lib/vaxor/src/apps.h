#pragma once
#include "compensation.h"
#include "controller.h"
#include <cstring>

// On-board control examples. Each runs as a Controller live source at the MIT
// send period. User-facing units are OUTPUT side (deg, N*m); the protocol is
// rotor side, converted with `ratio`. Apps clamp and flag; the Controller's
// live envelope is the last line of defence and trips on anything that leaks.
namespace vaxor {
enum AppFlag : uint32_t {
  APP_FF_CLIPPED = 1u << 0,   // feedforward hit the ff cap
  APP_GOAL_CLIPPED = 1u << 1, // setpoint clamped to the allowed range
  APP_WINDOW = 1u << 2,       // torque/admittance hit its position window
  APP_SPEED_CLIPPED = 1u << 3,
  APP_CURRENT_SAT = 1u << 4,  // predicted current held at the budget (target pulled back)
};
struct AppEnv {
  double ratio = 50, kt = 0.042, eff = 0.6; // N*m/A rotor, gearbox efficiency
  double ffCapA = 0.3, cmdRpm = 1000, targetDeg = 3600; // rotor-side envelope
  CompParams comp;
  // Output torque per rotor ampere.
  double nmPerAmp() const { return kt * ratio * eff; }
};
inline int32_t countsFromRotorDeg(double deg) {
  int32_t c = 0;
  countsFromDegrees(deg, c);
  return c;
}
// Keep the predicted MIT current within ctx.budgetA instead of letting the
// controller trip: with kp > 0 the target position is pulled back toward the rotor,
// otherwise the feedforward is reduced. Returns true when it had to act.
inline bool saturateToBudget(Target &t, const LiveContext &ctx) {
  const double i = ctx.predict(t);
  if (std::abs(i) <= ctx.budgetA) return false;
  const double excess = i - (i > 0 ? ctx.budgetA : -ctx.budgetA);
  const double ampsPerDeg = mitKpAmpsPerRad(t.kp) * PI_D / 180.0;
  if (ampsPerDeg > 1e-9) {
    int32_t back = 0;
    countsFromDegrees(excess / ampsPerDeg, back);
    t.position -= back;
  } else {
    t.current -= excess;
  }
  return true;
}
inline double clampDt(uint32_t dtMs) {
  const double dt = dtMs / 1000.0;
  return dt < 0.001 ? 0.001 : (dt > 0.02 ? 0.02 : dt);
}

class App : public TargetSource {
public:
  virtual const char *name() const = 0;
  virtual void start(const AppEnv &env) = 0;
  // Live setpoint change; false if the key is unknown.
  virtual bool set(const char *key, double value) = 0;
  double tauEst() const { return tauEst_; } // output N*m (estimate or command)
  uint32_t flags() const { return flags_; }
  const char *faultReason() const override { return fault_; }

protected:
  LiveStep fail(const char *why) { fault_ = why; return LiveStep::Fault; }
  AppEnv env_;
  double tauEst_ = 0;
  uint32_t flags_ = 0;
  const char *fault_ = "app fault";
};

// Position servo: trapezoidal profile (vmax, acc) feeding MIT p_des + v_des.
// When the rotor stalls in a cogging well the target is held at the current
// budget and the profile is re-synced to it, so the move slows down instead of
// tripping; it resumes once the rotor catches up.
struct ServoConfig { double kp = 0.008, kd = 1, vmaxDps = 10, accDps2 = 100; bool comp = true; };
class ServoApp : public App {
public:
  ServoConfig cfg;
  const char *name() const override { return "servo"; }
  void start(const AppEnv &env) override {
    env_ = env; x_ = v_ = goal_ = 0; flags_ = 0; tauEst_ = 0;
    const double rpmCapDps = env.cmdRpm * 6.0 / env.ratio; // output deg/s allowed
    if (cfg.vmaxDps > rpmCapDps) { cfg.vmaxDps = rpmCapDps; flags_ |= APP_SPEED_CLIPPED; }
  }
  bool set(const char *key, double value) override {
    if (std::strcmp(key, "goal") != 0 || !std::isfinite(value)) return false;
    const double lim = 0.98 * env_.targetDeg / env_.ratio;
    goal_ = value;
    if (goal_ > lim) { goal_ = lim; flags_ |= APP_GOAL_CLIPPED; }
    if (goal_ < -lim) { goal_ = -lim; flags_ |= APP_GOAL_CLIPPED; }
    return true;
  }
  double goal() const { return goal_; }
  double position() const { return x_; }
  LiveStep next(const LiveContext &ctx, Target &out) override {
    const double dt = clampDt(ctx.dtMs), a = cfg.accDps2, vmax = cfg.vmaxDps;
    const double d = goal_ - x_;
    // Fastest speed from which we can still stop at the goal.
    double vLim = std::sqrt(2 * a * std::abs(d));
    if (vLim > vmax) vLim = vmax;
    const double vWant = d >= 0 ? vLim : -vLim, dv = a * dt;
    v_ += vWant > v_ ? std::min(dv, vWant - v_) : -std::min(dv, v_ - vWant);
    x_ += v_ * dt;
    if ((d > 0 && x_ > goal_) || (d < 0 && x_ < goal_) || (std::abs(d) < 1e-6 && std::abs(v_) < dv)) {
      x_ = goal_; v_ = 0;
    }
    out = Target{};
    out.position = ctx.anchor + countsFromRotorDeg(x_ * env_.ratio);
    out.rpm = v_ * env_.ratio / 6.0;
    out.kp = cfg.kp; out.kd = cfg.kd;
    flags_ &= ~uint32_t(APP_FF_CLIPPED | APP_CURRENT_SAT);
    if (cfg.comp) {
      const Feedback &m = ctx.reply.value;
      bool clip = false;
      out.current = clampAbs(frictionAmps(env_.comp, out.rpm, env_.comp.fricGain) +
                                 coggingAmps(env_.comp, protocolDegrees(m.position), ctx.rpmFilt),
                             env_.ffCapA, clip);
      if (clip) flags_ |= APP_FF_CLIPPED;
    }
    if (saturateToBudget(out, ctx)) {
      flags_ |= APP_CURRENT_SAT;
      // Re-sync the profile to the held target so it neither runs away nor jumps.
      x_ = protocolDegrees(int64_t(out.position) - ctx.anchor) / env_.ratio;
      const double vRotorDps = ctx.rpmFilt * 6.0;
      v_ = std::abs(vRotorDps / env_.ratio) < std::abs(v_) ? vRotorDps / env_.ratio : v_;
    }
    tauEst_ = ctx.reply.value.current * env_.nmPerAmp();
    return LiveStep::Send;
  }

private:
  double x_ = 0, v_ = 0, goal_ = 0; // output deg, deg/s
};

// Torque control: kp = 0, p_des pinned to the anchor, small kd damping,
// ff = commanded torque + friction + cogging compensation.
// Friction compensation is NOT a function of the raw measured speed: its slope at
// standstill (~0.004 A/rpm) exceeded the kd damping 11x and, with 5-10 ms of
// feedback delay, made the rotor buzz in place (bench log 2026-11-25). Coulomb
// friction follows the filtered speed only once it is clearly moving, and the
// command direction when stationary (breakaway assist).
// The speed limit is soft on the filtered speed: torque fades from 80% to 100% of
// vmaxRpm, and only 120% trips (single cogging spikes reached 616 rpm at ~300 mean).
struct TorqueConfig { double kd = 0.3, vmaxRpm = 600, windowDeg = 30; bool comp = true; };
class TorqueApp : public App {
public:
  TorqueConfig cfg;
  const char *name() const override { return "torque"; }
  void start(const AppEnv &env) override { env_ = env; tau_ = 0; flags_ = 0; tauEst_ = 0; }
  bool set(const char *key, double value) override {
    if (std::strcmp(key, "tau") != 0 || !std::isfinite(value)) return false;
    const double cap = env_.ffCapA * env_.nmPerAmp();
    tau_ = value > cap ? cap : (value < -cap ? -cap : value);
    if (tau_ != value) flags_ |= APP_GOAL_CLIPPED;
    return true;
  }
  // Coulomb + viscous friction to compensate, sign chosen without raw-speed feedback.
  static double frictionAssist(const CompParams &c, double rpmFilt, double command) {
    const double moving = 2 * c.fricV0;
    double dir = 0;
    if (std::abs(rpmFilt) > moving) dir = rpmFilt > 0 ? 1 : -1;
    else if (std::abs(command) > 1e-6) dir = command > 0 ? 1 : -1;
    return c.fricGain * (dir * c.fricC + c.fricB * rpmFilt / 1000.0);
  }
  LiveStep next(const LiveContext &ctx, Target &out) override {
    const Feedback &m = ctx.reply.value;
    const double xOut = protocolDegrees(int64_t(m.position) - ctx.anchor) / env_.ratio;
    const double speed = std::abs(ctx.rpmFilt);
    if (speed > 1.2 * cfg.vmaxRpm) return fail("torque app speed limit");
    if (std::abs(xOut) > 1.2 * cfg.windowDeg) return fail("torque app window exceeded");
    double user = tau_ / env_.nmPerAmp();
    flags_ &= ~uint32_t(APP_WINDOW | APP_FF_CLIPPED | APP_SPEED_CLIPPED | APP_CURRENT_SAT);
    if (std::abs(xOut) > cfg.windowDeg && user * xOut > 0) { user = 0; flags_ |= APP_WINDOW; }
    // Soft speed limit: fade the drive torque (not braking) between 80% and 100% of vmax.
    if (user * ctx.rpmFilt > 0 && speed > 0.8 * cfg.vmaxRpm) {
      const double keep = std::max(0.0, 1.0 - (speed - 0.8 * cfg.vmaxRpm) / (0.2 * cfg.vmaxRpm));
      user *= keep;
      flags_ |= APP_SPEED_CLIPPED;
    }
    double ff = user;
    if (cfg.comp && (std::abs(user) > 1e-6 || speed > 2 * env_.comp.fricV0))
      ff += frictionAssist(env_.comp, ctx.rpmFilt, user) +
            coggingAmps(env_.comp, protocolDegrees(m.position), ctx.rpmFilt);
    bool clip = false;
    out = Target{};
    out.position = ctx.anchor; // kp = 0: keeps the travel/target envelope satisfied
    out.kd = cfg.kd;
    out.current = clampAbs(ff, env_.ffCapA, clip);
    if (clip) flags_ |= APP_FF_CLIPPED;
    if (saturateToBudget(out, ctx)) flags_ |= APP_CURRENT_SAT;
    tauEst_ = user * env_.nmPerAmp();
    return LiveStep::Send;
  }

private:
  double tau_ = 0; // output N*m setpoint
};

// Admittance: external torque estimated from current vs friction+cogging model,
// low-pass + deadband, drives a virtual M/B/K model whose state is tracked by MIT.
struct AdmitConfig {
  double m = 0.02, b = 0.5, k = 2.0;       // kg*m^2, N*m*s/rad, N*m/rad (output)
  double deadNm = 0.1, lpfHz = 5;          // estimate conditioning
  // Softer inner loop than the servo: a released push otherwise snaps back hard
  // enough to exceed the live predicted-current ceiling (model: >0.5 N*m pushes).
  double kp = 0.004, kd = 1;               // inner MIT tracking
  double rangeDeg = 30, maxErrDeg = 2;     // output deg
  bool comp = true;
  // Rotor speed cap of the virtual model: a hard push otherwise drove it to
  // 600-1160 rpm, where the per-period current saw-tooth alone exceeds 1 A.
  double vmaxRpm = 600;
};
class AdmittanceApp : public App {
public:
  AdmitConfig cfg;
  const char *name() const override { return "admit"; }
  void start(const AppEnv &env) override {
    env_ = env; x_ = v_ = x0_ = tauF_ = 0; flags_ = 0; tauEst_ = 0;
  }
  bool set(const char *key, double value) override {
    if (std::strcmp(key, "x0") != 0 || !std::isfinite(value)) return false;
    const double lim = cfg.rangeDeg;
    x0_ = (value > lim ? lim : (value < -lim ? -lim : value)) * PI_D / 180.0;
    return true;
  }
  // Rotor-side external torque from the measured current (positive = pushes +).
  static double externalRotorNm(const AppEnv &env, const Feedback &m, double rpmFilt) {
    const double model = frictionAmps(env.comp, rpmFilt, 1.0) +
                         coggingAmps(env.comp, protocolDegrees(m.position), rpmFilt);
    return env.kt * (model - m.current);
  }
  LiveStep next(const LiveContext &ctx, Target &out) override {
    if (cfg.k <= 0 || cfg.m <= 0) return fail("admittance needs M>0 and K>0");
    const Feedback &m = ctx.reply.value;
    const double dt = clampDt(ctx.dtMs);
    const double tau = externalRotorNm(env_, m, ctx.rpmFilt) * env_.ratio * env_.eff;
    const double alpha = dt / (dt + 1.0 / (2 * PI_D * cfg.lpfHz));
    tauF_ += alpha * (tau - tauF_);
    const double mag = std::abs(tauF_) - cfg.deadNm;
    const double drive = mag > 0 ? (tauF_ > 0 ? mag : -mag) : 0;
    // Semi-implicit Euler on M*a + B*v + K*(x - x0) = drive.
    v_ += (drive - cfg.b * v_ - cfg.k * (x_ - x0_)) / cfg.m * dt;
    const double vCap = std::min(env_.cmdRpm, cfg.vmaxRpm) * RPM_TO_RADS / env_.ratio;
    flags_ &= ~uint32_t(APP_SPEED_CLIPPED | APP_WINDOW | APP_FF_CLIPPED | APP_CURRENT_SAT);
    if (std::abs(v_) > vCap) { v_ = v_ > 0 ? vCap : -vCap; flags_ |= APP_SPEED_CLIPPED; }
    x_ += v_ * dt;
    const double range = cfg.rangeDeg * PI_D / 180.0;
    if (std::abs(x_) > range) { x_ = x_ > 0 ? range : -range; v_ = 0; flags_ |= APP_WINDOW; }
    out = Target{};
    out.position = ctx.anchor + countsFromRotorDeg(x_ * 180.0 / PI_D * env_.ratio);
    out.rpm = v_ * env_.ratio / RPM_TO_RADS;
    out.kp = cfg.kp; out.kd = cfg.kd;
    if (cfg.comp) {
      bool clip = false;
      out.current = clampAbs(frictionAmps(env_.comp, out.rpm, env_.comp.fricGain) +
                                 coggingAmps(env_.comp, protocolDegrees(m.position), ctx.rpmFilt),
                             env_.ffCapA, clip);
      if (clip) flags_ |= APP_FF_CLIPPED;
    }
    // A push beyond the current budget makes the model give way (yield at constant
    // maximum torque) instead of tripping: re-sync the virtual state to the held target.
    // Yielding also means not damping the push: track the rotor's own speed.
    if (std::abs(ctx.predict(out)) > ctx.budgetA) out.rpm = ctx.rpmFilt;
    if (saturateToBudget(out, ctx)) {
      flags_ |= APP_CURRENT_SAT;
      x_ = protocolDegrees(int64_t(out.position) - ctx.anchor) / env_.ratio * PI_D / 180.0;
      v_ = ctx.rpmFilt * RPM_TO_RADS / env_.ratio;
    }
    const double xMeas = protocolDegrees(int64_t(m.position) - ctx.anchor) / env_.ratio * PI_D / 180.0;
    if (std::abs(x_ - xMeas) > cfg.maxErrDeg * PI_D / 180.0) return fail("admittance tracking error");
    tauEst_ = tauF_;
    return LiveStep::Send;
  }
  double positionDeg() const { return x_ * 180.0 / PI_D; }

private:
  double x_ = 0, v_ = 0, x0_ = 0, tauF_ = 0; // output rad, rad/s, N*m
};
} // namespace vaxor
