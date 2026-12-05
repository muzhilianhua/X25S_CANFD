#pragma once
#include "config.h"
#include <apps.h>
#include <params.h>

// Runtime parameters exposed to the host GUI and persisted in NVS.
// Every limit's max is the config.h hard cap, so a runtime value can only be
// equal or lower. Timing internals (feedback/transition/period) are not exposed.
namespace params {
enum Id : size_t {
  LIM_CMD_RPM, LIM_FB_RPM, LIM_FB_A, LIM_FF_A, LIM_KP, LIM_KD, LIM_TARGET_DEG, LIM_TRAVEL_DEG,
  LIM_TEST_MS, LIM_SESSION_MS, LIM_SPD_RAMP, LIVE_MAX_MS, LIVE_HOST_MS, LIVE_STEP_DEG, LIVE_PERIOD_MS,
  MOT_RATIO, MOT_KT, MOT_EFF,
  COMP_FRIC_C, COMP_FRIC_B, COMP_FRIC_GAIN, COMP_FRIC_V0, COMP_COG_GAIN,
  COMP_COG9_A, COMP_COG9_PH, COMP_COG10_A, COMP_COG10_PH, COMP_COG19_A, COMP_COG19_PH,
  COMP_FADE_RPM, COMP_LAT_MS,
  SERVO_KP, SERVO_KD, SERVO_VMAX, SERVO_ACC, SERVO_COMP,
  TORQUE_KD, TORQUE_VMAX_RPM, TORQUE_WINDOW, TORQUE_COMP,
  ADMIT_M, ADMIT_B, ADMIT_K, ADMIT_DEAD, ADMIT_LPF, ADMIT_KP, ADMIT_KD, ADMIT_RANGE, ADMIT_MAXERR, ADMIT_COMP,
  ADMIT_VMAX_RPM,
  COUNT
};
constexpr uint32_t VERSION = 2; // v2: +lim.spd_ramp, live.period_ms, admit.vmax_rpm

// name, unit, min, max (= hard cap for limits), default, integer
inline const vaxor::ParamDef TABLE[COUNT] = {
  {"lim.cmd_rpm", "rpm", 10, config::MAX_COMMAND_RPM, config::MAX_COMMAND_RPM, false},
  {"lim.fb_rpm", "rpm", 20, config::MAX_FEEDBACK_RPM, config::MAX_FEEDBACK_RPM, false},
  {"lim.fb_a", "A", 0.1, config::MAX_FEEDBACK_A, config::MAX_FEEDBACK_A, false},
  {"lim.ff_a", "A", 0, config::MAX_FEEDFORWARD_A, config::MAX_FEEDFORWARD_A < 0.5 ? config::MAX_FEEDFORWARD_A : 0.5, false},
  {"lim.kp", "", 0, config::MAX_KP, config::MAX_KP, false},
  {"lim.kd", "", 0, config::MAX_KD, config::MAX_KD, false},
  {"lim.target_deg", "deg", 1, config::MAX_TARGET_DELTA_DEG, config::MAX_TARGET_DELTA_DEG, false},
  {"lim.travel_deg", "deg", 1, config::MAX_TRAVEL_DEG, config::MAX_TRAVEL_DEG, false},
  {"lim.test_ms", "ms", 100, config::MAX_TEST_MS, config::MAX_TEST_MS, true},
  {"lim.session_ms", "ms", 1000, config::SESSION_MS, config::SESSION_MS, true},
  {"lim.spd_ramp", "rpm/s", 0, 50000, 4000, false},
  {"live.max_ms", "ms", 1000, config::MAX_LIVE_MS, 60000, true},
  {"live.host_ms", "ms", 100, config::MAX_HOST_TIMEOUT_MS, 500, true},
  {"live.step_deg", "deg", 0.5, config::MAX_LIVE_STEP_DEG, 40, false},
  {"live.period_ms", "ms", 1, config::PERIOD_MS, 1, true},
  {"mot.ratio", "", 1, 200, config::MOTOR_RATIO, false},
  {"mot.kt", "Nm/A", 0.001, 1, config::MOTOR_KT, false},
  {"mot.eff", "", 0.1, 1, config::MOTOR_EFF, false},
  {"comp.fric_c", "A", 0, 0.5, config::COMP_FRIC_C, false},
  {"comp.fric_b", "A/krpm", 0, 1, config::COMP_FRIC_B, false},
  {"comp.fric_gain", "", 0, 1, 0.75, false},
  {"comp.fric_v0", "rpm", 1, 500, 20, false},
  {"comp.cog_gain", "", 0, 1.5, 1.0, false},
  {"comp.cog9_a", "A", 0, 0.5, config::COMP_COG_A[0], false},
  {"comp.cog9_ph", "deg", -180, 180, 163.6, false},
  {"comp.cog10_a", "A", 0, 0.5, config::COMP_COG_A[1], false},
  {"comp.cog10_ph", "deg", -180, 180, -85.5, false},
  {"comp.cog19_a", "A", 0, 0.5, config::COMP_COG_A[2], false},
  {"comp.cog19_ph", "deg", -180, 180, -11.0, false},
  {"comp.fade_rpm", "rpm", 0, 2000, 150, false},
  {"comp.lat_ms", "ms", 0, 30, 8, false},
  {"servo.kp", "", 0, config::MAX_KP, 0.008, false},
  {"servo.kd", "", 0, config::MAX_KD, 1, false},
  {"servo.vmax", "deg/s", 0.1, 360, 10, false},
  {"servo.acc", "deg/s2", 1, 5000, 100, false},
  {"servo.comp", "", 0, 1, 1, true},
  {"torque.kd", "", 0, config::MAX_KD, 0.3, false},
  {"torque.vmax_rpm", "rpm", 10, config::MAX_FEEDBACK_RPM, 600, false},
  {"torque.window", "deg", 0.5, 180, 30, false},
  {"torque.comp", "", 0, 1, 1, true},
  {"admit.m", "kgm2", 0.001, 10, 0.02, false},
  {"admit.b", "Nms/rad", 0.01, 50, 0.5, false},
  {"admit.k", "Nm/rad", 0.1, 100, 2, false},
  {"admit.dead", "Nm", 0, 2, 0.1, false},
  {"admit.lpf_hz", "Hz", 0.5, 50, 5, false},
  {"admit.kp", "", 0, config::MAX_KP, 0.004, false},
  {"admit.kd", "", 0, config::MAX_KD, 1, false},
  {"admit.range", "deg", 0.5, 180, 30, false},
  {"admit.maxerr", "deg", 0.05, 10, 2, false},
  {"admit.comp", "", 0, 1, 1, true},
  {"admit.vmax_rpm", "rpm", 10, config::MAX_COMMAND_RPM, 600, false},
};

// Cross-parameter consistency; nullptr when the whole set is usable.
inline const char *rule(const double *v) {
  if (v[LIM_FB_RPM] <= v[LIM_CMD_RPM]) return "lim.fb_rpm must exceed lim.cmd_rpm";
  if (v[LIM_FB_A] < v[LIM_FF_A] + 0.1) return "lim.fb_a must exceed lim.ff_a + 0.1";
  if (v[LIM_TRAVEL_DEG] <= v[LIM_TARGET_DEG]) return "lim.travel_deg must exceed lim.target_deg";
  if (v[SERVO_KP] > v[LIM_KP] || v[ADMIT_KP] > v[LIM_KP]) return "app kp above lim.kp";
  if (v[SERVO_KD] > v[LIM_KD] || v[TORQUE_KD] > v[LIM_KD] || v[ADMIT_KD] > v[LIM_KD]) return "app kd above lim.kd";
  if (v[TORQUE_VMAX_RPM] >= v[LIM_FB_RPM]) return "torque.vmax_rpm must be below lim.fb_rpm";
  if (v[TORQUE_WINDOW] * 1.2 * v[MOT_RATIO] >= v[LIM_TRAVEL_DEG]) return "torque.window exceeds travel";
  if (v[ADMIT_RANGE] * v[MOT_RATIO] >= v[LIM_TARGET_DEG]) return "admit.range exceeds lim.target_deg";
  return nullptr;
}
using Set = vaxor::ParamSet<COUNT>;

inline vaxor::Limits limits(const Set &p) {
  vaxor::Limits l;
  l.commandRpm = p.get(LIM_CMD_RPM); l.feedbackRpm = p.get(LIM_FB_RPM);
  l.feedbackA = p.get(LIM_FB_A); l.feedforwardA = p.get(LIM_FF_A);
  l.kp = p.get(LIM_KP); l.kd = p.get(LIM_KD);
  l.targetDeg = p.get(LIM_TARGET_DEG); l.travelDeg = p.get(LIM_TRAVEL_DEG);
  l.maxTestMs = uint32_t(p.get(LIM_TEST_MS)); l.sessionMs = uint32_t(p.get(LIM_SESSION_MS));
  l.feedbackMs = config::FEEDBACK_TIMEOUT_MS; l.transitionMs = config::TRANSITION_TIMEOUT_MS;
  l.periodMs = config::PERIOD_MS;
  l.liveMaxMs = uint32_t(p.get(LIVE_MAX_MS)); l.hostTimeoutMs = uint32_t(p.get(LIVE_HOST_MS));
  l.liveStepDeg = p.get(LIVE_STEP_DEG);
  l.livePeriodMs = uint32_t(p.get(LIVE_PERIOD_MS)); l.speedRampRpmS = p.get(LIM_SPD_RAMP);
  return l;
}
inline vaxor::AppEnv env(const Set &p) {
  vaxor::AppEnv e;
  e.ratio = p.get(MOT_RATIO); e.kt = p.get(MOT_KT); e.eff = p.get(MOT_EFF);
  e.ffCapA = p.get(LIM_FF_A); e.cmdRpm = p.get(LIM_CMD_RPM); e.targetDeg = p.get(LIM_TARGET_DEG);
  vaxor::CompParams &c = e.comp;
  c.fricC = p.get(COMP_FRIC_C); c.fricB = p.get(COMP_FRIC_B); c.fricGain = p.get(COMP_FRIC_GAIN);
  c.fricV0 = p.get(COMP_FRIC_V0); c.cogGain = p.get(COMP_COG_GAIN);
  c.cogA[0] = p.get(COMP_COG9_A); c.cogPhDeg[0] = p.get(COMP_COG9_PH);
  c.cogA[1] = p.get(COMP_COG10_A); c.cogPhDeg[1] = p.get(COMP_COG10_PH);
  c.cogA[2] = p.get(COMP_COG19_A); c.cogPhDeg[2] = p.get(COMP_COG19_PH);
  c.fadeRpm = p.get(COMP_FADE_RPM); c.latencyMs = p.get(COMP_LAT_MS);
  return e;
}
inline void configure(const Set &p, vaxor::ServoApp &s, vaxor::TorqueApp &t, vaxor::AdmittanceApp &a) {
  s.cfg.kp = p.get(SERVO_KP); s.cfg.kd = p.get(SERVO_KD); s.cfg.vmaxDps = p.get(SERVO_VMAX);
  s.cfg.accDps2 = p.get(SERVO_ACC); s.cfg.comp = p.get(SERVO_COMP) != 0;
  t.cfg.kd = p.get(TORQUE_KD); t.cfg.vmaxRpm = p.get(TORQUE_VMAX_RPM); t.cfg.windowDeg = p.get(TORQUE_WINDOW);
  t.cfg.comp = p.get(TORQUE_COMP) != 0;
  a.cfg.m = p.get(ADMIT_M); a.cfg.b = p.get(ADMIT_B); a.cfg.k = p.get(ADMIT_K);
  a.cfg.deadNm = p.get(ADMIT_DEAD); a.cfg.lpfHz = p.get(ADMIT_LPF); a.cfg.kp = p.get(ADMIT_KP);
  a.cfg.kd = p.get(ADMIT_KD); a.cfg.rangeDeg = p.get(ADMIT_RANGE); a.cfg.maxErrDeg = p.get(ADMIT_MAXERR);
  a.cfg.comp = p.get(ADMIT_COMP) != 0; a.cfg.vmaxRpm = p.get(ADMIT_VMAX_RPM);
}
} // namespace params
