#pragma once
#include <cmath>

// Feedforward models fitted on the X25S-UZ50 bench (rotor side, amperes).
// Friction: (c + b*|rpm|/1000) shaped by tanh(rpm/v0) so it never chatters at rest.
// Cogging: rotor-angle-locked harmonics 9/10/19 per revolution of the absolute
// single-turn angle; predicted ahead by feedback latency and faded out at speed,
// where the drive's own loop cannot follow it anyway.
namespace vaxor {
struct CompParams {
  double fricC = 0.11, fricB = 0.126, fricGain = 0.75, fricV0 = 20;
  double cogGain = 1.0;
  double cogA[3] = {0.1778, 0.0545, 0.0149};
  double cogPhDeg[3] = {163.6, -85.5, -11.0};
  double fadeRpm = 150, latencyMs = 8;
};
constexpr int COG_ORDERS[3] = {9, 10, 19};
constexpr double PI_D = 3.14159265358979323846;

// Current needed to overcome friction at `rpm`; gain < 1 avoids over-compensation.
inline double frictionAmps(const CompParams &p, double rpm, double gain) {
  if (p.fricV0 <= 0) return 0;
  return gain * (p.fricC + p.fricB * std::abs(rpm) / 1000.0) * std::tanh(rpm / p.fricV0);
}
// Current the rotor needs against cogging at absolute rotor angle `rotorDeg`.
inline double coggingAmps(const CompParams &p, double rotorDeg, double rpm) {
  const double fade = p.fadeRpm > 0 ? 1.0 - std::abs(rpm) / p.fadeRpm : 0.0;
  if (fade <= 0) return 0;
  const double ahead = rotorDeg + rpm * 0.006 * p.latencyMs; // rpm -> deg/ms = 360/60000
  const double th = ahead * PI_D / 180.0;
  double i = 0;
  for (int k = 0; k < 3; ++k) i += p.cogA[k] * std::cos(COG_ORDERS[k] * th - p.cogPhDeg[k] * PI_D / 180.0);
  return p.cogGain * fade * i;
}
// Saturate to +/-cap and report whether it clipped.
inline double clampAbs(double x, double cap, bool &clipped) {
  if (x > cap) { clipped = true; return cap; }
  if (x < -cap) { clipped = true; return -cap; }
  return x;
}
} // namespace vaxor
