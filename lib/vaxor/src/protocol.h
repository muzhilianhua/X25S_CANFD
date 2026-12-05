#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

// VAXOR 25-30mm manual V20260204 and 16-20mm driver manual. Not the common 8-byte
// MIT protocol. Both families share every payload layout; they differ in addressing
// (25-30mm derives IDs from the node, 16-20mm uses fixed IDs, one motor per bus) and
// in the status Data19 value (25-30mm motor type 2, 16-20mm documented as 0x00).
namespace vaxor {
enum class Family : uint8_t { Vaxor2530, Vaxor1620 };
#ifdef VAXOR_FAMILY_1620
constexpr Family FAMILY = Family::Vaxor1620;
#else
constexpr Family FAMILY = Family::Vaxor2530;
#endif
inline const char *familyName(Family f) { return f == Family::Vaxor1620 ? "16-20mm" : "25-30mm"; }
inline uint8_t expectedMotorType(Family f = FAMILY) { return f == Family::Vaxor1620 ? 0 : 2; }
enum class Mode : uint8_t { Mit = 0, Speed = 1, Position = 2 };
inline bool validMode(Mode m) { return static_cast<uint8_t>(m) <= 2; }
inline bool validNode(uint8_t n) { return n >= 1 && n <= 60; }
constexpr double COUNTS_PER_TURN = 2097152.0;
constexpr int64_t MAX_POSITION = 0x7CFFFFFF;

struct Frame {
  uint16_t id = 0;
  uint8_t len = 0;
  uint8_t data[20]{};
};
inline uint16_t commandId(uint8_t n, Family fam = FAMILY) { return fam == Family::Vaxor1620 ? 0x702 : 0x501 + 4 * n; }
inline uint16_t controlId(uint8_t n, Family fam = FAMILY) { return fam == Family::Vaxor1620 ? 0x701 : 0x502 + 4 * n; }
inline uint16_t replyId(uint8_t n, Family fam = FAMILY) { return fam == Family::Vaxor1620 ? 0x500 : 0x701 + 4 * n; }
inline uint16_t statusId(uint8_t n, Family fam = FAMILY) { return fam == Family::Vaxor1620 ? 0x501 : 0x702 + 4 * n; }
inline void put16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
inline void put32(uint8_t *p, uint32_t v) {
  for (unsigned i = 0; i < 4; ++i) p[i] = v >> (8 * i);
}
inline uint16_t get16(const uint8_t *p) { return uint16_t(p[0]) | uint16_t(p[1]) << 8; }
inline uint32_t get32(const uint8_t *p) {
  return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
inline double protocolDegrees(int64_t counts) { return counts * 360.0 / COUNTS_PER_TURN; }
inline bool countsFromDegrees(double deg, int32_t &out) {
  if (!std::isfinite(deg)) return false;
  const double c = deg * COUNTS_PER_TURN / 360.0;
  if (std::abs(c) > MAX_POSITION) return false;
  out = static_cast<int32_t>(std::llround(c));
  return true;
}
struct Target {
  int32_t position = 0;
  double rpm = 0;
  double kp = 0;
  double kd = 0;
  double current = 0; // Feedforward current A, not torque Nm.
};
inline bool encodeTarget(uint8_t n, const Target &t, Frame &f, Family fam = FAMILY) {
  if (!validNode(n) || std::abs(int64_t(t.position)) > MAX_POSITION ||
      !std::isfinite(t.rpm) || std::abs(t.rpm) > 3000 ||
      !std::isfinite(t.kp) || t.kp < 0 || t.kp > 0.65535 ||
      !std::isfinite(t.kd) || t.kd < 0 || t.kd > 655.35 ||
      !std::isfinite(t.current) || t.current < -88 ||
      t.current > 32767.0 * 11 / 4096) return false;
  f = Frame{}; f.id = commandId(n, fam); f.len = 12;
  put32(f.data, static_cast<uint32_t>(int64_t(t.position) + 0x80000000LL));
  put16(f.data + 4, static_cast<uint16_t>(std::llround(t.rpm * 10) + 32768));
  put16(f.data + 6, static_cast<uint16_t>(std::llround(t.kp * 100000)));
  put16(f.data + 8, static_cast<uint16_t>(std::llround(t.kd * 100)));
  put16(f.data + 10, static_cast<uint16_t>(std::llround(t.current * 4096 / 11) + 32768));
  return true;
}
inline bool encodeControl(uint8_t n, Mode mode, bool run, Frame &f, Family fam = FAMILY) {
  if (!validNode(n) || !validMode(mode)) return false;
  f = Frame{}; f.id = controlId(n, fam); f.len = 8;
  f.data[0] = run ? 1 : 0;
  f.data[1] = 0; // Never set zero or calibrate implicitly.
  f.data[2] = static_cast<uint8_t>(mode);
  return true;
}
struct Feedback {
  int32_t position = 0;
  double rpm = 0;
  double current = 0;
  bool isStatus = false;
  uint16_t voltageRaw = 0; // Manual Data10 formula contains Data1 typo; do not infer volts.
  uint32_t fault = 0;
  uint8_t state = 0;
  uint8_t calibration = 0;
  Mode mode = Mode::Mit;
  uint8_t motorType = 0;
};
inline bool decode(uint8_t n, const Frame &f, Feedback &out, Family fam = FAMILY) {
  if (!validNode(n)) return false;
  const bool status = f.id == statusId(n, fam) && f.len == 20;
  const bool reply = f.id == replyId(n, fam) && f.len == 12;
  // Data0-1 echo the command ID in both families (16-20mm: 0x02 0x07).
  if ((!status && !reply) || get16(f.data) != commandId(n, fam)) return false;
  Feedback v;
  v.position = static_cast<int32_t>(int64_t(get32(f.data + 2)) - 0x80000000LL);
  v.rpm = (int32_t(get16(f.data + 6)) - 32768) / 10.0;
  v.current = (int32_t(get16(f.data + 8)) - 32768) * 11.0 / 4096;
  if (std::abs(int64_t(v.position)) > MAX_POSITION || std::abs(v.rpm) > 3000) return false;
  v.isStatus = status;
  if (status) {
    v.voltageRaw = get16(f.data + 10);
    v.fault = get32(f.data + 12);
    v.state = f.data[16]; v.calibration = f.data[17];
    v.mode = static_cast<Mode>(f.data[18]); v.motorType = f.data[19];
    if (v.state > 5 || v.calibration > 3 || !validMode(v.mode)) return false;
  }
  out = v;
  return true;
}
} // namespace vaxor
