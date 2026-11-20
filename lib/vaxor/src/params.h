#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

// Runtime parameter store: a fixed table of named doubles with per-entry
// [min, max] (max doubles as the compile-time hard cap) and a CRC-protected
// blob format for NVS. Pure standard library so it is host-testable.
namespace vaxor {
struct ParamDef {
  const char *name;
  const char *unit;
  double min, max, def;
  bool integer;
};

inline uint32_t crc32(const uint8_t *data, size_t len, uint32_t crc = 0xFFFFFFFFu) {
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return crc;
}

// Cross-parameter rule: returns nullptr if `v` is consistent, else a short reason.
using ParamRule = const char *(*)(const double *v);

template <size_t N> class ParamSet {
public:
  static constexpr uint32_t MAGIC = 0x50533258u; // "X2SP"
  static constexpr size_t HEADER = 12;           // magic, version, count
  static constexpr size_t BLOB_SIZE = HEADER + N * sizeof(double) + 4;

  ParamSet(const ParamDef (&defs)[N], uint32_t version, ParamRule rule)
      : defs_(defs), version_(version), rule_(rule) { resetDefaults(); }

  static constexpr size_t size() { return N; }
  const ParamDef &def(size_t i) const { return defs_[i]; }
  double get(size_t i) const { return v_[i]; }
  const double *values() const { return v_; }
  int find(const char *name) const {
    for (size_t i = 0; i < N; ++i) if (std::strcmp(defs_[i].name, name) == 0) return int(i);
    return -1;
  }
  void resetDefaults() { for (size_t i = 0; i < N; ++i) v_[i] = defs_[i].def; }

  // Range/type check of one value; does not apply cross rules.
  bool inRange(size_t i, double x) const {
    const ParamDef &d = defs_[i];
    if (!std::isfinite(x) || x < d.min || x > d.max) return false;
    return !d.integer || std::floor(x) == x;
  }
  // Applies only if the value is in range AND the whole set stays consistent.
  const char *set(size_t i, double x) {
    if (i >= N) return "unknown parameter";
    if (!inRange(i, x)) return "out of range";
    double candidate[N];
    std::memcpy(candidate, v_, sizeof(v_));
    candidate[i] = x;
    if (const char *why = rule_ ? rule_(candidate) : nullptr) return why;
    v_[i] = x;
    return nullptr;
  }
  // Every value finite, in range and consistent.
  const char *validate(const double *v) const {
    for (size_t i = 0; i < N; ++i) if (!inRange(i, v[i])) return defs_[i].name;
    return rule_ ? rule_(v) : nullptr;
  }

  size_t serialize(uint8_t *out, size_t cap) const {
    if (cap < BLOB_SIZE) return 0;
    put32(out, MAGIC); put32(out + 4, version_); put32(out + 8, uint32_t(N));
    std::memcpy(out + HEADER, v_, N * sizeof(double));
    put32(out + HEADER + N * sizeof(double), crc32(out, HEADER + N * sizeof(double)));
    return BLOB_SIZE;
  }
  // Loads only a complete, matching, CRC-valid and fully valid blob; else unchanged.
  const char *deserialize(const uint8_t *in, size_t len) {
    if (len != BLOB_SIZE) return "blob size";
    if (get32(in) != MAGIC || get32(in + 4) != version_ || get32(in + 8) != N) return "blob header";
    if (get32(in + HEADER + N * sizeof(double)) != crc32(in, HEADER + N * sizeof(double))) return "blob crc";
    double candidate[N];
    std::memcpy(candidate, in + HEADER, sizeof(candidate));
    if (const char *why = validate(candidate)) return why;
    std::memcpy(v_, candidate, sizeof(v_));
    return nullptr;
  }

private:
  static void put32(uint8_t *p, uint32_t x) { for (int i = 0; i < 4; ++i) p[i] = uint8_t(x >> (8 * i)); }
  static uint32_t get32(const uint8_t *p) {
    return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
  }
  const ParamDef (&defs_)[N];
  uint32_t version_;
  ParamRule rule_;
  double v_[N];
};
} // namespace vaxor
