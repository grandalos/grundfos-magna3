#pragma once
#include "protocol.h"

namespace esphome::grundfos_magna3::protocol {
// The pump reports the setpoint range of its active control mode as two class 0x0B items with
// extended scaling (INFO unit + zero). MAGNA3 32-100: ID 0x2F = minimum, 0x2E = maximum, unit 1 kPa
// (CP 10..93 kPa, PP 19..93 kPa). Read only for the pressure modes, where this was measured.
struct RangeIds { uint8_t data_class, min_id, max_id; };
inline constexpr RangeIds DEFAULT_RANGE_IDS{0x0B, 0x2F, 0x2E};

inline std::array<uint8_t, 10> range_request(const RangeIds &ids, bool info) {
  std::array<uint8_t, 10> frame{0x27, 0x06, 0xE7, 0xF8, ids.data_class, uint8_t(info ? 0xC2 : 0x02),
                                ids.min_id, ids.max_id, 0, 0};
  checksum(frame);
  return frame;
}
// Metres per unit step for the GENI head and pressure units; 0 for any other unit.
inline float metres_per_unit(uint8_t unit) {
  switch (unit & 0x7F) {
    case 24: return 0.1f;          // 0.1 m
    case 25: return 1.0f;          // 1 m
    case 26: return 10.0f;         // 10 m
    case 29: return 10.19716f;     // 1 bar
    case 51: return 0.01019716f;   // 0.001 bar
    case 61: return 0.1019716f;    // 1 kPa
    default: return 0.0f;
  }
}
struct RangeScale { float metres; int32_t zero; };
inline bool reply_header(const uint8_t *f, size_t n, uint8_t data_class, size_t data_len) {
  return n == data_len + 8 && f[0] == 0x24 && f[1] == n - 4 && f[2] == 0xF8 && f[3] == 0xE7 &&
         f[4] == data_class && f[5] == data_len && crc(f + 1, n - 3) == ((uint16_t(f[n - 2]) << 8) | f[n - 1]);
}
// INFO reply: two extended-precision heads (0x83, unit, zero hi, zero lo) in a head or pressure unit.
inline bool read_range_info(const uint8_t *f, size_t n, uint8_t data_class, RangeScale (&scale)[2]) {
  if (!reply_header(f, n, data_class, 8)) return false;
  for (size_t i = 0; i < 2; i++) {
    const uint8_t *d = f + 6 + 4 * i;
    if ((d[0] & 0xC3) != 0x83) return false;  // scaled, extended precision (SIF 3)
    scale[i].metres = metres_per_unit(d[1]);
    if (scale[i].metres == 0.0f) return false;
    const int32_t zero = (int32_t(d[2]) << 8) | d[3];
    scale[i].zero = (d[1] & 0x80) ? -zero : zero;
  }
  return true;
}
// GET reply: two 16-bit values. A range is accepted only if it is a plausible head range in metres.
inline bool read_range_values(const uint8_t *f, size_t n, uint8_t data_class, const RangeScale (&scale)[2],
                              float &min_value, float &max_value) {
  if (!reply_header(f, n, data_class, 4)) return false;
  const uint16_t low = (uint16_t(f[6]) << 8) | f[7], high = (uint16_t(f[8]) << 8) | f[9];
  if (low == 0xFFFF || high == 0xFFFF) return false;
  min_value = (scale[0].zero + low) * scale[0].metres;
  max_value = (scale[1].zero + high) * scale[1].metres;
  return min_value >= 0.0f && max_value > min_value + 0.5f && max_value <= 30.0f;
}
// GENI ACK other than 0 (unknown class, unknown ID, illegal operation) for this class.
inline bool range_rejected(const uint8_t *f, size_t n, uint8_t data_class) {
  return n >= 8 && f[0] == 0x24 && f[1] == n - 4 && f[2] == 0xF8 && f[3] == 0xE7 && f[4] == data_class &&
         (f[5] >> 6) != 0;
}
}  // namespace esphome::grundfos_magna3::protocol
