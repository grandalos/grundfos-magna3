#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace esphome::grundfos_magna3::protocol {
struct SetpointModeConfig {
  bool writable;
  float min_value, max_value, step;
  const char *unit;
  bool percent;
};
struct SetpointRange { float min_value, max_value; };
// Setpoint ranges of one pump model, as its own setpoint screen shows them. 0xCA RAW 0..10000 spans
// min..max of the active control mode (Constant Curve: RAW / 100 %). The defaults are the MAGNA3 25-80 180.
struct ModelRanges {
  SetpointRange constant_pressure{1.02f, 7.45f}, proportional_pressure{1.94f, 7.45f}, constant_curve{35, 100},
      constant_temperature{-10, 130}, constant_flow{1.2f, 10.5f}, differential_temperature{0, 140};
  bool set(uint8_t mode, float min_value, float max_value) {
    SetpointRange *range;
    switch (mode) {
      case 0x00: range = &constant_pressure; break;
      case 0x01: range = &proportional_pressure; break;
      case 0x02: range = &constant_curve; break;
      case 0x06: range = &constant_temperature; break;
      case 0x08: range = &constant_flow; break;
      case 0x0C: range = &differential_temperature; break;
      default: return false;
    }
    *range = {min_value, max_value};
    return true;
  }
};
inline SetpointModeConfig setpoint_config(uint8_t mode, const ModelRanges &r = {}) {
  switch (mode) {
    case 0x00: return {true, r.constant_pressure.min_value, r.constant_pressure.max_value, 0.01f, "m", false};
    case 0x01: return {true, r.proportional_pressure.min_value, r.proportional_pressure.max_value, 0.01f, "m", false};
    case 0x02: return {true, r.constant_curve.min_value, r.constant_curve.max_value, 1, "%", true};
    case 0x06: return {true, r.constant_temperature.min_value, r.constant_temperature.max_value, 1, "°C", false};
    case 0x08: return {true, r.constant_flow.min_value, r.constant_flow.max_value, 0.1f, "m³/h", false};
    case 0x0C: return {true, r.differential_temperature.min_value, r.differential_temperature.max_value, 1, "°C", false};
    default: return {false, 0, 0, 0, "", false};
  }
}
inline float raw_to_range(uint16_t raw, float min, float max) {
  return min + (raw / 10000.0f) * (max - min);
}
// Caller rejects non-finite values before conversion.
inline uint16_t range_to_raw(float value, float min, float max) {
  value = std::clamp(value, min, max);
  return static_cast<uint16_t>(std::clamp(std::lround((value - min) / (max - min) * 10000.0f), 0L, 10000L));
}
inline bool setpoint_from_raw(uint8_t mode, uint16_t raw, float &value, const ModelRanges &ranges = {}) {
  const auto cfg = setpoint_config(mode, ranges);
  if (!cfg.writable || raw > 10000) return false;
  value = cfg.percent ? raw / 100.0f : raw_to_range(raw, cfg.min_value, cfg.max_value);
  return true;
}
inline bool setpoint_to_raw(uint8_t mode, float value, uint16_t &raw, const ModelRanges &ranges = {}) {
  const auto cfg = setpoint_config(mode, ranges);
  if (!cfg.writable || !std::isfinite(value)) return false;
  value = std::clamp(value, cfg.min_value, cfg.max_value);
  raw = cfg.percent ? static_cast<uint16_t>(std::lround(value * 100.0f))
                    : range_to_raw(value, cfg.min_value, cfg.max_value);
  return true;
}
// A reply is usable only for a GET issued after the latest observed mode change.
struct SetpointContext {
  uint8_t mode{0xFF}, requested_mode{0xFF};
  bool fresh{false}, needs_read{true};
  void observe(uint8_t value) {
    if (mode != value) { mode = value; fresh = false; needs_read = true; }
  }
  void invalidate() { mode = requested_mode = 0xFF; fresh = false; needs_read = true; }
  void begin_read() { requested_mode = mode; needs_read = false; }
  bool accept() {
    fresh = requested_mode == mode && setpoint_config(mode).writable;
    return fresh;
  }
};
}  // namespace esphome::grundfos_magna3::protocol
