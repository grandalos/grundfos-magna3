#include "../../components/grundfos_magna3/setpoint.h"
#include "../../components/grundfos_magna3/pump_range.h"
#include <vector>
#include <cassert>
#include <cmath>
#include <limits>
using namespace esphome::grundfos_magna3::protocol;
static std::vector<uint8_t> frame(std::vector<uint8_t> body) {
  body.insert(body.begin(), {0x24, uint8_t(body.size() + 2), 0xF8, 0xE7});
  body.push_back(0);
  body.push_back(0);
  const auto value = crc(body.data() + 1, body.size() - 3);
  body[body.size() - 2] = value >> 8;
  body[body.size() - 1] = value;
  return body;
}
static bool near(float a, float b, float tolerance) { return std::fabs(a - b) <= tolerance; }

int main() {
  for (uint8_t mode : {0x00, 0x01, 0x06, 0x08, 0x0C}) {
    auto cfg = setpoint_config(mode);
    float value;
    uint16_t raw;
    assert(setpoint_from_raw(mode, 0, value) && std::fabs(value - cfg.min_value) < 0.0001f);
    assert(setpoint_from_raw(mode, 10000, value) && std::fabs(value - cfg.max_value) < 0.0001f);
    assert(setpoint_to_raw(mode, cfg.min_value - 100, raw) && raw == 0);
    assert(setpoint_to_raw(mode, cfg.max_value + 100, raw) && raw == 10000);
    for (int i = 0; i <= 10000; ++i) {
      assert(setpoint_from_raw(mode, i, value));
      assert(setpoint_to_raw(mode, value, raw) && raw == i);
    }
    assert(!setpoint_to_raw(mode, NAN, raw));
    assert(!setpoint_to_raw(mode, INFINITY, raw));
    assert(!setpoint_from_raw(mode, 10001, value));
  }
  float value; uint16_t raw;
  assert(setpoint_from_raw(2, 3460, value) && std::fabs(value - 34.6f) < 0.001f);
  assert(setpoint_to_raw(2, 35, raw) && raw == 3500);
  assert(setpoint_to_raw(2, 50, raw) && raw == 5000);
  assert(setpoint_to_raw(2, 0, raw) && raw == 3500);
  assert(setpoint_to_raw(2, 101, raw) && raw == 10000);
  assert(setpoint_from_raw(6, 5000, value) && value == 60);
  assert(setpoint_from_raw(12, 5000, value) && value == 70);
  for (int i = 0; i < 256; ++i) {
    if (setpoint_config(i).writable) continue;
    assert(!setpoint_to_raw(i, 4, raw));
    assert(!setpoint_from_raw(i, 5000, value));
  }
  // Per-model ranges. MAGNA3 32-100 180 setpoint screens: CP 1.02..9.49 m, PP 1.94..9.49 m, CC 31..100 %,
  // CT -10..130 C, CF 1.3..11.6 m3/h.
  ModelRanges r32;
  assert(r32.set(0x00, 1.02f, 9.49f) && r32.set(0x01, 1.94f, 9.49f) && r32.set(0x02, 31, 100) &&
         r32.set(0x06, -10, 130) && r32.set(0x08, 1.3f, 11.6f));
  assert(!r32.set(0x05, 0, 1) && !r32.set(0x0A, 0, 1));  // AUTOADAPT, FLOWADAPT: no setpoint
  for (uint8_t mode : {0x00, 0x01}) {
    auto cfg = setpoint_config(mode, r32);
    assert(cfg.max_value == 9.49f && cfg.min_value == (mode == 0 ? 1.02f : 1.94f));
    for (int i = 0; i <= 10000; ++i) {
      assert(setpoint_from_raw(mode, i, value, r32));
      assert(setpoint_to_raw(mode, value, raw, r32) && raw == i);
    }
  }
  // The pump display showed PP 6.65 m and, in CP, 6.31 m for the same RAW 6246.
  assert(setpoint_from_raw(1, 6246, value, r32) && std::fabs(value - 6.656f) < 0.001f);
  assert(setpoint_from_raw(0, 6246, value, r32) && std::fabs(value - 6.310f) < 0.001f);
  assert(setpoint_to_raw(0, 6.31f, raw, r32) && raw == 6246);
  // Live writes on the 32-100: CP 5.60 m reads back 5.5997 m; a switch to PP keeps the RAW (6.022 m);
  // PP 5.00 m reads back 5.000015 m. CP RAW 0x14AC was read after setting 5.50 m on the pump panel.
  assert(setpoint_to_raw(0, 5.60f, raw, r32) && raw == 5407);
  assert(setpoint_from_raw(0, 5407, value, r32) && std::fabs(value - 5.5997f) < 0.0001f);
  assert(setpoint_from_raw(1, 5407, value, r32) && std::fabs(value - 6.0223f) < 0.0001f);
  assert(setpoint_to_raw(1, 5.00f, raw, r32) && raw == 4053);
  assert(setpoint_from_raw(1, 4053, value, r32) && std::fabs(value - 5.000015f) < 0.0001f);
  assert(setpoint_from_raw(0, 0x14AC, value, r32) && std::fabs(value - 5.502f) < 0.001f);
  // Constant Curve stays RAW / 100 whatever the range; Constant Flow spans the 32-100 range.
  assert(setpoint_config(0x02, r32).min_value == 31 && setpoint_to_raw(0x02, 31, raw, r32) && raw == 3100);
  assert(setpoint_from_raw(0x08, 0, value, r32) && std::fabs(value - 1.3f) < 0.0001f);
  assert(setpoint_from_raw(0x08, 10000, value, r32) && std::fabs(value - 11.6f) < 0.0001f);
  // A range set for one mode leaves the others alone; the defaults stay the 25-80 values.
  ModelRanges flow;
  assert(flow.set(0x08, 2.0f, 20.0f) && setpoint_config(0x08, flow).max_value == 20.0f);
  assert(setpoint_config(0x00, flow).max_value == 7.45f && setpoint_config(0x02, flow).min_value == 35);
  assert(setpoint_from_raw(0x08, 5000, value, flow) && std::fabs(value - 11.0f) < 0.0001f);
  SetpointContext context;
  context.begin_read(); assert(!context.accept());
  context.observe(0); context.begin_read(); assert(context.accept());
  context.observe(6); assert(!context.fresh && context.needs_read);
  assert(!context.accept()); // Old CP reply cannot be interpreted as temperature.
  context.begin_read(); assert(context.accept());
  context.invalidate(); assert(!context.fresh && !context.accept());
  context.observe(5); context.begin_read(); assert(!context.accept());
  // Setpoint range reported by the pump (class 0x0B, MAGNA3 32-100 frames).
  {
    // Requests: INFO and GET of class 0x0B IDs 0x2F (min), 0x2E (max).
    const auto info = range_request(DEFAULT_RANGE_IDS, true), get = range_request(DEFAULT_RANGE_IDS, false);
    assert(info[0] == 0x27 && info[1] == 6 && info[4] == 0x0B && info[5] == 0xC2 && info[6] == 0x2F && info[7] == 0x2E);
    assert(get[5] == 0x02 && crc(get.data() + 1, get.size() - 3) == ((uint16_t(get[8]) << 8) | get[9]));

    // MAGNA3 32-100 INFO: both items 83 3D 00 00 = extended precision, 1 kPa, zero 0.
    RangeScale scale[2];
    auto f = frame({0x0B, 0x08, 0x83, 0x3D, 0, 0, 0x83, 0x3D, 0, 0});
    assert(read_range_info(f.data(), f.size(), 0x0B, scale));
    assert(near(scale[0].metres, 0.10197f, 1e-5f) && scale[0].zero == 0 && scale[1].zero == 0);

    // Constant Pressure 10..93 kPa and Proportional Pressure 19..93 kPa; the pump screens show 1.02/1.94..9.49 m.
    float lo, hi;
    f = frame({0x0B, 0x04, 0x00, 0x0A, 0x00, 0x5D});
    assert(read_range_values(f.data(), f.size(), 0x0B, scale, lo, hi));
    assert(near(lo, 1.02f, 0.005f) && near(hi, 9.49f, 0.01f));
    f = frame({0x0B, 0x04, 0x00, 0x13, 0x00, 0x5D});
    assert(read_range_values(f.data(), f.size(), 0x0B, scale, lo, hi));
    assert(near(lo, 1.94f, 0.005f) && near(hi, 9.49f, 0.01f));
    // The pump range converts 0xCA as the screen table does: RAW 6246 in CP -> 6.31 m on the pump display.
    float value;
    ModelRanges ranges;
    ranges.set(0x00, 10 * 0.1019716f, 93 * 0.1019716f);
    assert(setpoint_from_raw(0x00, 6246, value, ranges) && near(value, 6.31f, 0.005f));
    for (uint16_t raw = 0; raw <= 10000; raw += 50) {
      float table_value, pump_value;
      ModelRanges table;
      table.set(0x00, 1.02f, 9.49f);
      setpoint_from_raw(0x00, raw, table_value, table);
      setpoint_from_raw(0x00, raw, pump_value, ranges);
      assert(near(table_value, pump_value, 0.01f));
    }

    // Rejected: no data (FFFF), inverted or implausible range, wrong unit, wrong class, bad CRC, short INFO.
    f = frame({0x0B, 0x04, 0xFF, 0xFF, 0x00, 0x5D});
    assert(!read_range_values(f.data(), f.size(), 0x0B, scale, lo, hi));
    f = frame({0x0B, 0x04, 0x00, 0x5D, 0x00, 0x0A});
    assert(!read_range_values(f.data(), f.size(), 0x0B, scale, lo, hi));
    f = frame({0x0B, 0x04, 0x00, 0x0A, 0x01, 0x5D});  // 349 kPa = 35.6 m
    assert(!read_range_values(f.data(), f.size(), 0x0B, scale, lo, hi));
    f = frame({0x0B, 0x08, 0x83, 0x6B, 0, 0, 0x83, 0x3D, 0, 0});  // unit 107 is not a head unit
    assert(!read_range_info(f.data(), f.size(), 0x0B, scale));
    f = frame({0x0B, 0x08, 0x82, 0x19, 0, 0x14, 0x83, 0x3D, 0, 0});  // SIF 2 is not extended precision
    assert(!read_range_info(f.data(), f.size(), 0x0B, scale));
    f = frame({0x0B, 0x02, 0x80, 0x80});
    assert(!read_range_info(f.data(), f.size(), 0x0B, scale));
    f = frame({0x0C, 0x04, 0x00, 0x0A, 0x00, 0x5D});
    assert(!read_range_values(f.data(), f.size(), 0x0B, scale, lo, hi));
    f = frame({0x0B, 0x04, 0x00, 0x0A, 0x00, 0x5D});
    f.back() ^= 1;
    assert(!read_range_values(f.data(), f.size(), 0x0B, scale, lo, hi));

    // ACK 2 (unknown data item) and ACK 3 (illegal operation) are refusals; ACK 0 is not.
    f = frame({0x0B, 0x80});
    assert(range_rejected(f.data(), f.size(), 0x0B));
    f = frame({0x0B, 0xC0});
    assert(range_rejected(f.data(), f.size(), 0x0B));
    f = frame({0x0B, 0x04, 0x00, 0x0A, 0x00, 0x5D});
    assert(!range_rejected(f.data(), f.size(), 0x0B));
    // Units: metres and bar scale to metres of water.
    assert(metres_per_unit(25) == 1.0f && near(metres_per_unit(51) * 1000, 10.197f, 0.001f) && metres_per_unit(30) == 0.0f);
  }
}
