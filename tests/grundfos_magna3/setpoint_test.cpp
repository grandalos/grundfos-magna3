#include "../../components/grundfos_magna3/setpoint.h"
#include <cassert>
#include <cmath>
#include <limits>
using namespace esphome::grundfos_magna3::protocol;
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
}
