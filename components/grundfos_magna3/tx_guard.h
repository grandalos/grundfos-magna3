#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include "protocol.h"
#include "control_mode.h"
#include "operating_mode.h"
#include "telemetry.h"

namespace esphome::grundfos_magna3::protocol {
constexpr bool is_known_command(uint8_t command) {
  for (const auto &mode : CONTROL_MODES)
    if (mode.command == command) return true;
  for (const auto &mode : OPERATING_MODES)
    if (mode.command == command) return true;
  return false;
}
// The only frames this component sends: one APDU to the pump at 0xE7 with a valid CRC, and of it
// a GET or INFO of any class except 3 (commands), a SET of 0xCA with RAW <= 10000, or a class-3 command
// listed in CONTROL_MODES / OPERATING_MODES. send_() checks every complete frame before it is written.
constexpr bool tx_allowed(const uint8_t *f, size_t n) {
  if (n < 9 || f[0] != 0x27 || f[1] != n - 4 || f[2] != 0xE7 || f[3] != 0xF8) return false;
  if (crc(f + 1, n - 3) != ((uint16_t(f[n - 2]) << 8) | f[n - 1])) return false;
  const uint8_t data_class = f[4], os = f[5] >> 6, length = f[5] & 0x3F;
  if (length != n - 8) return false;
  if (os == 0 || os == 3) return data_class != 0x03;
  if (os != 2) return false;
  if (data_class == 0x0C) return length == 3 && f[6] == 0xCA && ((f[7] << 8) | f[8]) <= 10000;
  if (data_class == 0x03) return length == 1 && is_known_command(f[6]);
  return false;
}
template<size_t N> constexpr bool tx_allowed(const std::array<uint8_t, N> &frame) {
  return tx_allowed(frame.data(), N);
}

// Compile-time proof: the frame builders produce exactly these bytes, and the guard passes them;
// malformed, foreign and unknown frames are refused. CRCs computed independently (CRC-16/GENIBUS).
namespace tx_guard_proof {
template<size_t N> constexpr bool equals(const std::array<uint8_t, N> &a, const uint8_t (&b)[N]) {
  for (size_t i = 0; i < N; i++)
    if (a[i] != b[i]) return false;
  return true;
}
template<size_t N> constexpr bool allowed(const uint8_t (&f)[N]) { return tx_allowed(f, N); }
constexpr bool all_modes_allowed() {
  for (const auto &mode : CONTROL_MODES)
    if (!tx_allowed(mode_command(mode))) return false;
  for (const auto &mode : OPERATING_MODES)
    if (!tx_allowed(mode_command(mode))) return false;
  return true;
}
constexpr uint8_t GET_CA[] = {0x27, 0x05, 0xE7, 0xF8, 0x0C, 0x01, 0xCA, 0xCA, 0xEE};
constexpr uint8_t SET_6246[] = {0x27, 0x07, 0xE7, 0xF8, 0x0C, 0x83, 0xCA, 0x18, 0x66, 0x3E, 0xC3};
constexpr uint8_t SET_10000[] = {0x27, 0x07, 0xE7, 0xF8, 0x0C, 0x83, 0xCA, 0x27, 0x10, 0x35, 0x39};
constexpr uint8_t SET_10001[] = {0x27, 0x07, 0xE7, 0xF8, 0x0C, 0x83, 0xCA, 0x27, 0x11, 0x25, 0x18};
constexpr uint8_t CMD_CP[] = {0x27, 0x05, 0xE7, 0xF8, 0x03, 0x81, 0x18, 0x16, 0x78};
constexpr uint8_t CMD_STOP[] = {0x27, 0x05, 0xE7, 0xF8, 0x03, 0x81, 0x05, 0xD5, 0xE4};
constexpr uint8_t CMD_UNKNOWN[] = {0x27, 0x05, 0xE7, 0xF8, 0x03, 0x81, 0x07, 0xF5, 0xA6};
constexpr uint8_t GET_CLASS3[] = {0x27, 0x05, 0xE7, 0xF8, 0x03, 0x01, 0x18, 0x0D, 0xE0};
constexpr uint8_t GET_CA_OTHER_PUMP[] = {0x27, 0x05, 0x20, 0xF8, 0x0C, 0x01, 0xCA, 0x9E, 0x82};
constexpr uint8_t GET_CA_BAD_CRC[] = {0x27, 0x05, 0xE7, 0xF8, 0x0C, 0x01, 0xCA, 0xCA, 0xEF};
constexpr uint8_t TWO_APDUS[] = {0x27, 0x08, 0xE7, 0xF8, 0x03, 0x81, 0x18, 0x0C, 0x01, 0xCA, 0x23, 0x35};
constexpr uint8_t OS1_GET_CA[] = {0x27, 0x05, 0xE7, 0xF8, 0x0C, 0x41, 0xCA, 0xC7, 0x22};
constexpr uint8_t OS1_CP[] = {0x27, 0x05, 0xE7, 0xF8, 0x03, 0x41, 0x18, 0x00, 0x2C};
constexpr uint8_t OS1_SET_CA[] = {0x27, 0x07, 0xE7, 0xF8, 0x0C, 0x43, 0xCA, 0x18, 0x66, 0x8D, 0x67};
constexpr uint8_t SET_C9[] = {0x27, 0x07, 0xE7, 0xF8, 0x0C, 0x83, 0xC9, 0x18, 0x66, 0x67, 0x93};
constexpr uint8_t SET_CLASS2_70[] = {0x27, 0x07, 0xE7, 0xF8, 0x02, 0x83, 0x70, 0x00, 0x01, 0x5E, 0xCE};

static_assert(equals(get(), GET_CA) && tx_allowed(get()), "GET 0xCA");
static_assert(equals(set(6246), SET_6246) && tx_allowed(set(6246)), "SET 0xCA RAW 6246");
static_assert(equals(set(10000), SET_10000) && tx_allowed(set(0)) && tx_allowed(set(10000)), "SET 0xCA RAW 0..10000");
static_assert(equals(mode_command(CONTROL_MODES[0]), CMD_CP), "Constant Pressure command bytes");
static_assert(equals(mode_command(OPERATING_MODES[1]), CMD_STOP), "Stop command bytes");
static_assert(all_modes_allowed(), "every control and operating mode command");
static_assert(tx_allowed(telemetry_get()), "class 0x02 telemetry request");
static_assert(!allowed(SET_10001) && !tx_allowed(set(10001)) && !tx_allowed(set(0xFFFF)), "SET above 10000 refused");
static_assert(!allowed(CMD_UNKNOWN), "a class-3 command outside the tables refused");
static_assert(!allowed(GET_CLASS3), "a class-3 GET refused");
static_assert(!allowed(GET_CA_OTHER_PUMP), "another pump address refused");
static_assert(!allowed(GET_CA_BAD_CRC), "a broken CRC refused");
static_assert(!allowed(TWO_APDUS), "two APDUs in one frame refused");
static_assert(!allowed(OS1_GET_CA) && !allowed(OS1_CP) && !allowed(OS1_SET_CA), "OS 1 refused");
static_assert(!allowed(SET_C9), "a SET of an item other than 0xCA refused");
static_assert(!allowed(SET_CLASS2_70), "a SET of class 2 (control mode readback item) refused");
static_assert(!tx_allowed(GET_CA, 8) && !tx_allowed(GET_CA, 0), "a truncated frame refused");
}  // namespace tx_guard_proof
}  // namespace esphome::grundfos_magna3::protocol
