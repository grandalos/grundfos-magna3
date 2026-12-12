#include "../../components/grundfos_magna3/tx_guard.h"
#include <cassert>
using namespace esphome::grundfos_magna3;
int main() {
  // The static_asserts in tx_guard.h ran at compile time; the same checks at run time:
  assert(protocol::tx_allowed(protocol::get()));
  for (uint32_t raw = 0; raw <= 0xFFFF; raw++)
    assert(protocol::tx_allowed(protocol::set(raw)) == (raw <= 10000));
  for (const auto &mode : protocol::CONTROL_MODES) assert(protocol::tx_allowed(protocol::mode_command(mode)));
  for (const auto &mode : protocol::OPERATING_MODES) assert(protocol::tx_allowed(protocol::mode_command(mode)));
  for (unsigned command = 0; command < 256; command++) {
    std::array<uint8_t, 9> frame{0x27, 0x05, 0xE7, 0xF8, 0x03, 0x81, uint8_t(command), 0, 0};
    protocol::checksum(frame);
    assert(protocol::tx_allowed(frame) == protocol::is_known_command(uint8_t(command)));
  }
  // Any single flipped bit of an allowed frame is refused (CRC or header).
  auto frame = protocol::telemetry_get();
  assert(protocol::tx_allowed(frame));
  for (size_t i = 0; i < frame.size(); i++)
    for (uint8_t bit = 0; bit < 8; bit++) {
      auto corrupted = frame;
      corrupted[i] ^= uint8_t(1u << bit);
      assert(!protocol::tx_allowed(corrupted));
    }
  for (size_t n = 0; n < frame.size(); n++) assert(!protocol::tx_allowed(frame.data(), n));
}
