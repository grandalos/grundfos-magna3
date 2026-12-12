"""Host-test production transaction methods with BLE/scheduler/entity test doubles."""
from pathlib import Path
import re
import subprocess
import tempfile
root = Path(__file__).resolve().parents[2]
p = root / 'components/grundfos_magna3'
h = (p / 'grundfos_magna3.h').read_text()
h = re.sub(r'#include "esphome/[^\n]+\n', '', h).replace('#pragma once', '')
h = re.sub(r'  void (?:gap|gattc)_event_handler\([^;]+;', '', h)
cpp = (p / 'grundfos_magna3.cpp').read_text()
cpp = cpp[:cpp.index('void Magna3::gap_event_handler')] + '}\n'
cpp = re.sub(r'#include "(?:grundfos_magna3.h|esphome/[^\"]+)"\n', '', cpp)
a = cpp.index('bool Magna3::send_(')
b = cpp.index('void Magna3::update()', a)
cpp = cpp[:a] + '''bool Magna3::send_(uint8_t *data, size_t size) {
  if (!ready_) return false;
  sent.emplace_back(data, data + size); return true;
}
''' + cpp[b:]
stubs = r'''
#include <map>
#include <functional>
#include <vector>
#include <string>
#include <cstdint>
#include <cassert>
#include <cmath>
std::vector<std::vector<uint8_t>> sent;
template<class... T> void log_stub(T...) {}
#define ESP_LOGD log_stub
#define ESP_LOGI log_stub
#define ESP_LOGW log_stub
#define ESP_LOGCONFIG log_stub
#define LOG_UPDATE_INTERVAL log_stub
namespace esphome {
uint32_t millis() { return 0; }
std::string format_hex_pretty(const uint8_t *, size_t) { return ""; }
struct PollingComponent {
  virtual void update() {} virtual void loop() {} virtual void dump_config() {}
  std::map<std::string, std::function<void()>> timers;
  void set_timeout(const char *name, uint32_t, std::function<void()> f) { timers[name] = f; }
  void cancel_timeout(const char *name) { timers.erase(name); }
  void fire(const char *name) { auto f = timers.at(name); timers.erase(name); f(); }
  void status_set_warning() {} void status_clear_warning() {}
};
namespace number { struct Number { float state = NAN; int updates = 0;
  void publish_state(float v) { state = v; ++updates; }
  virtual void control(float) = 0;
}; }
namespace select { struct Select { void publish_state(const char *) {} virtual void control(const std::string &) = 0; }; }
namespace switch_ { struct Switch { void publish_state(bool) {} virtual void write_state(bool) = 0; }; }
namespace text_sensor { struct TextSensor { void publish_state(const char *) {} }; }
namespace sensor { struct Sensor { void publish_state(float) {} }; }
namespace esp32_ble_tracker { struct ESPBTUUID {}; }
namespace ble_client { struct BLEClientNode { void disconnect() {} BLEClientNode *parent() { return this; } }; }
}
'''
tests = r'''
using namespace esphome::grundfos_magna3;
struct Pump : Magna3 {
  using Magna3::process_mode_write_; using Magna3::process_setpoint_;
  using Magna3::publish_control_mode_; using Magna3::publish_operating_mode_;
  using Magna3::reset_;
  Pump(uint8_t mode = 0, uint8_t op = 0) {
    ready_ = true; setpoint_context_.observe(mode); setpoint_context_.begin_read(); setpoint_context_.accept();
    operating_mode_ = op; sent.clear();
  }
  void ack(uint8_t status = 0, bool valid = true) {
    std::array<uint8_t, 8> f{0x24,4,0xF8,0xE7,3,status,0,0}; protocol::checksum(f);
    if (!valid) f[7] ^= 1;
    receive_(f.data(), f.size());
  }
  void value(uint16_t raw) {
    std::array<uint8_t, 10> f{0x24,6,0xF8,0xE7,0x0C,2,uint8_t(raw>>8),uint8_t(raw),0,0};
    protocol::checksum(f); receive_(f.data(), f.size());
  }
  using Magna3::ranges_;
  void reply(std::vector<uint8_t> apdu) {
    apdu.insert(apdu.begin(), {0x24, uint8_t(apdu.size() + 2), 0xF8, 0xE7}); apdu.push_back(0); apdu.push_back(0);
    const auto c = protocol::crc(apdu.data() + 1, apdu.size() - 3);
    apdu[apdu.size() - 2] = c >> 8; apdu[apdu.size() - 1] = c & 255; receive_(apdu.data(), apdu.size());
  }
};
static const std::vector<uint8_t> RANGE_INFO{0x0B,8,0x83,0x3D,0,0,0x83,0x3D,0,0};
static std::vector<uint8_t> range_get(uint8_t lo, uint8_t hi) { return {0x0B,4,0,lo,0,hi}; }
static bool is_range(const std::vector<uint8_t> &f, uint8_t op) { return f.size()==10 && f[4]==0x0B && f[5]==op && f[6]==0x2F && f[7]==0x2E; }
static bool is_ca_get(const std::vector<uint8_t> &f) { return f.size()==9 && f[4]==0x0C && f[6]==0xCA; }
int main() {
  // No TX for stopped/unknown operating mode, inactive entity, automatic mode or NaN.
  for (uint8_t op : {1,255}) { Pump p(0,op); p.write_number_setpoint(0,5); assert(sent.empty()); }
  { Pump p; p.write_number_setpoint(8,5); p.write_number_setpoint(0,NAN); assert(sent.empty()); }
  for (uint8_t mode : {5,10}) { Pump p(mode); p.write_number_setpoint(mode,5); assert(sent.empty()); }
  // Six routes: direct SET in Normal, actual readback only to the matching number.
  for (uint8_t mode : {0,1,2,6,8,12}) {
    Pump p(mode); SetpointNumber numbers[13];
    for (uint8_t m : {0,1,2,6,8,12}) p.set_number(m, &numbers[m]);
    auto cfg = protocol::setpoint_config(mode);
    float value = (cfg.min_value + cfg.max_value) / 2;
    p.write_number_setpoint(mode,value); assert(sent.size()==1 && sent[0][4]==0x0C);
    uint16_t raw; assert(protocol::setpoint_to_raw(mode,value,raw));
    assert(sent[0][7]==(raw>>8) && sent[0][8]==(raw&255));
    assert(numbers[mode].updates==0);
    p.fire("readback"); p.value(raw);
    for (uint8_t m : {0,1,2,6,8,12}) assert(numbers[m].updates==(m==mode));
    assert(sent.size()==2); // SET + GET; publish cannot cause a new SET.
  }
  // Model ranges reach SET and readback: MAGNA3 32-100, CP 5.60 m -> RAW 5407 -> 5.5997 m.
  { Pump p; SetpointNumber cp; p.set_number(0, &cp);
    p.set_setpoint_range(0, 1.02f, 9.49f); p.set_setpoint_range(1, 1.94f, 9.49f);
    p.write_number_setpoint(0, 5.60f); assert(sent.size()==1 && sent[0][7]==0x15 && sent[0][8]==0x1F);
    p.fire("readback"); p.value(5407); assert(cp.updates==1 && std::fabs(cp.state - 5.5997f) < 0.0001f);
  }
  // Pump range: a pressure mode change reads INFO, then GET of class 0x0B, before the 0xCA GET.
  { Pump p; SetpointNumber pp; p.set_number(1, &pp);
    p.publish_control_mode_(1); p.loop(); assert(sent.size()==1 && is_range(sent[0], 0xC2));
    p.update(); p.loop(); assert(sent.size()==1);                       // 0xCA waits for the range
    p.reply(RANGE_INFO); assert(sent.size()==1);                         // no TX from inside receive_()
    p.loop(); assert(sent.size()==2 && is_range(sent[1], 0x02));
    p.reply(range_get(19, 93)); assert(std::fabs(p.ranges_.proportional_pressure.min_value - 1.9375f) < 0.001f);
    assert(std::fabs(p.ranges_.proportional_pressure.max_value - 9.4834f) < 0.001f);
    p.loop(); assert(sent.size()==3 && is_ca_get(sent[2]));
    p.value(4700); assert(std::fabs(pp.state - 5.4841f) < 0.001f);
    // Back to CP: the scale is known, so only the GET is sent; the PP range stays.
    p.publish_control_mode_(0); p.loop(); assert(sent.size()==4 && is_range(sent[3], 0x02));
    p.reply(range_get(10, 93)); p.loop(); assert(sent.size()==5 && is_ca_get(sent[4]));
    assert(std::fabs(p.ranges_.constant_pressure.min_value - 1.0197f) < 0.001f);
    p.value(10000); p.write_number_setpoint(0, 9.49f); assert(sent.size()==6 && sent[5][7]==0x27 && sent[5][8]==0x10);
  }
  // Other modes are not read; read_pump_range off keeps the table.
  { Pump p; p.publish_control_mode_(2); p.loop(); assert(sent.size()==1 && is_ca_get(sent[0])); }
  { Pump p; p.set_pump_range_ids(false, 0x0B, 0x2F, 0x2E); p.publish_control_mode_(1); p.loop();
    assert(sent.size()==1 && is_ca_get(sent[0]) && p.ranges_.proportional_pressure.max_value==7.45f); }
  // Refusal (ACK 2) and a wrong unit stop range reads for good; the table range stays.
  for (int refusal=0; refusal<3; ++refusal) {
    Pump p; p.publish_control_mode_(1); p.loop();
    if (refusal==0) p.reply({0x0B,0x80});
    if (refusal==1) p.reply({0x0B,8,0x83,0x6B,0,0,0x83,0x3D,0,0});
    if (refusal==2) { p.reply(RANGE_INFO); p.loop(); p.reply({0x0B,4,0xFF,0xFF,0,93}); }
    p.loop(); assert(is_ca_get(sent.back()) && p.ranges_.proportional_pressure.max_value==7.45f);
    p.value(5000); const auto count = sent.size(); p.publish_control_mode_(0); p.loop();
    assert(sent.size()==count+1 && is_ca_get(sent.back()));
  }
  // Timeout: the table range stays for now, the next pressure mode change reads again.
  { Pump p; p.publish_control_mode_(1); p.loop(); p.fire("range_timeout"); p.loop();
    assert(sent.size()==2 && is_ca_get(sent[1]));
    p.value(5000); p.publish_control_mode_(0); p.loop(); assert(sent.size()==3 && is_range(sent[2], 0xC2)); }
  // A mode change during the read: the reply for the old mode is not applied; the new mode is read.
  { Pump p; p.publish_control_mode_(1); p.loop(); p.reply(RANGE_INFO); p.loop();
    p.publish_control_mode_(0); p.reply(range_get(19, 93));
    assert(p.ranges_.proportional_pressure.max_value==7.45f && p.ranges_.constant_pressure.max_value==7.45f);
    p.loop(); assert(is_range(sent.back(), 0x02)); }
  // Disconnect during the read clears it.
  { Pump p; p.publish_control_mode_(1); p.loop(); p.reset_(); assert(!p.timers.count("range_timeout")); }
  // A poll between INFO and GET reads 0xCA with the old range; the pump range then triggers a fresh read.
  { Pump p; SetpointNumber pp; p.set_number(1, &pp);
    p.publish_control_mode_(1); p.loop(); p.reply(RANGE_INFO); p.update(); assert(sent.size()==2 && is_ca_get(sent[1]));
    p.value(4700); assert(std::fabs(pp.state - 4.5297f) < 0.001f);  // default 25-80 table
    p.loop(); assert(sent.size()==3 && is_range(sent[2], 0x02));
    p.reply(range_get(19, 93)); p.loop(); assert(sent.size()==4 && is_ca_get(sent[3]));
    p.value(4700); assert(std::fabs(pp.state - 5.4841f) < 0.001f); }
  for (uint8_t op : {2,3}) {
    Pump p(0,op); p.write_number_setpoint(0,4); p.process_mode_write_();
    assert(sent.size()==1 && sent[0]==std::vector<uint8_t>({0x27,5,0xE7,0xF8,3,0x81,6,0xE5,0x87}));
    p.write_number_setpoint(0,5); p.write_number_setpoint(8,9);
    p.process_setpoint_(); assert(sent.size()==1);
    p.publish_operating_mode_(0x30); p.process_setpoint_(); assert(sent.size()==1); // No ACK yet.
    p.ack(); p.process_setpoint_(); assert(sent.size()==1); // Need readback after ACK.
    p.publish_operating_mode_(0x30); p.process_setpoint_(); assert(sent.size()==2 && sent[1][4]==0x0C);
    uint16_t raw; protocol::setpoint_to_raw(0,5,raw);
    assert(sent[1][7]==(raw>>8) && sent[1][8]==(raw&255));
    p.process_setpoint_(); assert(sent.size()==2);
  }
  // Cancel before final SET: negative ACK, timeout, disconnect, or Control Mode change.
  for (int failure=0; failure<5; ++failure) {
    Pump p(0,2); p.write_number_setpoint(0,5); p.process_mode_write_();
    if (failure==0) p.ack(0xC0);
    if (failure==1) p.fire("mode_readback");
    if (failure==2) p.reset_();
    if (failure==3) { p.ack(); p.publish_control_mode_(8); }
    if (failure==4) { p.ack(0,false); p.fire("mode_readback"); }
    p.publish_operating_mode_(0x30); p.process_setpoint_(); assert(sent.size()==1);
  }
  { Pump p(0,3); p.write_number_setpoint(0,5); p.process_mode_write_(); p.ack();
    p.publish_operating_mode_(0x33); p.process_setpoint_(); assert(sent.size()==1);
    p.fire("mode_readback"); p.publish_operating_mode_(0x30); p.process_setpoint_(); assert(sent.size()==1);
  }
}
'''
with tempfile.TemporaryDirectory(prefix='magna3-sequence-') as d:
    source = Path(d) / 'test.cpp'
    source.write_text(stubs + h + cpp + tests)
    binary = Path(d) / 'test'
    subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined', '-I', str(p), str(source), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print('Setpoint sequence tests passed')
