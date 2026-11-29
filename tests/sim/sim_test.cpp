// End-to-end simulation of AirconClimate against a fake indoor unit.
//
// Compiled for the ESPHome "host" target together with the ESPHome core,
// climate, sensor and uart sources (see tests/sim/run.sh). Time is simulated:
// millis() is driven by the test, so timeouts and stalls are deterministic.

#include <cstdarg>
#include <cstdio>
#include <deque>
#include <functional>
#include <string>
#include <vector>

#include "components/airconintl/aircon_climate.h"

using namespace esphome;
using namespace esphome::airconintl;

// ---------------------------------------------------------------- clock + log
static uint32_t g_now = 0;
static bool g_verbose = false;
static std::vector<std::string> g_logs;
namespace esphome {
uint32_t millis() { return g_now; }
uint64_t millis_64() { return g_now; }
uint32_t micros() { return g_now * 1000; }
void delay(uint32_t ms) { g_now += ms; }
void delayMicroseconds(uint32_t) {}
void arch_restart() { abort(); }
uint32_t arch_get_cpu_cycle_count() { return 0; }
// Host wake-up plumbing used by Application; unused here.
void wake_loop_threadsafe() {}
void wake_scheduler_threadsafe() {}
bool wake_register_fd(int) { return true; }
void wake_unregister_fd(int) {}
void wake_setup() {}
namespace internal {
void wakeable_delay(uint32_t ms) { g_now += ms; }
int g_wake_socket_fd = -1;
fd_set g_read_fds;
}  // namespace internal
void esp_log_vprintf_(int level, const char *tag, int line, const char *format, va_list args) {
  char buf[512];
  vsnprintf(buf, sizeof(buf), format, args);
  static const char *L = "-EWICDVV";
  std::string s = std::string("[") + L[level & 7] + "] " + buf;
  g_logs.push_back(s);
  if (g_verbose)
    printf("  %6u %s\n", g_now, s.c_str());
}
void esp_log_printf_(int level, const char *tag, int line, const char *format, ...) {
  va_list a;
  va_start(a, format);
  esp_log_vprintf_(level, tag, line, format, a);
  va_end(a);
}
}  // namespace esphome

// ---------------------------------------------------------------- fake unit
// Models the indoor unit: decodes our frames, applies flagged fields, replies
// with an ACK (to 0x65) or a status frame (to 0x66).
struct FakeUnit {
  uint8_t fan = 0, sleep = 0, power = 0, mode = proto::MODE_COOL, temp = 75, unit_f = 1;
  uint8_t h_swing = 0, v_swing = 0, turbo = 0, eco = 0, quiet = 0;
  uint32_t reply_delay_ms = 30;
  bool mute = false;          // never reply
  int drop_byte_in_next = -1; // drop this byte index from the next reply
  bool long_status = false;   // reply with a 160-byte (LEN 0x97) status frame
  bool setpoint_in_c = false; // report the setpoint in C even in F mode (the garage unit does)
  std::vector<std::vector<uint8_t>> received;  // unstuffed frames we got
  int set_frames = 0, queries = 0;

  static std::vector<uint8_t> unstuff(const std::vector<uint8_t> &f) {
    std::vector<uint8_t> o = {f[0], f[1]};
    for (size_t i = 2; i < f.size() - 2; i++) {
      o.push_back(f[i]);
      if (f[i] == 0xF4 && i + 1 < f.size() - 2 && f[i + 1] == 0xF4)
        i++;
    }
    return o;
  }

  // Returns the reply (stuffed) or empty for none.
  std::vector<uint8_t> on_frame(const std::vector<uint8_t> &stuffed) {
    auto f = unstuff(stuffed);
    received.push_back(f);
    uint16_t ck = 0;
    for (size_t i = 2; i < f.size() - 2; i++)
      ck += f[i];
    if (((f[f.size() - 2] << 8) | f[f.size() - 1]) != ck || f[4] != f.size() - 7) {
      printf("  FAKE UNIT: bad frame from component!\n");
      return {};
    }
    if (mute)
      return {};
    if (f[13] == proto::CMD_SET) {
      set_frames++;
      for (uint8_t fi = 0; fi < proto::FIELD_COUNT; fi++) {
        auto p = proto::FIELD_POS[fi];
        uint8_t b = f[p.index];
        if (!((b >> p.shift) & 1))
          continue;
        uint8_t mask = (1 << proto::field_value_bits((proto::Field) fi)) - 1;
        uint8_t v = (b >> (p.shift + 1)) & mask;
        // value must not spill outside its slot
        switch (fi) {
          case proto::FIELD_FAN: fan = v; break;
          case proto::FIELD_SLEEP: sleep = v; break;
          case proto::FIELD_POWER: power = v; break;
          case proto::FIELD_MODE: mode = v; break;
          case proto::FIELD_TEMP: temp = v; break;
          case proto::FIELD_UNIT_F: unit_f = v; break;
          case proto::FIELD_H_SWING: h_swing = v; break;
          case proto::FIELD_V_SWING: v_swing = v; break;
          case proto::FIELD_TURBO: turbo = v; break;
          case proto::FIELD_ECO: eco = v; break;
          case proto::FIELD_QUIET: quiet = v; break;
          default: break;
        }
      }
      return response(proto::LEN_ACK, proto::CMD_SET);
    }
    queries++;
    return response(long_status ? 0x97 : 0x49, proto::CMD_QUERY);
  }

  std::vector<uint8_t> response(uint8_t len_byte, uint8_t cmd) {
    std::vector<uint8_t> raw = {0xF4, 0xF5, 0x01, 0x40, len_byte, 0x01, 0x00, 0xFE,
                                0x01, 0x01, 0x01, 0x01, 0x00, cmd,      0x00, 0x01};
    raw.resize(len_byte + 9 - 4, 0);
    if (cmd == proto::CMD_QUERY) {
      Device_Status s{};
      memcpy(&s, raw.data(), 16);
      static const uint8_t WIND[] = {0, 2, 10, 14, 18};
      s.wind_status = WIND[fan];
      s.sleep_status = sleep;
      s.run_status = power ? 1 : 0;
      s.mode_status = mode;
      s.indoor_temperature_setting =
          (setpoint_in_c && unit_f) ? (uint8_t) lroundf((temp - 32) / 1.8f) : temp;
      s.indoor_temperature_status = unit_f ? 77 : 25;
      s.left_right = h_swing;
      s.up_down = v_swing;
      s.compressor_frequency = power && mode != proto::MODE_FAN ? 40 : 0;
      s.outdoor_temperature = -12;  // 0xF4: exercises stuffing in a real frame
      memcpy(raw.data(), &s, 78);
    }
    uint16_t ck = 0;
    for (size_t i = 2; i < raw.size(); i++)
      ck += raw[i];
    raw.push_back(ck >> 8);
    raw.push_back(ck & 0xFF);
    std::vector<uint8_t> out;
    proto::stuff_and_terminate(raw.data(), raw.size(), out);
    if (drop_byte_in_next >= 0 && drop_byte_in_next < (int) out.size()) {
      out.erase(out.begin() + drop_byte_in_next);
      drop_byte_in_next = -1;
    }
    return out;
  }
};

// ---------------------------------------------------------------- fake pin
struct FakePin : GPIOPin {
  bool level = false;
  int rises = 0;
  void setup() override {}
  void pin_mode(gpio::Flags) override {}
  gpio::Flags get_flags() const override { return gpio::FLAG_OUTPUT; }
  bool digital_read() override { return level; }
  void digital_write(bool v) override {
    if (v && !level)
      rises++;
    level = v;
  }
  size_t dump_summary(char *buf, size_t len) const override { return snprintf(buf, len, "fake"); }
};

// ---------------------------------------------------------------- fake uart
struct FakeUart : uart::UARTComponent {
  FakeUnit *unit;
  std::vector<uint8_t> tx_partial;
  std::deque<std::pair<uint32_t, uint8_t>> rx;  // (time available, byte)
  size_t rx_capacity = 256;                     // like the ESPHome RX buffer
  int overflowed = 0;
  bool echo = false;  // adapter that hears its own transmissions
  FakePin *re = nullptr;  // if set, the echo is only heard while /RE is low

  void write_array(const uint8_t *d, size_t n) override {
    for (size_t i = 0; i < n; i++) {
      if (echo && (re == nullptr || !re->level))
        rx.push_back({g_now, d[i]});
      tx_partial.push_back(d[i]);
      size_t k = tx_partial.size();
      if (k >= 2 && tx_partial[k - 2] == 0xF4 && tx_partial[k - 1] == 0xFB) {
        // Unstuffed F4 FB only occurs as the footer in our frames.
        auto reply = unit->on_frame(tx_partial);
        tx_partial.clear();
        uint32_t t = g_now + unit->reply_delay_ms;
        for (uint8_t b : reply) {
          rx.push_back({t, b});
          t += 1;  // ~1 ms per byte at 9600 baud
        }
      }
    }
  }
  // Move bytes that have "arrived" into the visible buffer, honouring capacity.
  std::deque<uint8_t> visible;
  void pump() {
    while (!rx.empty() && rx.front().first <= g_now) {
      if (visible.size() >= rx_capacity)
        overflowed++;
      else
        visible.push_back(rx.front().second);
      rx.pop_front();
    }
  }
  bool peek_byte(uint8_t *d) override {
    pump();
    if (visible.empty())
      return false;
    *d = visible.front();
    return true;
  }
  bool read_array(uint8_t *d, size_t n) override {
    pump();
    if (visible.size() < n)
      return false;
    for (size_t i = 0; i < n; i++) {
      d[i] = visible.front();
      visible.pop_front();
    }
    return true;
  }
  size_t available() override {
    pump();
    return visible.size();
  }
  uart::UARTFlushResult flush() override { return uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS; }
  void check_logger_conflict() override {}
};

// ---------------------------------------------------------------- harness
static int failures = 0, checks = 0;
#define CHECK(c)                                                    \
  do {                                                              \
    checks++;                                                       \
    if (!(c)) {                                                     \
      failures++;                                                   \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);           \
    }                                                               \
  } while (0)

struct Rig {
  FakeUnit unit;
  FakeUart uart;
  AirconClimate *ac;
  uint32_t loop_period = 16;
  uint32_t next_update = 5000;

  FakePin re_pin, de_pin;

  explicit Rig(bool fahrenheit = true, bool combine = true, bool receiver_always_on = false) {
    uart.unit = &unit;
    uart.re = &re_pin;
    ac = new AirconClimate();
    ac->set_uart_parent(&uart);
    ac->set_temperature_unit(fahrenheit ? "F" : "C");
    ac->set_combine_commands(combine);
    ac->set_receiver_always_on(receiver_always_on);
    ac->set_re_pin(&re_pin);
    ac->set_de_pin(&de_pin);
    ac->setup();
  }
  void run(uint32_t ms) {
    uint32_t end = g_now + ms;
    while (g_now < end) {
      g_now += loop_period;
      ac->loop();
      if (g_now >= next_update) {
        ac->update();
        next_update += 5000;
      }
    }
  }
  // Simulate loop() being blocked (WiFi, flash write, ...) for ms.
  void block(uint32_t ms) { g_now += ms; }
  climate::ClimateCall call() { return ac->make_call(); }
  size_t errors_logged() {
    size_t n = 0;
    for (auto &l : g_logs)
      if (l[1] == 'E' || l[1] == 'W')
        n++;
    return n;
  }
};

static void reset_logs() { g_logs.clear(); }

static void test_boot_asserts_unit_and_polls() {
  printf("boot\n");
  reset_logs();
  Rig r;
  r.unit.unit_f = 0;  // unit was left in C by someone
  r.run(4000);
  CHECK(r.unit.unit_f == 1);
  CHECK(r.unit.queries >= 1);
  CHECK(r.ac->current_temperature == 25.0f);  // 77F
  CHECK(r.errors_logged() == 0);
}

static void test_combined_call_is_one_frame() {
  printf("combined call\n");
  reset_logs();
  Rig r;
  r.run(4000);
  int before = r.unit.set_frames;
  auto c = r.call();
  c.set_mode(climate::CLIMATE_MODE_COOL);
  c.set_target_temperature(22.2222f);  // 72F
  c.set_fan_mode(climate::CLIMATE_FAN_LOW);
  c.set_swing_mode(climate::CLIMATE_SWING_VERTICAL);
  c.perform();
  r.run(6000);
  CHECK(r.unit.set_frames - before == 1);
  CHECK(r.unit.power == 1);
  CHECK(r.unit.mode == proto::MODE_COOL);
  CHECK(r.unit.temp == 72);
  CHECK(r.unit.fan == proto::FAN_LOW);
  CHECK(r.unit.v_swing == 1 && r.unit.h_swing == 0);
  CHECK(r.ac->mode == climate::CLIMATE_MODE_COOL);
  CHECK(r.ac->fan_mode == climate::CLIMATE_FAN_LOW);
  CHECK(r.ac->action == climate::CLIMATE_ACTION_COOLING);
  CHECK(roundf(r.ac->target_temperature * 1.8f + 32) == 72);
  CHECK(r.errors_logged() == 0);
}

static void test_split_mode_sends_separately() {
  printf("combine_commands: false\n");
  reset_logs();
  Rig r(true, false);
  r.run(4000);
  int before = r.unit.set_frames;
  auto c = r.call();
  c.set_mode(climate::CLIMATE_MODE_HEAT);
  c.set_fan_mode(climate::CLIMATE_FAN_HIGH);
  c.perform();
  r.run(12000);
  CHECK(r.unit.set_frames - before == 3);  // power on, mode+temp, fan
  CHECK(r.unit.power == 1 && r.unit.mode == proto::MODE_HEAT && r.unit.fan == proto::FAN_HIGH);
}

static void test_mode_change_keeps_unit_and_fan() {
  printf("mode change keeps fan and uses F\n");
  reset_logs();
  Rig r;
  r.unit.power = 1;
  r.unit.mode = proto::MODE_HEAT;
  r.unit.temp = 68;
  r.unit.fan = proto::FAN_MEDIUM;
  r.run(4000);
  auto c = r.call();
  c.set_mode(climate::CLIMATE_MODE_COOL);
  c.perform();
  r.run(6000);
  CHECK(r.unit.mode == proto::MODE_COOL);
  CHECK(r.unit.fan == proto::FAN_MEDIUM);  // canned mode_cool forced auto
  CHECK(r.unit.temp >= 61 && r.unit.temp <= 90);  // canned path could send 26 into a F unit
  CHECK(r.unit.unit_f == 1);
  // switching back to heat restores 68
  auto c2 = r.call();
  c2.set_mode(climate::CLIMATE_MODE_HEAT);
  c2.perform();
  r.run(6000);
  CHECK(r.unit.temp == 68);
}

static void test_status_doesnt_revert_ui() {
  printf("no flip-back while a command is pending\n");
  reset_logs();
  Rig r;
  r.unit.power = 1;
  r.unit.fan = proto::FAN_AUTO;
  r.run(4000);
  // Change the fan while a status request is in flight: its reply still
  // carries the old fan speed and must not be applied.
  int q = r.unit.queries;
  while (r.unit.queries == q)
    r.run(16);
  auto c = r.call();
  c.set_fan_mode(climate::CLIMATE_FAN_HIGH);
  c.perform();
  // Track every published fan mode until things settle
  bool reverted = false;
  for (int i = 0; i < 400; i++) {
    r.run(16);
    if (r.ac->fan_mode != climate::CLIMATE_FAN_HIGH)
      reverted = true;
  }
  CHECK(!reverted);
  CHECK(r.unit.fan == proto::FAN_HIGH);
}

static void test_slow_loop_does_not_drop_frames() {
  printf("slow loop (the ESP8266 'missing bytes' case)\n");
  reset_logs();
  Rig r;
  r.run(1600);  // first frame (unit assert) goes out at 1.5 s
  // Block loop() for 400 ms while the reply is arriving. The old parser
  // declared a 250 ms stall here and discarded good bytes.
  r.block(400);
  r.run(6000);
  int dropped = 0;
  for (auto &l : g_logs)
    if (l.find("dropped") != std::string::npos || l.find("stalled") != std::string::npos)
      dropped++;
  CHECK(dropped == 0);
  CHECK(r.unit.queries >= 1);
  CHECK(r.ac->current_temperature == 25.0f);
}

static void test_missing_byte_recovers() {
  printf("missing byte on the wire\n");
  reset_logs();
  Rig r;
  r.run(4000);
  r.unit.drop_byte_in_next = 40;
  r.run(6000);  // next status reply is corrupted, the following one is fine
  bool saw_drop = false;
  for (auto &l : g_logs)
    if (l.find("Length mismatch") != std::string::npos)
      saw_drop = true;
  CHECK(saw_drop);
  // Corrupt reply never completes the request: it times out, next poll works.
  r.unit.temp = 80;
  r.run(10000);
  CHECK(roundf(r.ac->target_temperature * 1.8f + 32) == 80);
}

static void test_retry_then_give_up() {
  printf("unit stops answering\n");
  reset_logs();
  Rig r;
  r.run(4000);
  r.unit.mute = true;
  auto c = r.call();
  c.set_target_temperature(23.3333f);  // 74F
  c.perform();
  r.run(20000);
  int tx_74 = 0;
  for (auto &f : r.unit.received)
    if (f[13] == proto::CMD_SET && f[19] == ((74 << 1) | 1))
      tx_74++;
  CHECK(tx_74 == 3);  // 1 try + 2 retries
  bool gave_up = false;
  for (auto &l : g_logs)
    if (l.find("giving up") != std::string::npos)
      gave_up = true;
  CHECK(gave_up);
  // Unit comes back; polling resumes and the queue isn't stuck.
  r.unit.mute = false;
  r.unit.temp = 70;
  r.run(10000);
  CHECK(roundf(r.ac->target_temperature * 1.8f + 32) == 70);
}

static void test_queue_does_not_grow_when_bus_dead() {
  printf("dead bus for 10 minutes\n");
  reset_logs();
  Rig r;
  r.unit.mute = true;
  r.run(600000);
  bool full = false;
  for (auto &l : g_logs)
    if (l.find("queue full") != std::string::npos)
      full = true;
  CHECK(!full);
}

static void test_slider_drag_coalesces() {
  printf("slider drag\n");
  reset_logs();
  Rig r;
  r.run(4000);
  int before = r.unit.set_frames;
  for (int f = 70; f <= 78; f++) {
    auto c = r.call();
    c.set_target_temperature((f - 32) / 1.8f);
    c.perform();
    r.run(100);
  }
  r.run(8000);
  CHECK(r.unit.temp == 78);
  CHECK(r.unit.set_frames - before <= 2);
}

static void test_off_and_presets() {
  printf("off + presets\n");
  reset_logs();
  Rig r;
  r.unit.power = 1;
  r.run(4000);
  auto c = r.call();
  c.set_preset(climate::CLIMATE_PRESET_BOOST);
  c.perform();
  r.run(4000);
  CHECK(r.unit.turbo == 1 && r.unit.eco == 0);
  auto c2 = r.call();
  c2.set_fan_mode(climate::CLIMATE_FAN_LOW);  // cancels turbo
  c2.perform();
  r.run(4000);
  CHECK(r.unit.turbo == 0);
  CHECK(r.ac->preset == climate::CLIMATE_PRESET_NONE);
  auto c3 = r.call();
  c3.set_preset(climate::CLIMATE_PRESET_ECO);
  c3.perform();
  r.run(4000);
  CHECK(r.unit.eco == 1);
  auto c4 = r.call();
  c4.set_mode(climate::CLIMATE_MODE_OFF);
  c4.perform();
  r.run(6000);
  CHECK(r.unit.power == 0);
  CHECK(r.ac->mode == climate::CLIMATE_MODE_OFF);
  // The off frame is the captured one, byte for byte.
  std::vector<uint8_t> last_set;
  for (auto &f : r.unit.received)
    if (f[13] == proto::CMD_SET)
      last_set = f;
  CHECK(last_set[18] == 0x04 && last_set[33] == 0x55);
}

static void test_long_status_and_celsius() {
  printf("0x97 status frame, C unit\n");
  reset_logs();
  Rig r(false);
  r.unit.long_status = true;
  r.unit.unit_f = 1;
  r.unit.temp = 24;
  r.unit.power = 1;
  r.run(6000);
  CHECK(r.unit.unit_f == 0);
  CHECK(r.ac->target_temperature == 24.0f);
  CHECK(r.ac->current_temperature == 25.0f);
  auto c = r.call();
  c.set_target_temperature(20.6f);
  c.perform();
  r.run(6000);
  CHECK(r.unit.temp == 21);
}

static void test_rx_overflow_from_long_block() {
  printf("loop blocked long enough to overflow the RX buffer\n");
  reset_logs();
  Rig r;
  r.uart.rx_capacity = 64;  // tiny buffer to force it
  while (r.unit.queries == 0)
    r.run(16);
  r.block(300);  // the whole 82+ byte status reply arrives while blocked
  r.run(12000);
  // We lose that frame but must recover on the next one.
  CHECK(r.uart.overflowed > 0);
  CHECK(r.ac->current_temperature == 25.0f);
}

static void test_echoing_adapter() {
  printf("adapter echoes our own frames\n");
  reset_logs();
  Rig r;
  r.uart.echo = true;
  r.run(4000);
  auto c = r.call();
  c.set_mode(climate::CLIMATE_MODE_HEAT);
  c.set_target_temperature(20.0f);  // 68F
  c.perform();
  r.run(8000);
  CHECK(r.unit.mode == proto::MODE_HEAT && r.unit.temp == 68 && r.unit.power == 1);
  CHECK(r.ac->mode == climate::CLIMATE_MODE_HEAT);
  CHECK(r.errors_logged() == 0);
}

static void test_setpoint_reported_in_celsius() {
  printf("F unit that reports its setpoint in C\n");
  reset_logs();
  Rig r;
  r.unit.setpoint_in_c = true;
  r.unit.power = 1;
  r.unit.mode = proto::MODE_HEAT;
  r.unit.temp = 75;  // reported as 24
  r.run(6000);
  CHECK(roundf(r.ac->target_temperature) == 24.0f);
  CHECK(r.ac->current_temperature == 25.0f);  // room stays in F (77)
  auto c = r.call();
  c.set_target_temperature((68 - 32) / 1.8f);
  c.perform();
  r.run(8000);
  CHECK(r.unit.temp == 68);  // command still sent in F
  CHECK(roundf(r.ac->target_temperature * 1.8f + 32) == 68);
}

static void test_corrupted_reply_retried_quickly() {
  printf("corrupted status reply is retried right away\n");
  reset_logs();
  Rig r;
  r.run(4000);
  r.unit.temp = 80;
  r.unit.drop_byte_in_next = 40;
  int q = r.unit.queries;
  while (r.unit.queries == q)
    r.run(16);
  uint32_t t0 = g_now;
  while (r.unit.queries == q + 1 && g_now - t0 < 10000)
    r.run(16);
  CHECK(g_now - t0 < 2000);  // retry well before the old 3 s timeout + 5 s poll
  r.run(500);
  CHECK(roundf(r.ac->target_temperature * 1.8f + 32) == 80);
  bool no_response = false;
  for (auto &l : g_logs)
    if (l.find("No response") != std::string::npos)
      no_response = true;
  CHECK(!no_response);
}

static void test_receiver_always_on() {
  printf("receiver_always_on keeps /RE low\n");
  reset_logs();
  Rig r(true, true, true);
  r.uart.echo = true;
  r.run(4000);
  auto c = r.call();
  c.set_mode(climate::CLIMATE_MODE_COOL);
  c.perform();
  r.run(8000);
  CHECK(r.re_pin.rises == 0);
  CHECK(r.de_pin.rises >= 3);
  CHECK(r.unit.mode == proto::MODE_COOL && r.unit.power == 1);
  CHECK(r.errors_logged() == 0);
  // Default: /RE goes high while transmitting, so no echo is heard.
  Rig d;
  d.uart.echo = true;
  d.run(4000);
  CHECK(d.re_pin.rises >= 2);
}

int main(int argc, char **argv) {
  g_verbose = argc > 1;
  test_boot_asserts_unit_and_polls();
  test_combined_call_is_one_frame();
  test_split_mode_sends_separately();
  test_mode_change_keeps_unit_and_fan();
  test_status_doesnt_revert_ui();
  test_slow_loop_does_not_drop_frames();
  test_missing_byte_recovers();
  test_retry_then_give_up();
  test_queue_does_not_grow_when_bus_dead();
  test_slider_drag_coalesces();
  test_off_and_presets();
  test_long_status_and_celsius();
  test_rx_overflow_from_long_block();
  test_echoing_adapter();
  test_setpoint_reported_in_celsius();
  test_corrupted_reply_retried_quickly();
  test_receiver_always_on();
  printf("%d checks, %d failures\n", checks, failures);
  return failures ? 1 : 0;
}
