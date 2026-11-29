// Host-side tests for components/airconintl/protocol.h.
//
//   g++ -std=c++17 -Wall -Wextra -Werror -o test_protocol tests/test_protocol.cpp && ./test_protocol
//
// 1. Rebuilds every frame captured from the original dongle (golden_messages.h)
//    with proto::Command and checks it byte for byte.
// 2. Exercises the receive parser: stuffing, resync, length byte, checksum,
//    overflow, split delivery, and the long 0x97 status frame.

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "../components/airconintl/protocol.h"
#include "golden_messages.h"

using namespace esphome::airconintl::proto;

static int failures = 0;
static int checks = 0;

#define CHECK(cond)                                                    \
  do {                                                                 \
    checks++;                                                          \
    if (!(cond)) {                                                     \
      failures++;                                                      \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
    }                                                                  \
  } while (0)

static std::string hex(const uint8_t *d, size_t n) {
  std::string s;
  char b[4];
  for (size_t i = 0; i < n; i++) {
    snprintf(b, sizeof(b), "%02X ", d[i]);
    s += b;
  }
  return s;
}

static void expect_frame(const char *name, const uint8_t *want, size_t want_len, const std::vector<uint8_t> &got) {
  checks++;
  if (got.size() == want_len && memcmp(got.data(), want, want_len) == 0)
    return;
  failures++;
  printf("FAIL golden %s\n  want %s\n  got  %s\n", name, hex(want, want_len).c_str(),
         hex(got.data(), got.size()).c_str());
}

#define GOLDEN(arr, cmd) expect_frame(#arr, arr, sizeof(arr), (cmd).frame())

struct C {
  Command c;
  C() { c.set(FIELD_U23_2, 0); }  // nearly every captured command carries this
  C &f(Field f, uint8_t v) {
    c.set(f, v);
    return *this;
  }
  std::vector<uint8_t> frame() const { return c.frame(); }
};

static void test_golden() {
  GOLDEN(on, C().f(FIELD_POWER, 1));
  GOLDEN(off, C()
                  .f(FIELD_POWER, 0)
                  .f(FIELD_SLEEP, 0)
                  .f(FIELD_U24_0, 0)
                  .f(FIELD_U29_0, 0)
                  .f(FIELD_U32_0, 0)
                  .f(FIELD_U33_0, 0)
                  .f(FIELD_TURBO, 0)
                  .f(FIELD_ECO, 0)
                  .f(FIELD_U33_6, 0)
                  .f(FIELD_U35_0, 0));

  auto mode = [](Mode m, uint8_t temp, FanSpeed fan) {
    return C()
        .f(FIELD_MODE, m)
        .f(FIELD_TEMP, temp)
        .f(FIELD_FAN, fan)
        .f(FIELD_SLEEP, 0)
        .f(FIELD_U31_4, 0)
        .f(FIELD_U32_0, 0)
        .f(FIELD_TURBO, 0)
        .f(FIELD_QUIET, 0);
  };
  GOLDEN(mode_cool, mode(MODE_COOL, 26, FAN_AUTO));
  GOLDEN(mode_heat, mode(MODE_HEAT, 23, FAN_AUTO));
  GOLDEN(mode_fan, mode(MODE_FAN, 25, FAN_MEDIUM));
  GOLDEN(mode_dry, mode(MODE_DRY, 25, FAN_AUTO));

  auto speed = [](FanSpeed s, uint8_t quiet) {
    return C().f(FIELD_FAN, s).f(FIELD_SLEEP, 0).f(FIELD_TURBO, 0).f(FIELD_QUIET, quiet);
  };
  GOLDEN(speed_mute, speed(FAN_QUIET, 1));
  GOLDEN(speed_low, speed(FAN_LOW, 0));
  GOLDEN(speed_med, speed(FAN_MEDIUM, 0));
  GOLDEN(speed_max, speed(FAN_HIGH, 0));
  GOLDEN(speed_auto, speed(FAN_AUTO, 0));

  const uint8_t *temps_c[] = {temp_16_C, temp_17_C, temp_18_C, temp_19_C, temp_20_C, temp_21_C,
                              temp_22_C, temp_23_C, temp_24_C, temp_25_C, temp_26_C, temp_27_C,
                              temp_28_C, temp_29_C, temp_30_C, temp_31_C, temp_32_C};
  for (int t = 16; t <= 32; t++) {
    size_t len = (t == 16) ? sizeof(temp_16_C) : sizeof(temp_17_C);
    char name[16];
    snprintf(name, sizeof(name), "temp_%d_C", t);
    expect_frame(name, temps_c[t - 16], len, C().f(FIELD_TEMP, t).frame());
  }
  const uint8_t *temps_f[] = {temp_61_F, temp_62_F, temp_63_F, temp_64_F, temp_65_F, temp_66_F, temp_67_F,
                              temp_68_F, temp_69_F, temp_70_F, temp_71_F, temp_72_F, temp_73_F, temp_74_F,
                              temp_75_F, temp_76_F, temp_77_F, temp_78_F, temp_79_F, temp_80_F, temp_81_F,
                              temp_82_F, temp_83_F, temp_84_F, temp_85_F, temp_86_F, temp_87_F, temp_88_F,
                              temp_89_F, temp_90_F};
  for (int t = 61; t <= 90; t++) {
    char name[16];
    snprintf(name, sizeof(name), "temp_%d_F", t);
    expect_frame(name, temps_f[t - 61], sizeof(temp_61_F), C().f(FIELD_TEMP, t).frame());
  }

  GOLDEN(turbo_on, C().f(FIELD_FAN, FAN_AUTO).f(FIELD_SLEEP, 0).f(FIELD_TURBO, 1).f(FIELD_ECO, 0).f(FIELD_U33_6, 0).f(FIELD_QUIET, 0));
  GOLDEN(turbo_off, C().f(FIELD_FAN, FAN_AUTO).f(FIELD_SLEEP, 0).f(FIELD_TURBO, 0).f(FIELD_ECO, 0).f(FIELD_U33_6, 0).f(FIELD_QUIET, 0));
  GOLDEN(energysave_on, C().f(FIELD_TURBO, 0).f(FIELD_ECO, 1));
  GOLDEN(energysave_off, C().f(FIELD_TURBO, 0).f(FIELD_ECO, 0));
  GOLDEN(display_on, C().f(FIELD_DISPLAY, 1));
  GOLDEN(display_off, C().f(FIELD_DISPLAY, 0));
  GOLDEN(sleep_1, C().f(FIELD_FAN, FAN_LOW).f(FIELD_SLEEP, 1).f(FIELD_TURBO, 0).f(FIELD_QUIET, 0));
  GOLDEN(sleep_2, C().f(FIELD_FAN, FAN_LOW).f(FIELD_SLEEP, 2).f(FIELD_TURBO, 0).f(FIELD_QUIET, 0));
  GOLDEN(sleep_3, C().f(FIELD_FAN, FAN_LOW).f(FIELD_SLEEP, 3).f(FIELD_TURBO, 0).f(FIELD_QUIET, 0));
  GOLDEN(sleep_4, C().f(FIELD_FAN, FAN_LOW).f(FIELD_SLEEP, 4).f(FIELD_TURBO, 0).f(FIELD_QUIET, 0));
  GOLDEN(sleep_off, C().f(FIELD_FAN, FAN_AUTO).f(FIELD_SLEEP, 0).f(FIELD_TURBO, 0).f(FIELD_QUIET, 0));
  GOLDEN(vert_dir, C().f(FIELD_U31_0, 0).f(FIELD_V_SWING, 0));
  GOLDEN(vert_swing, C().f(FIELD_U31_0, 0).f(FIELD_V_SWING, 1));
  GOLDEN(hor_dir, C().f(FIELD_H_SWING, 0).f(FIELD_U37_2, 0).f(FIELD_U37_4, 0));
  GOLDEN(hor_swing, C().f(FIELD_H_SWING, 1).f(FIELD_U37_2, 0).f(FIELD_U37_4, 0));
  GOLDEN(temp_to_F, C().f(FIELD_UNIT_F, 1));
  GOLDEN(temp_to_C, C().f(FIELD_UNIT_F, 0));
  {
    Command c;
    c.set(FIELD_TEMP, 61);
    GOLDEN(temp_to_F_reset_temp, c);
  }
  {
    Command c;
    c.set(FIELD_TEMP, 16);
    GOLDEN(temp_to_C_reset_temp, c);
  }
  expect_frame("request_status", request_status, sizeof(request_status), build_query());
}

static void test_command_api() {
  Command c;
  CHECK(c.empty());
  CHECK(!c.set(FIELD_MODE, 8));     // 3-bit field
  CHECK(!c.set(FIELD_POWER, 2));    // 1-bit field
  CHECK(!c.set(FIELD_TEMP, 128));   // 7-bit field
  CHECK(c.empty());
  CHECK(c.set(FIELD_TEMP, 72));
  Command d;
  d.set(FIELD_TEMP, 75);
  d.set(FIELD_FAN, FAN_LOW);
  c.merge(d);
  CHECK(c.get(FIELD_TEMP) == 75);
  CHECK(c.has(FIELD_FAN));
  CHECK(!c.has(FIELD_MODE));

  // A combined frame is the OR of the individual fields' bits.
  Command combo;
  combo.set(FIELD_U23_2, 0);
  combo.set(FIELD_POWER, 1);
  combo.set(FIELD_MODE, MODE_COOL);
  combo.set(FIELD_TEMP, 72);
  combo.set(FIELD_FAN, FAN_LOW);
  auto f = combo.frame();
  CHECK(f.size() == 50);
  CHECK(f[16] == 0x05);  // fan low
  CHECK(f[18] == 0x5C);  // power on | cool
  CHECK(f[19] == 0x91);  // 72
}

// Builds a response frame the way the indoor unit would (its header differs
// from the one we send).
static std::vector<uint8_t> make_response(uint8_t len_byte, uint8_t cmd, uint8_t fill) {
  std::vector<uint8_t> raw = {0xF4, 0xF5, 0x01, 0x40, len_byte, 0x01, 0x00, 0xFE,
                              0x01, 0x01, 0x01, 0x01, 0x00, cmd, 0x00, 0x01};
  const size_t total = static_cast<size_t>(len_byte) + 9;
  while (raw.size() < total - 4)
    raw.push_back(fill);
  uint16_t ck = 0;
  for (size_t i = 2; i < raw.size(); i++)
    ck += raw[i];
  raw.push_back(ck >> 8);
  raw.push_back(ck & 0xFF);
  std::vector<uint8_t> out;
  stuff_and_terminate(raw.data(), raw.size(), out);
  return out;
}

static FrameParser::Result feed_all(FrameParser &p, const std::vector<uint8_t> &bytes, int *frames = nullptr,
                                    int *drops = nullptr) {
  FrameParser::Result last = FrameParser::NONE;
  for (uint8_t b : bytes) {
    auto r = p.feed(b);
    if (r == FrameParser::FRAME && frames)
      (*frames)++;
    if (r == FrameParser::DROPPED && drops)
      (*drops)++;
    if (r != FrameParser::NONE)
      last = r;
  }
  return last;
}

static void test_parser() {
  {  // status frame
    FrameParser p;
    auto f = make_response(0x49, CMD_QUERY, 0x11);
    CHECK(feed_all(p, f) == FrameParser::FRAME);
    CHECK(p.size() == STATUS_FRAME_SIZE);
  }
  {  // ack frame
    FrameParser p;
    CHECK(feed_all(p, make_response(LEN_ACK, CMD_SET, 0)) == FrameParser::FRAME);
    CHECK(p.size() == 20);
  }
  {  // long 0x97 status frame (160 bytes) used by some units
    FrameParser p;
    CHECK(feed_all(p, make_response(0x97, CMD_QUERY, 0x22)) == FrameParser::FRAME);
    CHECK(p.size() == 160);
  }
  {  // payload full of F4 bytes: stuffing must round-trip
    FrameParser p;
    auto f = make_response(0x49, CMD_QUERY, 0xF4);
    CHECK(f.size() > 82);
    CHECK(feed_all(p, f) == FrameParser::FRAME);
    CHECK(p.size() == 82);
    CHECK(p.data()[40] == 0xF4);
  }
  {  // our own frames echoed back are recognised, not misparsed
    FrameParser p;
    int frames = 0, drops = 0;
    feed_all(p, build_query(), &frames, &drops);
    Command c;
    c.set(FIELD_TEMP, 72);
    feed_all(p, c.frame(), &frames, &drops);
    CHECK(frames == 0);
    CHECK(drops == 2);
    CHECK(p.dropped_echo());
    // a real error afterwards clears the echo flag
    auto bad = make_response(0x49, CMD_QUERY, 0x11);
    bad[30] ^= 1;
    feed_all(p, bad);
    CHECK(!p.dropped_echo());
  }
  {  // bad checksum
    FrameParser p;
    auto f = make_response(0x49, CMD_QUERY, 0x11);
    f[30] ^= 0x01;
    CHECK(feed_all(p, f) == FrameParser::DROPPED);
    CHECK(std::string(p.error()) == "Checksum mismatch");
  }
  {  // missing byte: length byte catches it
    FrameParser p;
    auto f = make_response(0x49, CMD_QUERY, 0x11);
    f.erase(f.begin() + 40);
    CHECK(feed_all(p, f) == FrameParser::DROPPED);
    CHECK(std::string(p.error()) == "Length mismatch");
  }
  {  // truncated frame followed by a good one: resync on SOF, second frame parses
    FrameParser p;
    auto a = make_response(0x49, CMD_QUERY, 0x11);
    a.resize(40);
    auto b = make_response(0x49, CMD_QUERY, 0x33);
    int frames = 0, drops = 0;
    feed_all(p, a, &frames, &drops);
    feed_all(p, b, &frames, &drops);
    CHECK(frames == 1);
    CHECK(drops == 1);
    CHECK(p.dropped_size() == 40);
    CHECK(p.data()[20] == 0x33);
  }
  {  // leading garbage and back-to-back frames
    FrameParser p;
    std::vector<uint8_t> s = {0x00, 0xFF, 0xF4, 0x12, 0xFB};
    auto a = make_response(LEN_ACK, CMD_SET, 0);
    auto b = make_response(0x49, CMD_QUERY, 0x44);
    s.insert(s.end(), a.begin(), a.end());
    s.insert(s.end(), b.begin(), b.end());
    int frames = 0, drops = 0;
    feed_all(p, s, &frames, &drops);
    CHECK(frames == 2);
    CHECK(drops == 0);
  }
  {  // overflow: a frame with no end must not run off the buffer
    FrameParser p;
    std::vector<uint8_t> s = {0xF4, 0xF5};
    for (int i = 0; i < 500; i++)
      s.push_back(0x10);
    int frames = 0, drops = 0;
    feed_all(p, s, &frames, &drops);
    CHECK(frames == 0);
    CHECK(drops == 1);
    CHECK(!p.busy());
    // ...and the parser recovers
    CHECK(feed_all(p, make_response(0x49, CMD_QUERY, 0x11)) == FrameParser::FRAME);
  }
  {  // reset() mid-frame, then a fresh frame
    FrameParser p;
    auto a = make_response(0x49, CMD_QUERY, 0x11);
    a.resize(30);
    feed_all(p, a);
    CHECK(p.busy());
    CHECK(p.reset() == 30);
    CHECK(!p.busy());
    CHECK(feed_all(p, make_response(0x49, CMD_QUERY, 0x11)) == FrameParser::FRAME);
  }
  {  // stuffed F4 straddling the checksum (checksum byte == F4)
    for (uint8_t fill = 0; fill < 0xFF; fill++) {
      FrameParser p;
      auto f = make_response(LEN_ACK, CMD_SET, fill);
      if (feed_all(p, f) != FrameParser::FRAME) {
        failures++;
        printf("FAIL ack with fill %02X\n", fill);
      }
      checks++;
    }
  }
}

int main() {
  test_golden();
  test_command_api();
  test_parser();
  printf("%d checks, %d failures\n", checks, failures);
  return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
