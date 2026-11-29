#pragma once

// Hisense / Aircon International (AEH-W4A1) RS485 protocol: command builder and
// receive-side frame parser.
//
// This header has no ESPHome dependencies so it can be unit tested on a host
// machine (see tests/). Everything here was derived from, and is checked against,
// the 78 frames captured from the original dongle (tests/golden_messages.h).
//
// Frame layout (before byte stuffing):
//
//   F4 F5 | 00 40 LEN | 00 00 01 01 FE 01 00 00 | CMD | body ... | CK_HI CK_LO | F4 FB
//
//   LEN  number of bytes after LEN up to, not including, the checksum
//   CK   16-bit sum of every byte from index 2 to the end of the body
//   Any 0xF4 between the F5 and the trailing F4 FB is sent twice (F4 F4).
//
// Responses from the indoor unit use the same framing with a slightly different
// fixed header (F4 F5 01 40 LEN 01 00 FE 01 01 01 01 00 CMD ...). LEN 0x0B is a
// 20-byte acknowledgement, 0x49 is the 82-byte status frame. Some units send a
// longer 0x97 (160-byte) status frame; its first 82 bytes share the same layout.
//
// Command field encoding: every settable field is written as
//     ((value << 1) | 1) << shift
// The low bit is a "change this field" flag. Fields with a zero flag are left
// alone by the indoor unit, which is what lets one frame change any subset of
// settings.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace esphome {
namespace airconintl {
namespace proto {

static const uint8_t CMD_SET = 0x65;
static const uint8_t CMD_QUERY = 0x66;

static const uint8_t LEN_ACK = 0x0B;          // 20-byte frame
static const size_t STATUS_FRAME_SIZE = 82;   // LEN 0x49, matches sizeof(Device_Status)
static const size_t MIN_FRAME_SIZE = 20;
static const size_t MAX_FRAME_SIZE = 200;     // largest known is 160 (LEN 0x97)

// Values for the fields below.
enum FanSpeed : uint8_t { FAN_AUTO = 0, FAN_QUIET = 1, FAN_LOW = 2, FAN_MEDIUM = 3, FAN_HIGH = 4 };
enum Mode : uint8_t { MODE_FAN = 0, MODE_HEAT = 1, MODE_COOL = 2, MODE_DRY = 3 };

enum Field : uint8_t {
  FIELD_FAN,      // FanSpeed
  FIELD_SLEEP,    // 0 = off, 1..4 = sleep curve
  FIELD_POWER,    // 0 = off, 1 = on
  FIELD_MODE,     // Mode
  FIELD_TEMP,     // setpoint in whatever unit the indoor unit is set to
  FIELD_UNIT_F,   // display/setpoint unit: 0 = C, 1 = F
  FIELD_U23_2,    // unknown; set to 0 by almost every captured command
  FIELD_U24_0,    // unknown; only in the captured power-off frame
  FIELD_U29_0,    // unknown; only in the captured power-off frame
  FIELD_U31_0,    // unknown; sent with vertical swing changes
  FIELD_U31_4,    // unknown; sent with mode changes
  FIELD_U32_0,    // unknown; sent with mode changes and power off
  FIELD_H_SWING,  // 0 = fixed, 1 = swing
  FIELD_V_SWING,  // 0 = fixed, 1 = swing
  FIELD_U33_0,    // unknown; only in the captured power-off frame
  FIELD_TURBO,
  FIELD_ECO,
  FIELD_U33_6,    // unknown; power off and turbo frames
  FIELD_U35_0,    // unknown; only in the captured power-off frame
  FIELD_QUIET,    // paired with FAN_QUIET
  FIELD_DISPLAY,  // front panel display
  FIELD_U37_2,    // unknown; sent with horizontal swing changes
  FIELD_U37_4,    // unknown; sent with horizontal swing changes
  FIELD_COUNT,
};

struct FieldPos {
  uint8_t index;  // byte index in the unstuffed frame
  uint8_t shift;  // bit position of the change flag
};

static const FieldPos FIELD_POS[FIELD_COUNT] = {
    {16, 0},  // FAN
    {17, 0},  // SLEEP
    {18, 2},  // POWER
    {18, 4},  // MODE
    {19, 0},  // TEMP
    {23, 0},  // UNIT_F
    {23, 2},  // U23_2
    {24, 0},  // U24_0
    {29, 0},  // U29_0
    {31, 0},  // U31_0
    {31, 4},  // U31_4
    {32, 0},  // U32_0
    {32, 4},  // H_SWING
    {32, 6},  // V_SWING
    {33, 0},  // U33_0
    {33, 2},  // TURBO
    {33, 4},  // ECO
    {33, 6},  // U33_6
    {35, 0},  // U35_0
    {35, 4},  // QUIET
    {36, 6},  // DISPLAY
    {37, 2},  // U37_2
    {37, 4},  // U37_4
};

// Width of each field's value in bits, so a bad value can't spill into the
// neighbouring field.
static inline uint8_t field_value_bits(Field f) {
  switch (f) {
    case FIELD_FAN:
    case FIELD_SLEEP:
    case FIELD_TEMP:
      return 7;
    case FIELD_MODE:
      return 3;
    default:
      return 1;
  }
}

static const size_t SET_BODY_LEN = 32;    // bytes after CMD in a 0x65 frame
static const size_t QUERY_BODY_LEN = 3;   // bytes after CMD in a 0x66 frame

// Appends `raw` (an unstuffed frame starting with F4 F5 and ending just before
// the trailing F4 FB) to `out` with byte stuffing applied, then the footer.
static inline void stuff_and_terminate(const uint8_t *raw, size_t len, std::vector<uint8_t> &out) {
  out.reserve(out.size() + len + 8);
  out.push_back(raw[0]);
  out.push_back(raw[1]);
  for (size_t i = 2; i < len; i++) {
    out.push_back(raw[i]);
    if (raw[i] == 0xF4)
      out.push_back(0xF4);
  }
  out.push_back(0xF4);
  out.push_back(0xFB);
}

static inline std::vector<uint8_t> build_frame(uint8_t cmd, const uint8_t *body, size_t body_len) {
  static const uint8_t PREFIX[] = {0xF4, 0xF5, 0x00, 0x40, 0x00, 0x00, 0x00,
                                   0x01, 0x01, 0xFE, 0x01, 0x00, 0x00};
  uint8_t raw[sizeof(PREFIX) + 1 + SET_BODY_LEN + 2];
  const size_t n = sizeof(PREFIX) + 1 + body_len;  // through end of body
  memcpy(raw, PREFIX, sizeof(PREFIX));
  raw[sizeof(PREFIX)] = cmd;
  memcpy(raw + sizeof(PREFIX) + 1, body, body_len);
  raw[4] = static_cast<uint8_t>(n - 5);  // bytes after LEN
  uint16_t ck = 0;
  for (size_t i = 2; i < n; i++)
    ck += raw[i];
  raw[n] = ck >> 8;
  raw[n + 1] = ck & 0xFF;
  std::vector<uint8_t> out;
  stuff_and_terminate(raw, n + 2, out);
  return out;
}

static inline std::vector<uint8_t> build_query() {
  const uint8_t body[QUERY_BODY_LEN] = {0, 0, 0};
  return build_frame(CMD_QUERY, body, QUERY_BODY_LEN);
}

// A set command: any subset of fields. Unset fields are sent with a zero change
// flag, so the indoor unit leaves them alone.
class Command {
 public:
  // Returns false (and changes nothing) if the value doesn't fit the field.
  bool set(Field f, uint8_t value) {
    if (f >= FIELD_COUNT || value >= (1u << field_value_bits(f)))
      return false;
    values_[f] = value;
    present_ |= (1ul << f);
    return true;
  }
  bool has(Field f) const { return f < FIELD_COUNT && (present_ & (1ul << f)); }
  uint8_t get(Field f) const { return values_[f]; }
  bool empty() const { return present_ == 0; }
  void clear() { present_ = 0; }

  // Fields set in `other` override the ones here.
  void merge(const Command &other) {
    for (uint8_t f = 0; f < FIELD_COUNT; f++) {
      if (other.has(static_cast<Field>(f)))
        set(static_cast<Field>(f), other.values_[f]);
    }
  }

  std::vector<uint8_t> frame() const {
    // Body occupies frame bytes 14..45; FIELD_POS indexes are frame indexes.
    uint8_t body[SET_BODY_LEN] = {0};
    for (uint8_t f = 0; f < FIELD_COUNT; f++) {
      if (!has(static_cast<Field>(f)))
        continue;
      const FieldPos &p = FIELD_POS[f];
      body[p.index - 14] |= static_cast<uint8_t>(((values_[f] << 1) | 1) << p.shift);
    }
    return build_frame(CMD_SET, body, SET_BODY_LEN);
  }

 private:
  uint32_t present_{0};
  uint8_t values_[FIELD_COUNT]{};
};

// Receive-side parser. Feed it one byte at a time; it handles byte stuffing,
// resynchronises on every F4 F5, and validates the fixed header, the length
// byte and the checksum. It never allocates.
class FrameParser {
 public:
  enum Result { NONE, FRAME, DROPPED };

  Result feed(uint8_t input) {
    if (esc_) {
      esc_ = false;
      if (input == 0xF5) {  // start of frame: always (re)start here
        Result r = NONE;
        if (in_frame_ && len_ > 2)
          r = drop_("SOF mid-frame");
        len_ = 0;
        buf_[len_++] = 0xF4;
        buf_[len_++] = 0xF5;
        in_frame_ = true;
        return r;
      }
      if (input == 0xF4) {  // stuffed literal F4
        return in_frame_ ? push_(0xF4) : NONE;
      }
      if (input == 0xFB) {  // end of frame
        if (!in_frame_)
          return NONE;
        Result r = push_(0xF4);
        if (r != NONE)
          return r;
        r = push_(0xFB);
        if (r != NONE)
          return r;
        in_frame_ = false;
        return validate_();
      }
      // A lone F4 followed by ordinary data: treat the F4 as data.
      if (in_frame_) {
        Result r = push_(0xF4);
        if (r != NONE)
          return r;
      }
    } else if (input == 0xF4) {
      esc_ = true;
      return NONE;
    }
    return in_frame_ ? push_(input) : NONE;
  }

  // Abandon a partial frame (for example after a long gap on the bus).
  // Returns the number of bytes thrown away.
  size_t reset() {
    size_t n = in_frame_ ? len_ : 0;
    in_frame_ = false;
    esc_ = false;
    len_ = 0;
    return n;
  }

  bool busy() const { return in_frame_ || esc_; }

  // After FRAME: the frame. After DROPPED: the bytes collected so far (for a
  // "SOF mid-frame" drop that is the start of the new frame).
  const uint8_t *data() const { return buf_; }
  size_t size() const { return len_; }
  const char *error() const { return error_; }
  // Number of bytes in the frame that was dropped by the last DROPPED result.
  size_t dropped_size() const { return dropped_size_; }
  // True if the last DROPPED result was our own frame echoed back. That's
  // normal on some adapters and not an error.
  bool dropped_echo() const { return echo_; }

 private:
  Result push_(uint8_t b) {
    if (len_ >= MAX_FRAME_SIZE)
      return drop_("RX frame overflow");
    buf_[len_++] = b;
    return NONE;
  }

  Result drop_(const char *why) {
    echo_ = false;
    error_ = why;
    dropped_size_ = len_;
    in_frame_ = false;
    return DROPPED;
  }

  Result validate_() {
    static const uint8_t HDR[16] = {0xF4, 0xF5, 0x01, 0x40, 0x00, 0x01, 0x00, 0xFE,
                                    0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x01};
    const size_t n = len_;
    // Our own transmissions (header 00 40 ...) come back on RS485 adapters
    // that don't disable their receiver while sending.
    if (n >= 4 && buf_[2] == 0x00 && buf_[3] == 0x40) {
      Result r = drop_("Echo of our own frame");
      echo_ = true;
      return r;
    }
    if (n < MIN_FRAME_SIZE)
      return drop_("Runt frame");
    if (n != static_cast<size_t>(buf_[4]) + 9)
      return drop_("Length mismatch");
    for (size_t i = 0; i < 16; i++) {
      if (i == 4)
        continue;
      if (i == 13) {
        if (buf_[i] != CMD_SET && buf_[i] != CMD_QUERY)
          return drop_("Unknown command byte");
        continue;
      }
      if (buf_[i] != HDR[i])
        return drop_("Header mismatch");
    }
    uint16_t sum = 0;
    for (size_t i = 2; i < n - 4; i++)
      sum += buf_[i];
    const uint16_t rx = (buf_[n - 4] << 8) | buf_[n - 3];
    if (sum != rx)
      return drop_("Checksum mismatch");
    error_ = nullptr;
    return FRAME;
  }

  uint8_t buf_[MAX_FRAME_SIZE];
  size_t len_{0};
  bool in_frame_{false};
  bool esc_{false};
  const char *error_{nullptr};
  size_t dropped_size_{0};
  bool echo_{false};
};

}  // namespace proto
}  // namespace airconintl
}  // namespace esphome
