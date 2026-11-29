#pragma once

#include "esphome/core/component.h"
#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/climate/climate.h"
#include "esphome/components/sensor/sensor.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>

#include "protocol.h"
#include "device_status.h"

namespace esphome {
namespace airconintl {

static const char *const TAG = "aircon_climate";

class AirconClimate : public PollingComponent, public climate::Climate, public uart::UARTDevice {
 public:
  // ---- Timing. These favour reliability over speed. ----
  // Minimum time between the start of two transmissions. Carried over from the
  // original implementation, which settled on 1.5 s empirically.
  static const uint32_t MIN_SEND_INTERVAL_MS = 1500;
  // How long to wait for any valid frame back after sending.
  static const uint32_t RESPONSE_TIMEOUT_MS = 3000;
  // Don't start transmitting until the bus has been quiet this long.
  static const uint32_t BUS_QUIET_MS = 20;
  // Drop a partial frame only after this long with *no bytes waiting*. This is
  // measured while the RX buffer is empty, so a slow loop() can't trigger it.
  static const uint32_t RX_STALL_MS = 500;
  // Set commands are retried; status requests are not (the next poll retries).
  static const uint8_t MAX_SET_ATTEMPTS = 3;
  // A status request is retried once if its reply arrives corrupted or not at all.
  static const uint8_t MAX_QUERY_ATTEMPTS = 2;
  static const size_t MAX_QUEUE = 12;
  // Most bytes to process per loop() call, so a babbling bus can't starve
  // WiFi on an ESP8266. 256 bytes is ~270 ms of traffic at 9600 baud.
  static const size_t RX_BYTES_PER_LOOP = 256;

  AirconClimate() {
    this->mode = climate::CLIMATE_MODE_OFF;
    this->fan_mode = climate::CLIMATE_FAN_AUTO;
    this->swing_mode = climate::CLIMATE_SWING_OFF;
    this->preset = climate::CLIMATE_PRESET_NONE;
    this->target_temperature = 22.0f;
  }

  void set_temperature_unit(const std::string &unit) { this->fahrenheit_ = (unit == "F"); }
  void set_combine_commands(bool combine) { this->combine_commands_ = combine; }
  void set_receiver_always_on(bool on) { this->receiver_always_on_ = on; }
  void set_compressor_frequency_sensor(sensor::Sensor *s) { this->compressor_frequency_ = s; }
  void set_compressor_frequency_setting_sensor(sensor::Sensor *s) { this->compressor_frequency_setting_ = s; }
  void set_compressor_frequency_send_sensor(sensor::Sensor *s) { this->compressor_frequency_send_ = s; }
  void set_outdoor_temperature_sensor(sensor::Sensor *s) { this->outdoor_temperature_ = s; }
  void set_outdoor_condenser_temperature_sensor(sensor::Sensor *s) { this->outdoor_condenser_temperature_ = s; }
  void set_compressor_exhaust_temperature_sensor(sensor::Sensor *s) { this->compressor_exhaust_temperature_ = s; }
  void set_target_exhaust_temperature_sensor(sensor::Sensor *s) { this->target_exhaust_temperature_ = s; }
  void set_indoor_pipe_temperature_sensor(sensor::Sensor *s) { this->indoor_pipe_temperature_ = s; }
  void set_indoor_humidity_setting_sensor(sensor::Sensor *s) { this->indoor_humidity_setting_ = s; }
  void set_indoor_humidity_status_sensor(sensor::Sensor *s) { this->indoor_humidity_status_ = s; }
  void set_re_pin(GPIOPin *pin) { this->re_pin_ = pin; }
  void set_de_pin(GPIOPin *pin) { this->de_pin_ = pin; }

  float get_setup_priority() const override { return setup_priority::DATA; }

  void dump_config() override {
    ESP_LOGCONFIG(TAG, "Aircon International / Hisense climate:");
    ESP_LOGCONFIG(TAG, "  Temperature unit: %s", this->fahrenheit_ ? "F" : "C");
    ESP_LOGCONFIG(TAG, "  Combine commands: %s", YESNO(this->combine_commands_));
    ESP_LOGCONFIG(TAG, "  Receiver always on: %s", YESNO(this->receiver_always_on_));
    LOG_PIN("  RE pin: ", this->re_pin_);
    LOG_PIN("  DE pin: ", this->de_pin_);
    LOG_UPDATE_INTERVAL(this);
  }

  void setup() override {
    // Idle state is receive: driver off (DE low), receiver on (/RE low).
    if (this->re_pin_ != nullptr) {
      this->re_pin_->setup();
      this->re_pin_->digital_write(false);
    }
    if (this->de_pin_ != nullptr) {
      this->de_pin_->setup();
      this->de_pin_->digital_write(false);
    }
    uint8_t junk;
    while (this->available())
      this->read_byte(&junk);

    // Make sure the indoor unit uses the same unit we encode setpoints in.
    // A setpoint byte is interpreted in the unit's current unit, so a mismatch
    // would turn 72 (F) into 72 (C).
    proto::Command unit;
    unit.set(proto::FIELD_UNIT_F, this->fahrenheit_ ? 1 : 0);
    unit.set(proto::FIELD_U23_2, 0);
    this->enqueue_set_(unit);
    this->enqueue_query_();
  }

  void loop() override {
    bool got_bytes = false;
    size_t budget = RX_BYTES_PER_LOOP;
    uint8_t byte;
    while (budget-- > 0 && this->available() && this->read_byte(&byte)) {
      got_bytes = true;
      switch (this->parser_.feed(byte)) {
        case proto::FrameParser::FRAME:
          this->handle_frame_(this->parser_.data(), this->parser_.size());
          break;
        case proto::FrameParser::DROPPED:
          if (this->parser_.dropped_echo()) {
            ESP_LOGV(TAG, "Ignored echo of our own frame");
            break;
          }
          this->rx_errors_++;
          ESP_LOGW(TAG, "%s; dropped %u-byte frame (LEN byte says %u), %u ms after last TX", this->parser_.error(),
                   (unsigned) this->parser_.dropped_size(),
                   this->parser_.dropped_size() > 4 ? (unsigned) this->parser_.data()[4] + 9 : 0u,
                   (unsigned) (millis() - this->last_tx_ms_));
          if (this->parser_.dropped_size() == this->parser_.size()) {
            ESP_LOGW(TAG, "  %s", hex_(this->parser_.data(), this->parser_.size()).c_str());
          }
          // After "SOF mid-frame" the frame now starting may be the real reply.
          if (!this->parser_.busy())
            this->reply_failed_("Corrupted reply");
          break;
        default:
          break;
      }
    }
    const uint32_t now = millis();
    if (got_bytes) {
      this->last_rx_ms_ = now;
    } else if (this->parser_.busy() && now - this->last_rx_ms_ > RX_STALL_MS) {
      const size_t n = this->parser_.reset();
      (void) n;  // only used by the log line, which may be compiled out
      this->rx_errors_++;
      ESP_LOGW(TAG, "RX stalled mid-frame; discarded %u bytes", (unsigned) n);
      this->reply_failed_("Incomplete reply");
    }
    this->service_queue_(now);

    if (now - this->stats_ms_ >= 60000) {
      this->stats_ms_ = now;
      ESP_LOGI(TAG, "Last 60 s: %u frames OK, %u RX errors, %u timeouts, %u TX", (unsigned) this->rx_ok_,
               (unsigned) this->rx_errors_, (unsigned) this->timeouts_, (unsigned) this->tx_count_);
      this->rx_ok_ = this->rx_errors_ = this->timeouts_ = this->tx_count_ = 0;
    }
  }

  void update() override { this->enqueue_query_(); }

  void control(const climate::ClimateCall &call) override {
    // Each group is one logical change. With combine_commands (default) they are
    // merged into a single frame; otherwise each goes out as its own frame.
    std::vector<proto::Command> groups;

    const auto &req_mode = call.get_mode();
    const auto &req_temp = call.get_target_temperature();
    const auto &req_fan = call.get_fan_mode();
    const auto &req_swing = call.get_swing_mode();
    const auto &req_preset = call.get_preset();

    this->remember_mode_temp_();

    if (req_mode.has_value() && *req_mode == climate::CLIMATE_MODE_OFF) {
      // Power off goes out exactly as the original dongle sent it, on its own.
      proto::Command off;
      off.set(proto::FIELD_POWER, 0);
      off.set(proto::FIELD_U23_2, 0);
      for (auto f : {proto::FIELD_SLEEP, proto::FIELD_U24_0, proto::FIELD_U29_0, proto::FIELD_U32_0,
                     proto::FIELD_U33_0, proto::FIELD_TURBO, proto::FIELD_ECO, proto::FIELD_U33_6,
                     proto::FIELD_U35_0})
        off.set(f, 0);
      this->enqueue_set_(off, /*allow_merge=*/false);
      this->mode = climate::CLIMATE_MODE_OFF;
      this->action = climate::CLIMATE_ACTION_OFF;
      if (req_temp.has_value())
        this->target_temperature = *req_temp;
      this->publish_state();
      return;
    }

    if (req_mode.has_value()) {
      const climate::ClimateMode md = *req_mode;
      uint8_t unit_mode;
      if (!climate_mode_to_unit_(md, &unit_mode)) {
        ESP_LOGW(TAG, "Unsupported mode %s", LOG_STR_ARG(climate::climate_mode_to_string(md)));
      } else {
        if (this->mode == climate::CLIMATE_MODE_OFF) {
          proto::Command on;
          on.set(proto::FIELD_POWER, 1);
          on.set(proto::FIELD_U23_2, 0);
          groups.push_back(on);
        }
        // The indoor unit keeps its own setpoint per mode, so always send the
        // setpoint along with the mode or it jumps to whatever it last had.
        float temp = req_temp.has_value() ? *req_temp : this->remembered_temp_for_(md);
        proto::Command c;
        c.set(proto::FIELD_MODE, unit_mode);
        c.set(proto::FIELD_U31_4, 0);  // the original dongle always sent these
        c.set(proto::FIELD_U32_0, 0);  // two with a mode change
        c.set(proto::FIELD_U23_2, 0);
        this->set_temp_field_(c, temp);
        groups.push_back(c);
        this->mode = md;
        this->target_temperature = temp;
      }
    } else if (req_temp.has_value()) {
      proto::Command c;
      c.set(proto::FIELD_U23_2, 0);
      this->set_temp_field_(c, *req_temp);
      groups.push_back(c);
      this->target_temperature = *req_temp;
    }

    bool preset_changes_turbo = req_preset.has_value();
    if (req_fan.has_value()) {
      uint8_t speed;
      if (!climate_fan_to_unit_(*req_fan, &speed)) {
        ESP_LOGW(TAG, "Unsupported fan mode");
      } else {
        proto::Command c;
        c.set(proto::FIELD_FAN, speed);
        c.set(proto::FIELD_QUIET, speed == proto::FAN_QUIET ? 1 : 0);
        c.set(proto::FIELD_U23_2, 0);
        // Picking a fan speed cancels turbo, as the original dongle did,
        // unless this same call also sets a preset.
        if (!preset_changes_turbo) {
          c.set(proto::FIELD_TURBO, 0);
          if (this->preset == climate::CLIMATE_PRESET_BOOST)
            this->preset = climate::CLIMATE_PRESET_NONE;
        }
        groups.push_back(c);
        this->fan_mode = *req_fan;
      }
    }

    if (req_swing.has_value()) {
      const climate::ClimateSwingMode sm = *req_swing;
      const bool v = sm == climate::CLIMATE_SWING_VERTICAL || sm == climate::CLIMATE_SWING_BOTH;
      const bool h = sm == climate::CLIMATE_SWING_HORIZONTAL || sm == climate::CLIMATE_SWING_BOTH;
      proto::Command c;
      c.set(proto::FIELD_V_SWING, v ? 1 : 0);
      c.set(proto::FIELD_U31_0, 0);
      c.set(proto::FIELD_H_SWING, h ? 1 : 0);
      c.set(proto::FIELD_U37_2, 0);
      c.set(proto::FIELD_U37_4, 0);
      c.set(proto::FIELD_U23_2, 0);
      groups.push_back(c);
      this->swing_mode = sm;
    }

    if (req_preset.has_value()) {
      const climate::ClimatePreset p = *req_preset;
      proto::Command c;
      c.set(proto::FIELD_TURBO, p == climate::CLIMATE_PRESET_BOOST ? 1 : 0);
      c.set(proto::FIELD_ECO, p == climate::CLIMATE_PRESET_ECO ? 1 : 0);
      c.set(proto::FIELD_SLEEP, p == climate::CLIMATE_PRESET_SLEEP ? 1 : 0);
      c.set(proto::FIELD_U33_6, 0);
      c.set(proto::FIELD_U23_2, 0);
      groups.push_back(c);
      this->preset = p;
    }

    if (this->combine_commands_) {
      proto::Command all;
      for (auto &g : groups)
        all.merge(g);
      if (!all.empty())
        this->enqueue_set_(all);
    } else {
      for (auto &g : groups)
        this->enqueue_set_(g, /*allow_merge=*/false);
    }

    this->publish_state();
  }

  climate::ClimateTraits traits() override {
    auto traits = climate::ClimateTraits();
    traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE);
    traits.add_feature_flags(climate::CLIMATE_SUPPORTS_ACTION);
    traits.set_visual_min_temperature(16);
    traits.set_visual_max_temperature(32);
    traits.set_visual_temperature_step(1);
    traits.set_supported_modes({
        climate::CLIMATE_MODE_OFF,
        climate::CLIMATE_MODE_COOL,
        climate::CLIMATE_MODE_HEAT,
        climate::CLIMATE_MODE_FAN_ONLY,
        climate::CLIMATE_MODE_DRY,
    });
    traits.set_supported_swing_modes({
        climate::CLIMATE_SWING_OFF,
        climate::CLIMATE_SWING_BOTH,
        climate::CLIMATE_SWING_VERTICAL,
        climate::CLIMATE_SWING_HORIZONTAL,
    });
    traits.set_supported_fan_modes({
        climate::CLIMATE_FAN_AUTO,
        climate::CLIMATE_FAN_LOW,
        climate::CLIMATE_FAN_MEDIUM,
        climate::CLIMATE_FAN_HIGH,
        climate::CLIMATE_FAN_QUIET,
    });
    traits.set_supported_presets({
        climate::CLIMATE_PRESET_NONE,
        climate::CLIMATE_PRESET_BOOST,
        climate::CLIMATE_PRESET_ECO,
        climate::CLIMATE_PRESET_SLEEP,
    });
    return traits;
  }

 protected:
  struct Pending {
    bool query;
    proto::Command cmd;  // unused for queries
    uint8_t attempts;
  };

  // ---------------- Send queue ----------------

  bool set_pending_() const {
    for (auto &p : this->queue_)
      if (!p.query)
        return true;
    return false;
  }

  // Index of the first entry that hasn't been transmitted yet.
  size_t first_unsent_() const { return this->awaiting_ ? 1 : 0; }

  void enqueue_query_() {
    for (size_t i = this->first_unsent_(); i < this->queue_.size(); i++)
      if (this->queue_[i].query)
        return;  // one queued status request is enough
    if (this->queue_.size() >= MAX_QUEUE) {
      ESP_LOGW(TAG, "Send queue full; skipping status request");
      return;
    }
    this->queue_.push_back({true, proto::Command(), 0});
  }

  void enqueue_set_(const proto::Command &cmd, bool allow_merge = true) {
    if (cmd.empty())
      return;
    const size_t start = this->first_unsent_();
    // Set commands go ahead of any queued status request, so a status reply
    // can't report the old state right after the user changed something.
    size_t pos = this->queue_.size();
    for (size_t i = start; i < this->queue_.size(); i++) {
      if (this->queue_[i].query) {
        pos = i;
        break;
      }
    }
    // Coalesce with the previous unsent set command (for example while a
    // slider is being dragged). Power changes are never merged.
    if (allow_merge && this->combine_commands_ && pos > start) {
      Pending &prev = this->queue_[pos - 1];
      if (!prev.query && !prev.cmd.has(proto::FIELD_POWER) && !cmd.has(proto::FIELD_POWER)) {
        prev.cmd.merge(cmd);
        ESP_LOGD(TAG, "Merged into queued command: %s", describe_(prev.cmd).c_str());
        return;
      }
    }
    if (this->queue_.size() >= MAX_QUEUE) {
      // Make room by dropping a queued status request if there is one.
      bool made_room = false;
      for (size_t i = start; i < this->queue_.size(); i++) {
        if (this->queue_[i].query) {
          this->queue_.erase(this->queue_.begin() + i);
          if (i < pos)
            pos--;
          made_room = true;
          break;
        }
      }
      if (!made_room) {
        ESP_LOGE(TAG, "Send queue full; dropping command: %s", describe_(cmd).c_str());
        return;
      }
    }
    ESP_LOGD(TAG, "Queued command: %s", describe_(cmd).c_str());
    this->queue_.insert(this->queue_.begin() + pos, Pending{false, cmd, 0});
  }

  void service_queue_(uint32_t now) {
    if (this->awaiting_) {
      if (now - this->sent_ms_ >= RESPONSE_TIMEOUT_MS) {
        this->timeouts_++;
        this->reply_failed_("No response");
      }
      return;
    }
    if (this->queue_.empty())
      return;
    if (now - this->last_tx_ms_ < MIN_SEND_INTERVAL_MS)
      return;
    if (now - this->last_rx_ms_ < BUS_QUIET_MS || this->parser_.busy() || this->available())
      return;

    Pending &p = this->queue_.front();
    p.attempts++;
    if (p.query) {
      ESP_LOGV(TAG, "Sending status request");
      this->transmit_(proto::build_query());
    } else {
      ESP_LOGD(TAG, "Sending: %s", describe_(p.cmd).c_str());
      this->transmit_(p.cmd.frame());
    }
    this->awaiting_ = true;
    this->tx_count_++;
    this->sent_ms_ = millis();
    this->last_tx_ms_ = this->sent_ms_;
  }

  // The request in flight got no usable reply: retry it, or give up after the
  // attempt limit. Called on timeout and as soon as a corrupted reply arrives,
  // so a corrupted reply doesn't cost a full timeout.
  void reply_failed_(const char *why) {
    (void) why;  // only used by log lines, which may be compiled out
    if (!this->awaiting_)
      return;
    Pending &p = this->queue_.front();
    this->awaiting_ = false;
    const uint8_t max = p.query ? MAX_QUERY_ATTEMPTS : MAX_SET_ATTEMPTS;
    if (p.attempts < max) {
      if (p.query) {
        ESP_LOGD(TAG, "%s to status request; retrying", why);
      } else {
        ESP_LOGW(TAG, "%s (attempt %u of %u); retrying: %s", why, (unsigned) p.attempts, (unsigned) max,
                 describe_(p.cmd).c_str());
      }
      return;
    }
    if (p.query) {
      ESP_LOGW(TAG, "%s to status request after %u attempts", why, (unsigned) p.attempts);
      this->queue_.pop_front();
    } else {
      ESP_LOGE(TAG, "%s after %u attempts; giving up on: %s", why, (unsigned) p.attempts, describe_(p.cmd).c_str());
      this->queue_.pop_front();
      // Our optimistic state may now be wrong; get the real state.
      this->enqueue_query_();
    }
  }

  void transmit_(const std::vector<uint8_t> &frame) {
    ESP_LOGV(TAG, "TX %s", hex_(frame.data(), frame.size()).c_str());
    if (this->de_pin_ != nullptr)
      this->de_pin_->digital_write(true);
    // With receiver_always_on we hear our own frame; the parser recognises
    // and ignores the echo.
    if (this->re_pin_ != nullptr && !this->receiver_always_on_)
      this->re_pin_->digital_write(true);
    this->write_array(frame.data(), frame.size());
    this->flush();  // blocks until the last byte is on the wire
    if (this->de_pin_ != nullptr)
      this->de_pin_->digital_write(false);
    if (this->re_pin_ != nullptr)
      this->re_pin_->digital_write(false);
  }

  // ---------------- Receive ----------------

  void handle_frame_(const uint8_t *data, size_t len) {
    this->rx_ok_++;
    ESP_LOGV(TAG, "RX %u bytes, LEN 0x%02X, %u ms after TX", (unsigned) len, data[4],
             (unsigned) (millis() - this->last_tx_ms_));
    bool response_to_set = false;
    if (this->awaiting_) {
      // The unit only talks when spoken to, so any valid frame answers the
      // request in flight.
      response_to_set = !this->queue_.front().query;
      this->queue_.pop_front();
      this->awaiting_ = false;
      if (response_to_set)
        this->enqueue_query_();  // confirm the change promptly
    }
    if (data[13] == proto::CMD_QUERY && len >= sizeof(Device_Status)) {
      // A reply to a set command, or one received while set commands are still
      // queued, may describe the state from before the change, so it only
      // updates the sensors, not the climate entity.
      this->handle_status_(data, !response_to_set && !this->set_pending_());
    }
  }

  void handle_status_(const uint8_t *data, bool apply_climate_state) {
    // Long (0x97) status frames share the first 82 bytes with the normal one.
    memcpy(&this->status_, data, sizeof(Device_Status));
    const Device_Status &s = this->status_;

    ESP_LOGV(TAG,
             "status: wind=%u sleep=%u run=%u mode=%u set=%u room=%u pipe=%u hum=%d/%d "
             "unitF=%u efficient=%u low_power=%u mute=%u display=%u lr=%u ud=%u",
             s.wind_status, s.sleep_status, s.run_status, s.mode_status, s.indoor_temperature_setting,
             s.indoor_temperature_status, s.indoor_pipe_temperature, s.indoor_humidity_setting,
             s.indoor_humidity_status, s.temperature_Fahrenheit, s.efficient, s.low_power, s.mute,
             s.display_led, s.left_right, s.up_down);
    ESP_LOGV(TAG, "compressor: freq=%u set=%u send=%u out=%d cond=%d exh=%d exh_tgt=%d", s.compressor_frequency,
             s.compressor_frequency_setting, s.compressor_frequency_send, s.outdoor_temperature,
             s.outdoor_condenser_temperature, s.compressor_exhaust_temperature, s.target_exhaust_temperature);

    set_sensor_(this->compressor_frequency_, s.compressor_frequency);
    set_sensor_(this->compressor_frequency_setting_, s.compressor_frequency_setting);
    set_sensor_(this->compressor_frequency_send_, s.compressor_frequency_send);
    set_sensor_(this->outdoor_temperature_, s.outdoor_temperature);
    set_sensor_(this->outdoor_condenser_temperature_, s.outdoor_condenser_temperature);
    set_sensor_(this->compressor_exhaust_temperature_, s.compressor_exhaust_temperature);
    set_sensor_(this->target_exhaust_temperature_, s.target_exhaust_temperature);
    set_sensor_(this->indoor_pipe_temperature_, s.indoor_pipe_temperature);
    set_sensor_(this->indoor_humidity_setting_, s.indoor_humidity_setting);
    set_sensor_(this->indoor_humidity_status_, s.indoor_humidity_status);

    if (!apply_climate_state) {
      ESP_LOGV(TAG, "Status not applied to climate state (command pending)");
      return;
    }

    const auto old_mode = this->mode;
    const auto old_action = this->action;
    const auto old_fan = this->fan_mode;
    const auto old_swing = this->swing_mode;
    const float old_target = this->target_temperature;
    const float old_current = this->current_temperature;

    // Room temperature follows the unit's display unit. The setpoint doesn't
    // always: some units report it in Celsius even in Fahrenheit mode (24 for
    // 75F), others in Fahrenheit. The valid ranges don't overlap, so decode it
    // by range.
    float tgt = setpoint_to_celsius_(s.indoor_temperature_setting);
    float cur = this->from_unit_temp_(s.indoor_temperature_status);
    if (!std::isnan(tgt))
      this->target_temperature = tgt;
    if (cur > 1 && cur < 49)
      this->current_temperature = cur;

    const bool comp_running = s.compressor_frequency > 0;
    if (s.run_status == 0) {
      this->mode = climate::CLIMATE_MODE_OFF;
      this->action = climate::CLIMATE_ACTION_OFF;
    } else {
      switch (s.mode_status) {
        case proto::MODE_FAN:
          this->mode = climate::CLIMATE_MODE_FAN_ONLY;
          this->action = climate::CLIMATE_ACTION_FAN;
          break;
        case proto::MODE_HEAT:
          this->mode = climate::CLIMATE_MODE_HEAT;
          this->action = comp_running ? climate::CLIMATE_ACTION_HEATING : climate::CLIMATE_ACTION_IDLE;
          break;
        case proto::MODE_COOL:
          this->mode = climate::CLIMATE_MODE_COOL;
          this->action = comp_running ? climate::CLIMATE_ACTION_COOLING : climate::CLIMATE_ACTION_IDLE;
          break;
        case proto::MODE_DRY:
          this->mode = climate::CLIMATE_MODE_DRY;
          this->action = comp_running ? climate::CLIMATE_ACTION_DRYING : climate::CLIMATE_ACTION_IDLE;
          break;
        default:
          ESP_LOGW(TAG, "Unknown mode_status %u; leaving mode unchanged", s.mode_status);
          break;
      }
    }

    switch (s.wind_status) {
      case 0:
        this->fan_mode = climate::CLIMATE_FAN_AUTO;
        break;
      case 2:
        this->fan_mode = climate::CLIMATE_FAN_QUIET;
        break;
      case 10:
        this->fan_mode = climate::CLIMATE_FAN_LOW;
        break;
      case 14:
        this->fan_mode = climate::CLIMATE_FAN_MEDIUM;
        break;
      case 18:
        this->fan_mode = climate::CLIMATE_FAN_HIGH;
        break;
      default:
        ESP_LOGV(TAG, "Unrecognised wind_status %u; leaving fan mode unchanged", s.wind_status);
        break;
    }

    if (s.left_right && s.up_down)
      this->swing_mode = climate::CLIMATE_SWING_BOTH;
    else if (s.left_right)
      this->swing_mode = climate::CLIMATE_SWING_HORIZONTAL;
    else if (s.up_down)
      this->swing_mode = climate::CLIMATE_SWING_VERTICAL;
    else
      this->swing_mode = climate::CLIMATE_SWING_OFF;

    this->remember_mode_temp_();

    const bool same_current = (std::isnan(old_current) && std::isnan(this->current_temperature)) ||
                              old_current == this->current_temperature;
    if (!this->published_once_ || old_mode != this->mode || old_action != this->action ||
        old_fan != this->fan_mode || old_swing != this->swing_mode || old_target != this->target_temperature ||
        !same_current) {
      this->published_once_ = true;
      this->publish_state();
    }
  }

  // ---------------- Helpers ----------------

  static bool climate_mode_to_unit_(climate::ClimateMode m, uint8_t *out) {
    switch (m) {
      case climate::CLIMATE_MODE_COOL:
        *out = proto::MODE_COOL;
        return true;
      case climate::CLIMATE_MODE_HEAT:
        *out = proto::MODE_HEAT;
        return true;
      case climate::CLIMATE_MODE_FAN_ONLY:
        *out = proto::MODE_FAN;
        return true;
      case climate::CLIMATE_MODE_DRY:
        *out = proto::MODE_DRY;
        return true;
      default:
        return false;
    }
  }

  static bool climate_fan_to_unit_(climate::ClimateFanMode f, uint8_t *out) {
    switch (f) {
      case climate::CLIMATE_FAN_AUTO:
        *out = proto::FAN_AUTO;
        return true;
      case climate::CLIMATE_FAN_QUIET:
        *out = proto::FAN_QUIET;
        return true;
      case climate::CLIMATE_FAN_LOW:
        *out = proto::FAN_LOW;
        return true;
      case climate::CLIMATE_FAN_MEDIUM:
        *out = proto::FAN_MEDIUM;
        return true;
      case climate::CLIMATE_FAN_HIGH:
        *out = proto::FAN_HIGH;
        return true;
      default:
        return false;
    }
  }

  // Setpoint byte for a Celsius target, in the unit's configured unit.
  void set_temp_field_(proto::Command &c, float temp_c) const {
    int v;
    if (this->fahrenheit_) {
      v = (int) roundf(temp_c * 1.8f + 32.0f);
      v = v < 61 ? 61 : (v > 90 ? 90 : v);
    } else {
      v = (int) roundf(temp_c);
      v = v < 16 ? 16 : (v > 32 ? 32 : v);
    }
    c.set(proto::FIELD_TEMP, (uint8_t) v);
  }

  float from_unit_temp_(uint8_t v) const { return this->fahrenheit_ ? (v - 32) / 1.8f : (float) v; }

  static float setpoint_to_celsius_(uint8_t v) {
    if (v >= 16 && v <= 32)
      return v;
    if (v >= 61 && v <= 90)
      return (v - 32) / 1.8f;
    return NAN;
  }

  // The indoor unit keeps a setpoint per mode; remember ours so switching back
  // to a mode restores what the user had.
  void remember_mode_temp_() {
    if (std::isnan(this->target_temperature))
      return;
    if (this->mode == climate::CLIMATE_MODE_COOL)
      this->cool_target_ = this->target_temperature;
    else if (this->mode == climate::CLIMATE_MODE_HEAT)
      this->heat_target_ = this->target_temperature;
  }

  float remembered_temp_for_(climate::ClimateMode m) const {
    if (m == climate::CLIMATE_MODE_COOL && !std::isnan(this->cool_target_))
      return this->cool_target_;
    if (m == climate::CLIMATE_MODE_HEAT && !std::isnan(this->heat_target_))
      return this->heat_target_;
    return this->target_temperature;
  }

  static void set_sensor_(sensor::Sensor *s, float value) {
    if (s != nullptr && (!s->has_state() || s->get_raw_state() != value))
      s->publish_state(value);
  }

  // Local hex dump; ESPHome's format_hex_pretty() signature has changed across
  // releases, so don't depend on it.
  static std::string hex_(const uint8_t *data, size_t len) {
    static const char DIGITS[] = "0123456789ABCDEF";
    std::string out;
    out.reserve(len * 3);
    for (size_t i = 0; i < len; i++) {
      out += DIGITS[data[i] >> 4];
      out += DIGITS[data[i] & 0x0F];
      out += ' ';
    }
    if (!out.empty())
      out.pop_back();
    return out;
  }

  static std::string describe_(const proto::Command &c) {
    static const char *const NAMES[proto::FIELD_COUNT] = {
        "fan", "sleep", "power", "mode", "temp", "unit_f", nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
        "h_swing", "v_swing", nullptr, "turbo", "eco", nullptr, nullptr, "quiet", "display", nullptr, nullptr};
    std::string out;
    char buf[16];
    for (uint8_t f = 0; f < proto::FIELD_COUNT; f++) {
      if (NAMES[f] == nullptr || !c.has(static_cast<proto::Field>(f)))
        continue;
      snprintf(buf, sizeof(buf), "%s=%u ", NAMES[f], c.get(static_cast<proto::Field>(f)));
      out += buf;
    }
    if (!out.empty())
      out.pop_back();
    return out;
  }

  // ---------------- State ----------------

  sensor::Sensor *compressor_frequency_{nullptr};
  sensor::Sensor *compressor_frequency_setting_{nullptr};
  sensor::Sensor *compressor_frequency_send_{nullptr};
  sensor::Sensor *outdoor_temperature_{nullptr};
  sensor::Sensor *outdoor_condenser_temperature_{nullptr};
  sensor::Sensor *compressor_exhaust_temperature_{nullptr};
  sensor::Sensor *target_exhaust_temperature_{nullptr};
  sensor::Sensor *indoor_pipe_temperature_{nullptr};
  sensor::Sensor *indoor_humidity_setting_{nullptr};
  sensor::Sensor *indoor_humidity_status_{nullptr};
  GPIOPin *re_pin_{nullptr};
  GPIOPin *de_pin_{nullptr};

  bool fahrenheit_{true};
  bool combine_commands_{true};
  bool receiver_always_on_{false};

  proto::FrameParser parser_;
  Device_Status status_{};
  bool published_once_{false};
  uint32_t rx_errors_{0};
  uint32_t rx_ok_{0};
  uint32_t timeouts_{0};
  uint32_t tx_count_{0};
  uint32_t stats_ms_{0};

  std::deque<Pending> queue_;
  bool awaiting_{false};  // queue_.front() has been sent and is waiting for a reply
  uint32_t sent_ms_{0};
  uint32_t last_tx_ms_{0};
  uint32_t last_rx_ms_{0};

  float cool_target_{NAN};
  float heat_target_{NAN};
};

}  // namespace airconintl
}  // namespace esphome
