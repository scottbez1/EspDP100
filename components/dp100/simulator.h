#pragma once

/// Stands in for a DP100, for the tests and for trying the screen without one (`simulate: true`). It behaves as
/// described in docs/protocol.md, including the parts where the real one is awkward.

#include <cmath>
#include <optional>

#include "protocol.h"

namespace esphome::dp100 {

class Simulator {
 public:
  Simulator() {
    static constexpr uint16_t VOLTAGES[PRESET_COUNT] = {5000, 3300, 5000, 9000, 12000, 15000, 20000, 1800, 4200, 1000};
    static constexpr uint16_t CURRENTS[PRESET_COUNT] = {1000, 500, 2000, 2000, 1500, 1000, 1000, 500, 1000, 100};
    for (uint8_t i = 0; i < PRESET_COUNT; i++) {
      this->presets[i] = {i, false, VOLTAGES[i], CURRENTS[i], MAX_OVP_MV, MAX_OCP_MA};
      this->memory_[i] = this->presets[i];
    }
    this->system.reverse_protection = true;
    this->system.extended = true;
    this->system.backlight = this->system.volume = 2;
  }

  // What a test or a demo may change and look at
  float load_ohms{10.0f};
  uint16_t input_mv{20100};
  bool output_on{false};
  uint8_t fault{FAULT_NONE};
  uint8_t active{0};
  std::array<Setpoints, PRESET_COUNT> presets{};
  SystemSettings system{};
  bool noise{false};
  /// Switching presets turns the output on, as some firmware is said to do
  bool preset_bug{false};
  /// This many requests are carried out but not answered
  int lose_answers{0};
  /// This many writes are acknowledged but not carried out
  int ignore_writes{0};
  int writes{0};

  Setpoints &live() { return this->memory_[this->active]; }

  std::optional<Report> handle(const Report &report, uint32_t now) {
    Frame frame;
    if (!decode_frame(DIR_HOST, report.data(), report.size(), frame))
      return {};
    this->update(now);
    const Report answer = this->answer_(frame);
    if (this->lose_answers > 0) {
      this->lose_answers--;
      return {};
    }
    return answer;
  }

  /// Time passes
  void update(uint32_t now) {
    this->now_ = now;
    if (this->has_waiting_ && now - this->waiting_since_ >= APPLY_MS) {
      this->has_waiting_ = false;
      this->apply_();
    }
    this->measure_();
    if (this->output_on) {
      if (this->voltage_ > this->live().ovp_mv) {
        this->trip_(FAULT_OVP);
      } else if (this->current_ > this->live().ocp_ma) {
        this->trip_(FAULT_OCP);
      } else if (this->voltage_ * 1e-3f * this->current_ * 1e-3f > this->system.opp_dw * 0.1f) {
        this->trip_(FAULT_OPP);
      }
    }
  }

 protected:
  static constexpr uint32_t APPLY_MS = 60;
  static constexpr uint16_t HEADROOM_MV = 300;

  Report verdict_(uint8_t opcode, bool ok) const {
    const uint8_t data = ok ? 1 : 0;
    return encode_frame(DIR_DEVICE, opcode, &data, 1);
  }

  Report answer_(const Frame &frame) {
    switch (frame.opcode) {
      case OP_DEVICE_INFO: {
        std::array<uint8_t, DeviceInfo::SIZE> data{};
        memset(data.data(), 0xFF, 16);
        memcpy(data.data(), "Simulated\0", 10);
        data[16] = 14;
        data[18] = 15;
        data[20] = 11;
        data[22] = 0xAA;
        return encode_frame(DIR_DEVICE, frame.opcode, data.data(), data.size());
      }
      case OP_BASIC_INFO:
        return this->reading_();
      case OP_SYSTEM_INFO: {
        if (frame.length == 0) {
          std::array<uint8_t, SystemSettings::SIZE> data;
          const size_t length = this->system.encode(data);
          return encode_frame(DIR_DEVICE, frame.opcode, data.data(), length);
        }
        this->writes++;
        if (this->ignore_writes > 0) {
          this->ignore_writes--;
        } else {
          this->system.decode(frame.data, frame.length);
        }
        return this->verdict_(frame.opcode, true);
      }
      case OP_BASIC_SET: {
        if (frame.length == 0)
          return this->verdict_(frame.opcode, false);
        if (frame.length < Setpoints::SIZE) {
          const Setpoints &source =
              (frame.data[0] & SET_READ_LIVE) != 0 ? this->live() : this->presets[(frame.data[0] & 0x0F) % PRESET_COUNT];
          const auto data = source.encode(0);
          return encode_frame(DIR_DEVICE, frame.opcode, data.data(), data.size());
        }
        this->writes++;
        if (this->ignore_writes > 0) {
          this->ignore_writes--;
        } else {
          memcpy(this->waiting_.data(), frame.data, Setpoints::SIZE);
          this->has_waiting_ = true;
          this->waiting_since_ = this->now_;
        }
        return this->verdict_(frame.opcode, true);
      }
      default:
        return this->verdict_(frame.opcode, false);
    }
  }

  void trip_(uint8_t fault) {
    this->fault = fault;
    this->output_on = false;
    this->measure_();
  }

  void apply_() {
    Setpoints data;
    data.decode(this->waiting_.data(), this->waiting_.size());
    switch (this->waiting_[0] & 0xF0) {
      case SET_LIVE:
        this->live().voltage_mv = data.voltage_mv;
        this->live().current_ma = data.current_ma;
        this->live().on = data.on;
        if (!data.on)
          this->fault = FAULT_NONE;
        this->output_on = data.on && this->fault == FAULT_NONE;
        break;
      case SET_SAVE:
        this->presets[data.preset] = data;
        this->presets[data.preset].on = false;
        this->memory_[data.preset] = data;
        break;
      case SET_ACTIVATE:
        this->output_on = this->preset_bug && this->active != data.preset;
        this->active = data.preset;
        this->live().on = this->output_on;
        break;
      default:
        break;
    }
  }

  void measure_() {
    this->voltage_ = this->current_ = 0;
    this->cc_ = false;
    if (!this->output_on)
      return;
    this->voltage_ = std::min<float>(this->live().voltage_mv, this->input_mv - HEADROOM_MV);
    this->current_ = this->voltage_ / this->load_ohms;
    if (this->current_ > this->live().current_ma) {
      this->cc_ = true;
      this->current_ = this->live().current_ma;
      this->voltage_ = this->current_ * this->load_ohms;
    }
  }

  Report reading_() {
    float voltage = this->voltage_, current = this->current_;
    // Not while the current is being limited: then it is the supply that decides
    if (this->noise && this->output_on && !this->cc_) {
      // A load with some life in it: slow drift and a burst every few seconds
      const float t = this->now_ * 1e-3f;
      const float burst = std::fmod(t, 7.0f) < 0.6f ? 0.35f : 0.0f;
      current *= 0.6f + 0.05f * std::sin(t * 0.7f) + 0.02f * std::sin(t * 5.3f) + burst;
      voltage += 3.0f * std::sin(t * 9.1f) - current * 0.01f;
    }
    std::array<uint8_t, Reading::SIZE> data{};
    put_u16(&data[0], this->input_mv);
    put_u16(&data[2], std::lround(voltage));
    put_u16(&data[4], std::lround(current));
    put_u16(&data[6], std::min<uint16_t>(this->input_mv - HEADROOM_MV, MAX_VOLTAGE_MV));
    put_u16(&data[8], 312);
    put_u16(&data[10], 305);
    put_u16(&data[12], 5067);
    data[14] = this->output_on ? (this->cc_ ? MODE_CC : MODE_CV) : MODE_OFF;
    data[15] = this->fault;
    return encode_frame(DIR_DEVICE, OP_BASIC_INFO, data.data(), data.size());
  }

  /// Live setpoints, which each preset keeps until power is lost
  std::array<Setpoints, PRESET_COUNT> memory_{};
  std::array<uint8_t, Setpoints::SIZE> waiting_{};
  bool has_waiting_{false};
  uint32_t waiting_since_{0};
  uint32_t now_{0};
  float voltage_{0};
  float current_{0};
  bool cc_{false};
};

}  // namespace esphome::dp100
