#include "dp100.h"

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include "usb_link.h"

namespace esphome::dp100 {

ESPHOME_LOG_TAG(TAG, "dp100");

void DP100::setup() {
  this->driver_.set_on_reading([this]() {
    const Reading &reading = this->driver_.reading();
    const uint32_t now = millis();
    this->history_.add(now, reading.voltage_mv, reading.current_ma);
    this->totals_.add(now, reading.output_on(), reading.voltage_mv, reading.current_ma);
    this->reading_callback_.call();
  });
  this->driver_.set_on_change([this]() {
    this->changes_++;
    const Link link = this->driver_.link();
    if (link == this->last_link_)
      return;
    this->last_link_ = link;
    if (link == Link::READY) {
      const DeviceInfo &device = this->driver_.device();
      ESP_LOGI(TAG, "%s ready, hardware %u.%u, firmware %u.%u", device.model, device.hardware / 10,
               device.hardware % 10, device.firmware / 10, device.firmware % 10);
      // A line across a gap would claim to know what happened in it
      this->history_.clear();
      this->totals_.interrupt();
    }
  });
  this->driver_.set_on_message([this](const char *text) {
    ESP_LOGW(TAG, "%s", text);
    this->message_callback_.call(text);
  });

#ifdef USE_DP100_SIMULATOR
  this->simulator_.noise = true;
  this->driver_.set_send([this](const Report &report) {
    this->simulated_answer_ = this->simulator_.handle(report, millis());
    return true;
  });
  this->driver_.connect(millis());
#endif
#ifdef USE_DP100_USB
  this->usb_link_->set_supply(this);
  this->driver_.set_send([this](const Report &report) { return this->usb_link_->send(report); });
#endif
}

void DP100::loop() {
#ifdef USE_DP100_SIMULATOR
  if (this->simulated_answer_.has_value()) {
    const Report answer = *this->simulated_answer_;
    this->simulated_answer_.reset();
    this->driver_.on_report(answer.data(), answer.size(), millis());
  }
#endif
  this->driver_.tick(millis());
}

void DP100::dump_config() {
#ifdef USE_DP100_SIMULATOR
  ESP_LOGCONFIG(TAG, "DP100: simulated");
#else
  ESP_LOGCONFIG(TAG, "DP100: on USB");
#endif
}

void DP100::on_usb_connected() { this->driver_.connect(millis()); }
void DP100::on_usb_disconnected() { this->driver_.disconnect(); }
void DP100::on_usb_report(const uint8_t *data, size_t size) { this->driver_.on_report(data, size, millis()); }

void DP100::set_paused(bool paused) { this->driver_.set_paused(paused, millis()); }

/// The next value in this direction, or the end of the range if that is nearer
static uint32_t step(uint32_t value, float change, uint32_t limit) {
  const int32_t next = static_cast<int32_t>(value) + static_cast<int32_t>(std::lround(change * 1000));
  // If the value is already past the limit, going up must not lower it
  if (change > 0 && value > limit)
    return value;
  return std::clamp<int32_t>(next, 0, limit);
}

bool DP100::step_voltage(float volts) {
  const uint32_t limit = std::min(MAX_VOLTAGE_MV, this->driver_.setpoints().ovp_mv);
  return this->driver_.set_voltage(step(this->driver_.target_voltage_mv(), volts, limit));
}

bool DP100::step_current(float amps) {
  const uint32_t limit = std::min(MAX_CURRENT_MA, this->driver_.setpoints().ocp_ma);
  return this->driver_.set_current(step(this->driver_.target_current_ma(), amps, limit));
}

bool DP100::set_opp(float watts) {
  SystemSettings settings = this->driver_.system();
  settings.opp_dw = std::clamp<int32_t>(std::lround(watts * 10), 0, MAX_OPP_DW);
  return this->driver_.set_system(settings);
}

}  // namespace esphome::dp100
