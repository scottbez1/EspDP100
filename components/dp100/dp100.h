#pragma once

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"

#include <cmath>
#include <optional>
#include <string>

#include "driver.h"
#include "history.h"
#ifdef USE_DP100_SIMULATOR
#include "simulator.h"
#endif

namespace esphome::dp100 {

class UsbLink;

/// The power supply, for use in lambdas: `id(psu).set_voltage(5.0)`.
///
/// Volts, amps and watts here; the driver and its structs use the DP100's own units (mV, mA, 0.1 W).
class DP100 : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_update_interval(uint32_t ms) { this->driver_.set_poll_interval(ms); }
  void set_usb_link(UsbLink *link) { this->usb_link_ = link; }
  /// After each new measurement
  template<typename F> void add_on_reading_callback(F &&callback) { this->reading_callback_.add(std::forward<F>(callback)); }
  /// A text for the user: something did not work
  template<typename F> void add_on_message_callback(F &&callback) { this->message_callback_.add(std::forward<F>(callback)); }

  /* ---- state ---- */
  Link link() const { return this->driver_.link(); }
  /// Connected, and everything below is up to date
  bool ready() const { return this->driver_.ready(); }
  bool output_on() const { return this->ready() && this->driver_.reading().output_on(); }
  /// Measured
  float voltage() const { return this->measured_(this->driver_.reading().voltage_mv * 1e-3f); }
  float current() const { return this->measured_(this->driver_.reading().current_ma * 1e-3f); }
  float power() const { return this->measured_(this->driver_.reading().power_w()); }
  float input_voltage() const { return this->measured_(this->driver_.reading().input_mv * 1e-3f); }
  float temperature() const { return this->measured_(this->driver_.reading().temperature_c()); }
  uint8_t mode() const { return this->driver_.reading().mode; }
  uint8_t fault() const { return this->driver_.reading().fault; }
  /// Setpoints, including changes that are still on their way to the supply
  float voltage_setpoint() const { return this->driver_.target_voltage_mv() * 1e-3f; }
  float current_setpoint() const { return this->driver_.target_current_ma() * 1e-3f; }
  /// Goes up whenever setpoints, limits, presets, settings or the connection change
  uint32_t changes() const { return this->changes_; }
  const Driver &driver() const { return this->driver_; }
  const History &history() const { return this->history_; }
  const Totals &totals() const { return this->totals_; }

  /* ---- commands ---- */
  /// These return at once. They return false, after an on_message, when the request is not possible; if something goes
  /// wrong later, on_message says so.
  bool set_output(bool on) { return this->driver_.set_output(on); }
  bool set_voltage(float volts) { return this->driver_.set_voltage(to_milli(volts)); }
  bool set_current(float amps) { return this->driver_.set_current(to_milli(amps)); }
  /// Change a setpoint by this much, stopping at the ends of the range and at the protection limits
  bool step_voltage(float volts);
  bool step_current(float amps);
  bool set_ovp(float volts) { return this->driver_.set_ovp(to_milli(volts)); }
  bool set_ocp(float amps) { return this->driver_.set_ocp(to_milli(amps)); }
  bool set_opp(float watts);
  bool clear_fault() { return this->driver_.clear_fault(); }
  bool load_preset(uint8_t index) { return this->driver_.load_preset(index); }
  bool save_preset(uint8_t index) { return this->driver_.save_preset(index); }
  bool set_system(const SystemSettings &settings) { return this->driver_.set_system(settings); }
  /// Leave the supply alone so that its own buttons work. The output stays as it is.
  void set_paused(bool paused);
  void reset_totals() { this->totals_.clear(); }

  /* ---- for UsbLink ---- */
  void on_usb_connected();
  void on_usb_disconnected();
  void on_usb_report(const uint8_t *data, size_t size);

 protected:
  static uint32_t to_milli(float value) { return value > 0 ? static_cast<uint32_t>(std::lround(value * 1000)) : 0; }
  float measured_(float value) const { return this->ready() ? value : NAN; }

  Driver driver_{};
  History history_{};
  Totals totals_{};
  uint32_t changes_{0};
  Link last_link_{Link::DISCONNECTED};
  UsbLink *usb_link_{nullptr};
  LazyCallbackManager<void()> reading_callback_{};
  LazyCallbackManager<void(std::string)> message_callback_{};
#ifdef USE_DP100_SIMULATOR
  Simulator simulator_{};
  std::optional<Report> simulated_answer_{};
#endif
};

}  // namespace esphome::dp100
