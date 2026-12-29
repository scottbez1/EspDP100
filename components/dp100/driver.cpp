#include "driver.h"

namespace esphome::dp100 {

/// The supply answers within a few milliseconds
static constexpr uint32_t ANSWER_TIMEOUT_MS = 250;
static constexpr uint32_t QUIET_MS = 50;
static constexpr uint8_t MAX_TIMEOUTS = 4;
static constexpr uint32_t PROBE_INTERVAL_MS = 500;
static constexpr uint32_t LIVE_INTERVAL_MS = 1000;
/// How long a write takes to show up in what is read back
static constexpr uint32_t SETTLE_MS = 100;
static constexpr uint8_t MAX_WRITES = 3;
/// Output off, activate, output off again, setpoints; and one to spare
static constexpr uint8_t MAX_LOAD_WRITES = 5;

/// DEVICE, SYSTEM, LIVE, READING, then the presets
static constexpr uint8_t IDENTIFY_PRESETS = 4;

static uint16_t round_voltage(uint32_t mv) { return (mv + VOLTAGE_STEP_MV / 2) / VOLTAGE_STEP_MV * VOLTAGE_STEP_MV; }

const char *fault_name(uint8_t fault) {
  switch (fault) {
    case FAULT_NONE:
      return "OK";
    case FAULT_OVP:
      return "OVP";
    case FAULT_OCP:
      return "OCP";
    case FAULT_OPP:
      return "OPP";
    case FAULT_OTP:
      return "OTP";
    case FAULT_REP:
      return "REP";
    case FAULT_UVP:
      return "UVP";
    default:
      return "FAULT";
  }
}

const char *fault_description(uint8_t fault) {
  switch (fault) {
    case FAULT_NONE:
      return "No protection has tripped";
    case FAULT_OVP:
      return "Output voltage went over the OVP limit";
    case FAULT_OCP:
      return "Output current went over the OCP limit";
    case FAULT_OPP:
      return "Output power went over the OPP limit";
    case FAULT_OTP:
      return "The DP100 got too hot";
    case FAULT_REP:
      return "Reverse polarity at the output";
    case FAULT_UVP:
      return "Input voltage is too low";
    default:
      return "The DP100 reports an unknown fault";
  }
}

/* ---------------- link ---------------- */

void Driver::connect(uint32_t now) {
  this->queue_.clear();
  this->running_ = false;
  this->pending_ = Request::NONE;
  this->quiet_ = false;
  this->settling_ = false;
  this->reading_ = {};
  this->begin_identify_();
  this->sent_at_ = now;
}

void Driver::begin_identify_() {
  this->identify_step_ = 0;
  this->timeouts_ = 0;
  this->set_link_(Link::CONNECTING);
}

void Driver::disconnect() {
  const bool busy = this->busy();
  this->queue_.clear();
  this->running_ = false;
  this->pending_ = Request::NONE;
  this->reading_ = {};
  this->set_link_(Link::DISCONNECTED);
  if (busy)
    this->message_("DP100 unplugged before the last change was confirmed");
}

void Driver::set_link_(Link link) {
  if (this->link_ == link)
    return;
  this->link_ = link;
  this->changed_();
}

void Driver::set_paused(bool paused, uint32_t now) {
  if (paused == (this->link_ == Link::PAUSED) || this->link_ == Link::DISCONNECTED)
    return;
  if (!paused) {
    // Anything may have been changed on the supply itself
    this->connect(now);
    return;
  }
  if (this->busy()) {
    this->message_("Still working on the last change, try again");
    return;
  }
  this->pending_ = Request::NONE;
  this->reading_ = {};
  this->set_link_(Link::PAUSED);
}

/* ---------------- requests and answers ---------------- */

void Driver::transmit_(Request request, uint8_t opcode, const uint8_t *data, size_t length, uint32_t now) {
  if (!this->send_ || !this->send_(encode_frame(DIR_HOST, opcode, data, length)))
    return;  // the next tick tries again
  this->pending_ = request;
  this->pending_opcode_ = opcode;
  this->pending_for_command_ = this->running_;
  this->sent_at_ = now;
}

void Driver::request_(Request request, uint32_t now, uint8_t preset) {
  uint8_t selector;
  switch (request) {
    case Request::DEVICE:
      this->transmit_(request, OP_DEVICE_INFO, nullptr, 0, now);
      break;
    case Request::READING:
      this->transmit_(request, OP_BASIC_INFO, nullptr, 0, now);
      break;
    case Request::SYSTEM:
      this->transmit_(request, OP_SYSTEM_INFO, nullptr, 0, now);
      break;
    case Request::LIVE:
      selector = SET_READ_LIVE;
      this->transmit_(request, OP_BASIC_SET, &selector, 1, now);
      break;
    case Request::PRESET:
      selector = SET_READ_PRESET | preset;
      this->pending_preset_ = preset;
      this->transmit_(request, OP_BASIC_SET, &selector, 1, now);
      break;
    default:
      break;
  }
}

void Driver::send_write_(uint8_t opcode, const uint8_t *data, size_t length, uint32_t now) {
  this->refused_ = false;
  this->transmit_(Request::WRITE, opcode, data, length, now);
  if (this->pending_ != Request::WRITE)
    return;
  this->writes_++;
  this->command_.force = false;
}

void Driver::on_report(const uint8_t *data, size_t size, uint32_t now) {
  Frame frame;
  if (this->pending_ == Request::NONE || !decode_frame(DIR_DEVICE, data, size, frame) ||
      frame.opcode != this->pending_opcode_ || !this->accept_(frame))
    return;
  const Request request = this->pending_;
  this->pending_ = Request::NONE;
  this->timeouts_ = 0;
  this->answered_(request, now);
}

bool Driver::accept_(const Frame &frame) {
  // One byte is a verdict on a write, more is data. Either can arrive late, so take only what fits the request.
  if (this->pending_ == Request::WRITE) {
    if (frame.length != 1)
      return false;
    this->refused_ = frame.data[0] == 0;
    return true;
  }
  switch (this->pending_) {
    case Request::DEVICE:
      return this->device_.decode(frame.data, frame.length);
    case Request::READING:
      return this->reading_.decode(frame.data, frame.length);
    case Request::SYSTEM: {
      const SystemSettings old = this->system_;
      if (!this->system_.decode(frame.data, frame.length))
        return false;
      if (!(old == this->system_) && this->link_ == Link::READY)
        this->changed_();
      return true;
    }
    case Request::LIVE:
    case Request::PRESET: {
      Setpoints setpoints;
      if (!setpoints.decode(frame.data, frame.length) || setpoints.preset >= PRESET_COUNT)
        return false;
      if (this->pending_ == Request::PRESET && setpoints.preset != this->pending_preset_)
        return false;
      Setpoints &target = this->pending_ == Request::LIVE ? this->live_ : this->presets_[setpoints.preset];
      const bool changed = !(target == setpoints);
      target = setpoints;
      if (changed && this->link_ == Link::READY)
        this->changed_();
      return true;
    }
    default:
      return false;
  }
}

void Driver::answered_(Request request, uint32_t now) {
  if (request == Request::READING) {
    this->last_reading_ = now;
    if (this->link_ == Link::READY && this->on_reading_)
      this->on_reading_();
  }
  if (request == Request::LIVE)
    this->last_live_ = now;
  if (request == Request::WRITE) {
    this->written_at_ = now;
    this->settling_ = true;
  }

  if (this->link_ == Link::NO_ANSWER) {
    this->begin_identify_();
    return;
  }
  if (this->link_ == Link::CONNECTING) {
    if (++this->identify_step_ == IDENTIFY_PRESETS + PRESET_COUNT)
      this->set_link_(Link::READY);
    return;
  }
  if (!this->running_ || !this->pending_for_command_)
    return;

  switch (this->step_) {
    case Step::READ_LIVE:
      this->step_ = Step::READ_READING;
      break;
    case Step::READ_READING:
      this->step_ = this->command_.action == Action::SAVE ? Step::READ_PRESET : Step::WRITE;
      break;
    case Step::READ_PRESET:
    case Step::READ_SYSTEM:
      this->step_ = Step::WRITE;
      break;
    case Step::WRITE:
      if (this->refused_) {
        this->fail_("The DP100 refused the change");
      } else {
        this->restart_();
      }
      break;
  }
}

void Driver::timed_out_(Request request, uint32_t now) {
  this->pending_ = Request::NONE;
  this->quiet_ = true;
  this->quiet_since_ = now;
  if (request == Request::WRITE) {
    // It may have arrived all the same. Reading back tells.
    this->written_at_ = now;
    this->settling_ = true;
    if (this->running_ && this->pending_for_command_)
      this->restart_();
  }
  if (this->link_ == Link::NO_ANSWER || ++this->timeouts_ < MAX_TIMEOUTS)
    return;
  const bool busy = this->busy();
  this->queue_.clear();
  this->running_ = false;
  this->reading_ = {};
  this->set_link_(Link::NO_ANSWER);
  this->message_(busy ? "The DP100 stopped answering, the last change may be lost" : "The DP100 stopped answering");
}

void Driver::tick(uint32_t now) {
  if (this->link_ == Link::DISCONNECTED || this->link_ == Link::PAUSED)
    return;
  if (this->pending_ != Request::NONE) {
    if (now - this->sent_at_ >= ANSWER_TIMEOUT_MS)
      this->timed_out_(this->pending_, now);
    return;
  }
  if (this->quiet_) {
    if (now - this->quiet_since_ < QUIET_MS)
      return;
    this->quiet_ = false;
  }

  if (this->link_ == Link::NO_ANSWER) {
    if (now - this->sent_at_ >= PROBE_INTERVAL_MS)
      this->request_(Request::READING, now);
    return;
  }
  if (this->link_ == Link::CONNECTING) {
    static constexpr Request STEPS[IDENTIFY_PRESETS] = {Request::DEVICE, Request::SYSTEM, Request::LIVE,
                                                        Request::READING};
    if (this->identify_step_ < IDENTIFY_PRESETS) {
      this->request_(STEPS[this->identify_step_], now);
    } else {
      this->request_(Request::PRESET, now, this->identify_step_ - IDENTIFY_PRESETS);
    }
    return;
  }

  if (!this->running_ && !this->queue_.empty()) {
    this->command_ = this->queue_.front();
    this->queue_.pop_front();
    this->running_ = true;
    this->writes_ = 0;
    this->restart_();
  }
  if (this->running_) {
    this->run_command_(now);
  } else if (now - this->last_reading_ >= this->poll_interval_) {
    this->request_(Request::READING, now);
  } else if (now - this->last_live_ >= LIVE_INTERVAL_MS) {
    this->request_(Request::LIVE, now);
  }
}

/* ---------------- running a command ---------------- */

void Driver::restart_() {
  this->step_ = this->command_.action == Action::SYSTEM ? Step::READ_SYSTEM : Step::READ_LIVE;
}

void Driver::run_command_(uint32_t now) {
  if (this->settling_) {
    if (now - this->written_at_ < SETTLE_MS)
      return;
    this->settling_ = false;
  }
  switch (this->step_) {
    case Step::READ_LIVE:
      this->request_(Request::LIVE, now);
      break;
    case Step::READ_READING:
      this->request_(Request::READING, now);
      break;
    case Step::READ_PRESET:
      this->request_(Request::PRESET, now, this->command_.preset.value_or(this->live_.preset));
      break;
    case Step::READ_SYSTEM:
      this->request_(Request::SYSTEM, now);
      break;
    case Step::WRITE:
      this->evaluate_(now);
      break;
  }
}

void Driver::evaluate_(uint32_t now) {
  switch (this->command_.action) {
    case Action::LIVE:
      this->evaluate_live_(now);
      break;
    case Action::SAVE:
      this->evaluate_save_(now);
      break;
    case Action::LOAD:
      this->evaluate_load_(now);
      break;
    case Action::SYSTEM: {
      SystemSettings wanted = this->command_.system;
      wanted.extended = this->system_.extended;
      if (!wanted.extended)
        wanted.reverse_protection = wanted.auto_output = false;
      if (wanted == this->system_)
        return this->finish_();
      if (this->writes_ >= MAX_WRITES)
        return this->fail_("The DP100 did not take the setting");
      std::array<uint8_t, SystemSettings::SIZE> data;
      const size_t length = wanted.encode(data);
      this->send_write_(OP_SYSTEM_INFO, data.data(), length, now);
      break;
    }
  }
}

void Driver::evaluate_live_(uint32_t now) {
  Setpoints wanted = this->live_;
  // Not the state byte that came with the setpoints: it can be out of date
  wanted.on = this->reading_.output_on();
  this->apply_(this->command_, wanted);

  if (this->command_.on == true && this->reading_.fault != FAULT_NONE) {
    // If it tripped right after turning on, the trip itself is the message
    if (this->writes_ != 0)
      return this->finish_();
    return this->fail_("Clear the tripped protection first");
  }
  if (this->command_.on == true && !this->reading_.has_input())
    return this->fail_("No usable input voltage");
  if (!this->check_setpoints_(wanted))
    return this->fail_(nullptr);

  const bool settled = wanted.voltage_mv == this->live_.voltage_mv && wanted.current_ma == this->live_.current_ma &&
                       wanted.on == this->reading_.output_on() &&
                       (this->writes_ != 0 || wanted.on == this->live_.on);
  if (settled && !this->command_.force)
    return this->finish_();
  if (this->writes_ >= MAX_WRITES)
    return this->fail_(wanted.on != this->reading_.output_on()
                           ? (wanted.on ? "The output did not turn on" : "The output did NOT turn off")
                           : "The DP100 did not take the setpoint");
  const auto data = wanted.encode(SET_LIVE);
  this->send_write_(OP_BASIC_SET, data.data(), data.size(), now);
}

void Driver::evaluate_save_(uint32_t now) {
  Setpoints wanted = this->live_;
  this->apply_(this->command_, wanted);
  const bool active = wanted.preset == this->live_.preset;
  // In the active preset this replaces the state byte of the live setpoints, without switching anything
  wanted.on = active && this->reading_.output_on();
  if (!this->check_setpoints_(wanted))
    return this->fail_(nullptr);

  const auto same = [&wanted](const Setpoints &other) {
    return other.voltage_mv == wanted.voltage_mv && other.current_ma == wanted.current_ma &&
           other.ovp_mv == wanted.ovp_mv && other.ocp_ma == wanted.ocp_ma;
  };
  if (same(this->presets_[wanted.preset]) && (!active || same(this->live_)))
    return this->finish_();
  if (this->writes_ >= MAX_WRITES)
    return this->fail_("The DP100 did not store the preset");
  const auto data = wanted.encode(SET_SAVE);
  this->send_write_(OP_BASIC_SET, data.data(), data.size(), now);
}

void Driver::evaluate_load_(uint32_t now) {
  const uint8_t index = *this->command_.preset;
  const Setpoints &stored = this->presets_[index];
  Setpoints wanted = this->live_;
  wanted.on = false;
  uint8_t flag = SET_LIVE;
  if (this->reading_.output_on()) {
    // Before the switch, and after it too: some firmware is said to turn the output on when leaving preset 0
  } else if (this->live_.preset != index) {
    wanted = {};
    wanted.preset = index;
    flag = SET_ACTIVATE;
  } else if (this->live_.voltage_mv != stored.voltage_mv || this->live_.current_ma != stored.current_ma) {
    // The supply remembers changed setpoints of each preset until it loses power. Loading means the stored ones.
    wanted.voltage_mv = stored.voltage_mv;
    wanted.current_ma = stored.current_ma;
  } else {
    return this->finish_();
  }
  if (this->writes_ >= MAX_LOAD_WRITES)
    return this->fail_("The DP100 did not load the preset");
  const auto data = wanted.encode(flag);
  this->send_write_(OP_BASIC_SET, data.data(), data.size(), now);
}

void Driver::finish_() {
  this->running_ = false;
  this->changed_();
}

void Driver::fail_(const char *message) {
  this->queue_.clear();
  this->running_ = false;
  if (message != nullptr)
    this->message_(message);
  this->changed_();
}

/* ---------------- commands ---------------- */

bool Driver::check_ready_() {
  if (this->link_ == Link::READY)
    return true;
  this->message_(this->link_ == Link::PAUSED ? "The DP100 is under control of its own buttons" : "DP100 not connected");
  return false;
}

bool Driver::check_setpoints_(const Setpoints &setpoints) {
  if (setpoints.voltage_mv > setpoints.ovp_mv) {
    this->message_("Voltage would be above the OVP limit");
    return false;
  }
  if (setpoints.current_ma > setpoints.ocp_ma) {
    this->message_("Current would be above the OCP limit");
    return false;
  }
  return true;
}

void Driver::apply_(const Command &command, Setpoints &setpoints) const {
  if (command.action == Action::SYSTEM)
    return;
  if (command.action == Action::LOAD) {
    setpoints = this->presets_[*command.preset];
    setpoints.on = false;
    return;
  }
  setpoints.on = command.on.value_or(setpoints.on);
  setpoints.voltage_mv = command.voltage.value_or(setpoints.voltage_mv);
  setpoints.current_ma = command.current.value_or(setpoints.current_ma);
  setpoints.ovp_mv = command.ovp.value_or(setpoints.ovp_mv);
  setpoints.ocp_ma = command.ocp.value_or(setpoints.ocp_ma);
  setpoints.preset = command.preset.value_or(setpoints.preset);
}

Setpoints Driver::target_() const {
  Setpoints setpoints = this->live_;
  const auto apply = [&](const Command &command) {
    // Saving elsewhere does not change what is active
    if (command.action != Action::SAVE || !command.preset.has_value())
      this->apply_(command, setpoints);
  };
  if (this->running_)
    apply(this->command_);
  for (const auto &command : this->queue_)
    apply(command);
  return setpoints;
}

void Driver::push_live_(const Command &change) {
  // Holding down a button must not build up a queue: change the last command if it is of the same kind
  Command *last = nullptr;
  if (!this->queue_.empty()) {
    last = &this->queue_.back();
  } else if (this->running_) {
    last = &this->command_;
  }
  if (last == nullptr || last->action != Action::LIVE) {
    this->queue_.push_back(change);
    return;
  }
  if (last == &this->command_)
    this->writes_ = 0;
  if (change.on.has_value())
    last->on = change.on;
  if (change.voltage.has_value())
    last->voltage = change.voltage;
  if (change.current.has_value())
    last->current = change.current;
}

bool Driver::set_output(bool on) {
  if (!this->check_ready_())
    return false;
  Command command;
  command.on = on;
  if (on) {
    if (this->reading_.fault != FAULT_NONE) {
      this->message_("Clear the tripped protection first");
      return false;
    }
    this->push_live_(command);
    return true;
  }

  // Off goes first. Commands compare before they write, so the interrupted one can simply start over later.
  if (this->running_) {
    this->running_ = false;
    this->queue_.push_front(this->command_);
  }
  for (auto it = this->queue_.begin(); it != this->queue_.end();) {
    if (it->action == Action::LIVE) {
      it->on.reset();
      it->force = false;
      if (!it->voltage.has_value() && !it->current.has_value()) {
        it = this->queue_.erase(it);
        continue;
      }
    }
    ++it;
  }
  command.force = true;
  this->queue_.push_front(command);
  return true;
}

bool Driver::clear_fault() {
  // The supply takes any write with the output off as an acknowledgement
  return this->set_output(false);
}

bool Driver::set_voltage(uint32_t mv) {
  if (!this->check_ready_())
    return false;
  if (mv > MAX_VOLTAGE_MV) {
    this->message_("The DP100 goes up to 30 V");
    return false;
  }
  Setpoints target = this->target_();
  Command command;
  command.voltage = target.voltage_mv = round_voltage(mv);
  if (!this->check_setpoints_(target))
    return false;
  this->push_live_(command);
  return true;
}

bool Driver::set_current(uint32_t ma) {
  if (!this->check_ready_())
    return false;
  if (ma > MAX_CURRENT_MA) {
    this->message_("The DP100 goes up to 5 A");
    return false;
  }
  Setpoints target = this->target_();
  Command command;
  command.current = target.current_ma = ma;
  if (!this->check_setpoints_(target))
    return false;
  this->push_live_(command);
  return true;
}

bool Driver::set_ovp(uint32_t mv) {
  if (!this->check_ready_())
    return false;
  if (mv > MAX_OVP_MV) {
    this->message_("OVP goes up to 30.5 V");
    return false;
  }
  Command command;
  command.action = Action::SAVE;
  command.ovp = round_voltage(mv);
  if (*command.ovp < this->target_().voltage_mv) {
    this->message_("OVP cannot be below the voltage setpoint");
    return false;
  }
  this->queue_.push_back(command);
  return true;
}

bool Driver::set_ocp(uint32_t ma) {
  if (!this->check_ready_())
    return false;
  if (ma > MAX_OCP_MA) {
    this->message_("OCP goes up to 5.05 A");
    return false;
  }
  if (ma < this->target_().current_ma) {
    this->message_("OCP cannot be below the current setpoint");
    return false;
  }
  Command command;
  command.action = Action::SAVE;
  command.ocp = ma;
  this->queue_.push_back(command);
  return true;
}

bool Driver::load_preset(uint8_t index) {
  if (index >= PRESET_COUNT || !this->check_ready_())
    return false;
  Command command;
  command.action = Action::LOAD;
  command.preset = index;
  this->queue_.push_back(command);
  return true;
}

bool Driver::save_preset(uint8_t index) {
  if (index >= PRESET_COUNT || !this->check_ready_())
    return false;
  Command command;
  command.action = Action::SAVE;
  command.preset = index;
  this->queue_.push_back(command);
  return true;
}

bool Driver::set_system(const SystemSettings &settings) {
  if (!this->check_ready_())
    return false;
  Command command;
  command.action = Action::SYSTEM;
  command.system = settings;
  command.system.otp_c = std::clamp(settings.otp_c, MIN_OTP_C, MAX_OTP_C);
  command.system.opp_dw = std::min(settings.opp_dw, MAX_OPP_DW);
  command.system.backlight = std::min(settings.backlight, MAX_LEVEL);
  command.system.volume = std::min(settings.volume, MAX_LEVEL);
  // Each command carries all settings, so only the latest matters
  if (!this->queue_.empty() && this->queue_.back().action == Action::SYSTEM) {
    this->queue_.back() = command;
  } else {
    this->queue_.push_back(command);
  }
  return true;
}

}  // namespace esphome::dp100
