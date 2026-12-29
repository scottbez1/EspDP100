#pragma once

/// Talks to one DP100: keeps its state up to date and carries out commands. Plain C++, driven by tick() and
/// on_report(), so that the tests can run it against the simulator.
///
/// What it promises about commands:
/// - Only an explicit request turns the output on, and only if no protection has tripped.
/// - The current state is read right before each write. A frame carries all setpoints and the output state at once, so
///   anything older could undo a change or switch the output back on after a trip.
/// - Every write is checked by reading back. The supply acknowledges writes that it ignores.
/// - Turning off overtakes everything that is waiting, and takes pending requests to turn on with it.
/// - When a command fails, those waiting behind it are dropped. Nothing is carried over to a new connection.

#include <deque>
#include <functional>
#include <optional>

#include "protocol.h"

namespace esphome::dp100 {

enum class Link : uint8_t {
  DISCONNECTED,
  /// Connected, but not everything has been read yet
  CONNECTING,
  READY,
  /// Connected, but it stopped answering
  NO_ANSWER,
  /// Left alone, so that its own buttons work
  PAUSED,
};

class Driver {
 public:
  /// Returns false when the report cannot be sent now
  using Send = std::function<bool(const Report &)>;
  using MessageCallback = std::function<void(const char *)>;

  void set_send(Send send) { this->send_ = std::move(send); }
  /// Problems, worded for the person in front of the screen
  void set_on_message(MessageCallback callback) { this->on_message_ = std::move(callback); }
  void set_on_reading(std::function<void()> callback) { this->on_reading_ = std::move(callback); }
  /// Setpoints, presets, system settings or the link changed
  void set_on_change(std::function<void()> callback) { this->on_change_ = std::move(callback); }
  void set_poll_interval(uint32_t ms) { this->poll_interval_ = ms; }

  void connect(uint32_t now);
  void disconnect();
  void on_report(const uint8_t *data, size_t size, uint32_t now);
  void tick(uint32_t now);

  /* ---- state ---- */
  Link link() const { return this->link_; }
  bool ready() const { return this->link_ == Link::READY; }
  const DeviceInfo &device() const { return this->device_; }
  const Reading &reading() const { return this->reading_; }
  const Setpoints &setpoints() const { return this->live_; }
  const Setpoints &preset(uint8_t index) const { return this->presets_[index % PRESET_COUNT]; }
  const SystemSettings &system() const { return this->system_; }
  /// What the setpoint will be once the waiting commands are done
  uint16_t target_voltage_mv() const { return this->target_().voltage_mv; }
  uint16_t target_current_ma() const { return this->target_().current_ma; }
  bool busy() const { return this->running_ || !this->queue_.empty(); }

  /* ---- commands ---- */
  /// They return false, after a message, if the request makes no sense in the present state
  bool set_output(bool on);
  bool set_voltage(uint32_t mv);
  bool set_current(uint32_t ma);
  /// Protection limits are part of the active preset, so these are stored in it, along with the present setpoints
  bool set_ovp(uint32_t mv);
  bool set_ocp(uint32_t ma);
  /// Turns the output off
  bool load_preset(uint8_t index);
  /// Stores the present setpoints and limits
  bool save_preset(uint8_t index);
  bool clear_fault();
  bool set_system(const SystemSettings &settings);
  /// Stop talking to the supply, which unlocks its buttons. The output stays as it is.
  void set_paused(bool paused, uint32_t now);

 protected:
  enum class Action : uint8_t { LIVE, SAVE, LOAD, SYSTEM };
  struct Command {
    Action action{Action::LIVE};
    // LIVE and SAVE: only what is set changes
    std::optional<bool> on{};
    std::optional<uint16_t> voltage{};
    std::optional<uint16_t> current{};
    std::optional<uint16_t> ovp{};
    std::optional<uint16_t> ocp{};
    /// SAVE (default: the active one) and LOAD
    std::optional<uint8_t> preset{};
    /// LIVE: write once even if nothing changes, which is what clears a trip
    bool force{false};
    SystemSettings system{};
  };
  // A command repeats these until what was read is what was asked for
  enum class Step : uint8_t { READ_LIVE, READ_READING, READ_PRESET, READ_SYSTEM, WRITE };
  enum class Request : uint8_t { NONE, DEVICE, READING, LIVE, PRESET, SYSTEM, WRITE };

  void request_(Request request, uint32_t now, uint8_t preset = 0);
  void send_write_(uint8_t opcode, const uint8_t *data, size_t length, uint32_t now);
  void transmit_(Request request, uint8_t opcode, const uint8_t *data, size_t length, uint32_t now);
  bool accept_(const Frame &frame);
  void answered_(Request request, uint32_t now);
  void timed_out_(Request request, uint32_t now);
  void begin_identify_();
  void set_link_(Link link);

  bool check_ready_();
  bool check_setpoints_(const Setpoints &setpoints);
  void apply_(const Command &command, Setpoints &setpoints) const;
  Setpoints target_() const;
  void push_live_(const Command &change);
  void run_command_(uint32_t now);
  void evaluate_(uint32_t now);
  void evaluate_live_(uint32_t now);
  void evaluate_save_(uint32_t now);
  void evaluate_load_(uint32_t now);
  void restart_();
  void finish_();
  void fail_(const char *message);
  void message_(const char *text) const {
    if (this->on_message_)
      this->on_message_(text);
  }
  void changed_() const {
    if (this->on_change_)
      this->on_change_();
  }

  Send send_{};
  MessageCallback on_message_{};
  std::function<void()> on_reading_{};
  std::function<void()> on_change_{};
  uint32_t poll_interval_{100};

  Link link_{Link::DISCONNECTED};
  DeviceInfo device_{};
  Reading reading_{};
  Setpoints live_{};
  std::array<Setpoints, PRESET_COUNT> presets_{};
  SystemSettings system_{};

  // The one request that is under way
  Request pending_{Request::NONE};
  uint8_t pending_opcode_{0};
  uint8_t pending_preset_{0};
  /// Its answer moves the running command on
  bool pending_for_command_{false};
  uint32_t sent_at_{0};
  uint8_t timeouts_{0};
  /// After a timeout: a late answer must not pass for the answer to the next request
  bool quiet_{false};
  uint32_t quiet_since_{0};

  uint8_t identify_step_{0};
  uint32_t last_reading_{0};
  uint32_t last_live_{0};

  std::deque<Command> queue_{};
  Command command_{};
  bool running_{false};
  Step step_{Step::READ_LIVE};
  uint8_t writes_{0};
  bool refused_{false};
  /// Writes take effect a while after they are acknowledged
  bool settling_{false};
  uint32_t written_at_{0};
};

/// Short name of a protection, as the supply shows it
const char *fault_name(uint8_t fault);
/// What happened, in a sentence
const char *fault_description(uint8_t fault);

}  // namespace esphome::dp100
