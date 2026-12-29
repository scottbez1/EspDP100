// Runs the driver against the simulated supply:
// see the README for the command line
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

#include "driver.h"
#include "history.h"
#include "simulator.h"

using namespace esphome::dp100;

static int checks = 0;
#define CHECK(condition) \
  do { \
    checks++; \
    if (!(condition)) { \
      printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #condition); \
      exit(1); \
    } \
  } while (0)

struct Bench {
  Simulator supply;
  Driver driver;
  uint32_t now{0xFFFFF000};  // the clock wraps during the tests
  std::vector<std::string> messages;
  std::vector<Report> sent;
  bool answering{true};
  bool ever_on{false};
  uint16_t highest_on{0};

  explicit Bench(bool connect = true) {
    driver.set_send([this](const Report &report) {
      sent.push_back(report);
      if (!answering)
        return true;
      if (auto answer = supply.handle(report, now))
        answers.push_back({now + 2, *answer});
      return true;
    });
    driver.set_on_message([this](const char *text) { messages.emplace_back(text); });
    if (connect) {
      driver.connect(now);
      run(500);
      CHECK(driver.ready());
      CHECK(messages.empty());
      sent.clear();
    }
  }
  void step() {
    now++;
    for (size_t i = 0; i < answers.size();) {
      if (static_cast<int32_t>(now - answers[i].at) >= 0) {
        const Report report = answers[i].report;
        answers.erase(answers.begin() + i);
        driver.on_report(report.data(), report.size(), now);
      } else {
        i++;
      }
    }
    driver.tick(now);
    supply.update(now);
    if (supply.output_on) {
      ever_on = true;
      highest_on = std::max(highest_on, supply.live().voltage_mv);
    }
  }
  void run(int ms) {
    while (ms-- > 0)
      step();
  }
  void settle() {
    for (int i = 0; i < 10000 && driver.busy(); i++)
      step();
    CHECK(!driver.busy());
    run(200);
  }
  struct Answer {
    uint32_t at;
    Report report;
  };
  std::vector<Answer> answers;
};

static void test_frames() {
  // Frames recorded from real hardware by the dp100-studio project
  const auto starts_with = [](const Report &report, std::initializer_list<int> bytes) {
    size_t i = 0;
    for (int byte : bytes)
      if (report[i++] != byte)
        return false;
    return true;
  };
  CHECK(starts_with(encode_frame(DIR_HOST, OP_BASIC_INFO, nullptr, 0), {0xFB, 0x30, 0, 0, 0x31, 0x0F, 0}));
  CHECK(starts_with(encode_frame(DIR_HOST, OP_DEVICE_INFO, nullptr, 0), {0xFB, 0x10, 0, 0, 0x30, 0xC5, 0}));
  CHECK(starts_with(encode_frame(DIR_HOST, OP_SYSTEM_INFO, nullptr, 0), {0xFB, 0x40, 0, 0, 0x30, 0xD4, 0}));
  const uint8_t live = SET_READ_LIVE;
  CHECK(starts_with(encode_frame(DIR_HOST, OP_BASIC_SET, &live, 1), {0xFB, 0x35, 0, 1, 0x80, 0xCE, 0x28, 0}));

  const uint8_t info[] = {0x94, 0x23, 0, 0, 0, 0, 0x6A, 0x22, 0x19, 0x01, 0x14, 0x01, 0xCF, 0x13, 0x02, 0x00};
  Reading reading;
  CHECK(reading.decode(info, sizeof(info)));
  CHECK(reading.input_mv == 9108 && reading.max_voltage_mv == 8810 && reading.temperature1 == 281);
  CHECK(reading.rail_5v_mv == 5071 && !reading.output_on() && reading.fault == FAULT_NONE);

  const uint8_t set[] = {0x00, 0x00, 0xBA, 0x09, 0xF4, 0x01, 0x24, 0x77, 0xBA, 0x13};
  Setpoints setpoints;
  CHECK(setpoints.decode(set, sizeof(set)));
  CHECK(setpoints.voltage_mv == 2490 && setpoints.current_ma == 500 && setpoints.ovp_mv == 30500 &&
        setpoints.ocp_ma == 5050);
  CHECK(memcmp(setpoints.encode(0).data(), set, sizeof(set)) == 0);

  const uint8_t system[] = {0x50, 0x00, 0x1A, 0x04, 0x02, 0x02, 0x01, 0x00};
  SystemSettings settings;
  CHECK(settings.decode(system, sizeof(system)));
  CHECK(settings.otp_c == 80 && settings.opp_dw == 1050 && settings.reverse_protection && !settings.auto_output);
  std::array<uint8_t, 8> encoded;
  CHECK(settings.encode(encoded) == 8 && memcmp(encoded.data(), system, 8) == 0);
  CHECK(settings.decode(system, 6) && settings.encode(encoded) == 6);

  Report report = encode_frame(DIR_DEVICE, OP_BASIC_INFO, info, sizeof(info));
  Frame frame;
  CHECK(decode_frame(DIR_DEVICE, report.data(), report.size(), frame) && frame.length == 16);
  CHECK(!decode_frame(DIR_HOST, report.data(), report.size(), frame));
  CHECK(!decode_frame(DIR_DEVICE, report.data(), 10, frame));
  report[7] ^= 1;
  CHECK(!decode_frame(DIR_DEVICE, report.data(), report.size(), frame));
  report[3] = 0xFF;
  CHECK(!decode_frame(DIR_DEVICE, report.data(), report.size(), frame));
}

static void test_connect() {
  Bench bench;
  CHECK(bench.driver.setpoints().voltage_mv == 5000);
  CHECK(bench.driver.preset(4).voltage_mv == 12000);
  CHECK(bench.driver.system().opp_dw == 1050);
  CHECK(std::string(bench.driver.device().model) == "Simulated");
  CHECK(bench.supply.writes == 0);  // looking changes nothing
  bench.run(5000);
  CHECK(bench.supply.writes == 0);
  CHECK(bench.sent.size() > 40 && bench.sent.size() < 70);
}

static void test_setpoints() {
  Bench bench;
  CHECK(bench.driver.set_voltage(12004));
  CHECK(bench.driver.target_voltage_mv() == 12000);  // shows at once, and in steps of 10 mV
  CHECK(bench.driver.set_current(250));
  bench.settle();
  CHECK(bench.supply.live().voltage_mv == 12000 && bench.supply.live().current_ma == 250);
  CHECK(bench.supply.presets[0].voltage_mv == 5000);  // not stored
  CHECK(!bench.ever_on);
  CHECK(!bench.driver.set_voltage(30010));
  CHECK(!bench.driver.set_current(5001));
  CHECK(bench.messages.size() == 2);
}

static void test_output() {
  Bench bench;
  // Setpoints and "on" that belong together arrive together
  bench.driver.set_voltage(3300);
  bench.driver.set_output(true);
  bench.settle();
  CHECK(bench.supply.output_on && bench.highest_on == 3300);
  CHECK(bench.driver.reading().output_on() && bench.driver.reading().voltage_mv == 3300);
  bench.driver.set_voltage(6000);
  bench.settle();
  CHECK(bench.supply.output_on && bench.driver.reading().voltage_mv == 6000);
  bench.driver.set_current(100);
  bench.settle();
  CHECK(bench.driver.reading().mode == MODE_CC && bench.driver.reading().voltage_mv == 1000);
  bench.driver.set_output(false);
  bench.settle();
  CHECK(!bench.supply.output_on && bench.supply.live().voltage_mv == 6000);
  CHECK(bench.messages.empty());
}

static void test_off_goes_first() {
  // Whatever is going on, off has to take effect quickly and stay
  for (int delay = 0; delay < 400; delay += 3) {
    Bench bench;
    bench.driver.set_output(true);
    bench.settle();
    CHECK(bench.supply.output_on);
    bench.driver.set_voltage(7000);
    bench.driver.set_ovp(8000);
    bench.driver.set_current(300);
    bench.driver.set_output(true);
    bench.driver.save_preset(3);
    bench.run(delay);
    CHECK(bench.driver.set_output(false));
    bench.run(200);
    CHECK(!bench.supply.output_on);
    bench.settle();
    CHECK(!bench.supply.output_on);
    // The rest still happens
    CHECK(bench.supply.live().voltage_mv == 7000 && bench.supply.live().current_ma == 300);
    CHECK(bench.supply.live().ovp_mv == 8000 && bench.supply.presets[3].voltage_mv == 7000);
    CHECK(bench.messages.empty());
  }
}

static void test_no_restart_after_trip() {
  // A change of the voltage must not switch the output back on if a protection trips at the same moment
  for (int delay = 0; delay < 300; delay++) {
    Bench bench;
    bench.driver.set_output(true);
    bench.settle();
    bench.driver.set_voltage(5100);
    bench.run(delay);
    bench.supply.fault = FAULT_OTP;
    bench.supply.output_on = false;
    bench.run(10);  // a reading from before the trip may still be in use
    bench.sent.clear();
    bench.run(1000);
    CHECK(!bench.supply.output_on);
    // Its setpoints still say "on", and must not be sent back like that
    for (const Report &report : bench.sent)
      CHECK(!(report[1] == OP_BASIC_SET && report[3] == Setpoints::SIZE && report[5] != 0));
  }
}

static void test_trip() {
  Bench bench;
  bench.driver.set_voltage(6000);
  bench.driver.set_ocp(1000);
  bench.settle();
  CHECK(bench.supply.live().ocp_ma == 1000 && bench.supply.presets[0].ocp_ma == 1000);
  bench.supply.fault = FAULT_OCP;
  bench.run(200);
  CHECK(bench.driver.reading().fault == FAULT_OCP);
  CHECK(!bench.driver.set_output(true));
  CHECK(bench.messages.size() == 1);
  CHECK(bench.driver.clear_fault());
  bench.settle();
  CHECK(bench.supply.fault == FAULT_NONE && !bench.ever_on);
  CHECK(bench.driver.set_output(true));
  bench.settle();
  CHECK(bench.supply.output_on);

  // Trips the moment it is turned on: reported as a trip, not as a failed command, and not tried again
  Bench other;
  other.supply.system.opp_dw = 10;
  other.driver.set_output(true);
  other.settle();
  CHECK(other.driver.reading().fault == FAULT_OPP && !other.supply.output_on);
  CHECK(other.supply.writes == 1 && other.messages.empty());
}

static void test_limits() {
  Bench bench;
  bench.driver.set_output(true);
  bench.settle();
  CHECK(!bench.driver.set_ovp(4000));  // below the setpoint
  CHECK(bench.driver.set_ovp(5500));
  bench.settle();
  CHECK(bench.supply.live().ovp_mv == 5500 && bench.supply.output_on);
  CHECK(bench.driver.setpoints().ovp_mv == 5500);
  CHECK(!bench.driver.set_voltage(6000));
  CHECK(bench.messages.size() == 2);
  // In one go, although the old voltage is above the new limit
  bench.driver.set_voltage(3000);
  CHECK(bench.driver.set_ovp(3300));
  bench.settle();
  CHECK(bench.supply.live().ovp_mv == 3300 && bench.supply.live().voltage_mv == 3000 && bench.supply.output_on);
}

static void test_presets() {
  for (bool bug : {false, true}) {
    Bench bench;
    bench.supply.preset_bug = bug;
    bench.driver.set_voltage(4000);
    bench.driver.set_output(true);
    bench.settle();
    bench.driver.load_preset(6);
    CHECK(bench.driver.target_voltage_mv() == 20000);
    bench.settle();
    CHECK(bench.supply.active == 6 && bench.driver.setpoints().voltage_mv == 20000);
    CHECK(!bench.supply.output_on && !bench.driver.reading().output_on());
    // "On" waits for the preset
    bench.highest_on = 0;
    bench.supply.preset_bug = false;
    bench.driver.load_preset(1);
    bench.driver.set_output(true);
    bench.settle();
    CHECK(bench.supply.output_on && bench.highest_on == 3300);
    // The supply would come back with the 4 V that preset 0 was changed to
    bench.driver.load_preset(0);
    bench.settle();
    CHECK(bench.supply.active == 0 && bench.supply.live().voltage_mv == 5000 && !bench.supply.output_on);
    // Loading the active preset undoes changes
    bench.driver.set_voltage(9000);
    bench.driver.load_preset(0);
    bench.settle();
    CHECK(bench.supply.live().voltage_mv == 5000);

    bench.driver.set_voltage(7770);
    bench.driver.set_current(123);
    bench.driver.save_preset(8);
    bench.settle();
    CHECK(bench.supply.presets[8].voltage_mv == 7770 && bench.driver.preset(8).current_ma == 123);
    CHECK(bench.supply.active == 0 && bench.supply.presets[0].voltage_mv == 5000);
    CHECK(bench.messages.empty());
  }
}

static void test_failed_preset_stops_what_follows() {
  // Turning on with the old setpoints because the preset did not load would be the worst outcome
  Bench bench;
  bench.driver.set_voltage(20000);
  bench.settle();
  bench.supply.ignore_writes = 5;
  bench.driver.load_preset(1);
  bench.driver.set_output(true);
  bench.settle();
  bench.run(1000);
  CHECK(bench.supply.ignore_writes == 0 && bench.messages.size() == 1);
  CHECK(!bench.ever_on);
}

static void test_system() {
  Bench bench;
  SystemSettings settings = bench.driver.system();
  settings.backlight = 4;
  settings.auto_output = true;
  settings.otp_c = 200;
  bench.driver.set_system(settings);
  bench.settle();
  CHECK(bench.supply.system.backlight == 4 && bench.supply.system.auto_output && bench.supply.system.otp_c == 80);
  CHECK(bench.driver.system() == bench.supply.system);
}

static void test_lost_answers() {
  for (int lost = 1; lost <= 3; lost++) {
    for (int offset = 0; offset < 30; offset++) {
      Bench bench;
      bench.driver.set_voltage(9000);
      bench.driver.set_output(true);
      bench.run(offset);
      bench.supply.lose_answers = lost;
      bench.settle();
      CHECK(bench.supply.output_on && bench.supply.live().voltage_mv == 9000);
      CHECK(bench.messages.empty());
      CHECK(bench.supply.writes == 1);
    }
  }
}

static void test_ignored_writes() {
  Bench bench;
  bench.supply.ignore_writes = 1;
  bench.driver.set_voltage(9000);
  bench.settle();
  CHECK(bench.supply.live().voltage_mv == 9000 && bench.messages.empty());
  bench.supply.ignore_writes = 100;
  bench.driver.set_voltage(3000);
  bench.driver.set_output(true);
  bench.settle();
  CHECK(bench.messages.size() == 1 && bench.driver.target_voltage_mv() == 9000);
  bench.supply.ignore_writes = 0;
  bench.run(2000);
  CHECK(!bench.ever_on);
}

static void test_no_answer() {
  Bench bench;
  bench.answering = false;
  bench.run(300);
  bench.driver.set_output(true);
  bench.run(3000);
  CHECK(bench.driver.link() == Link::NO_ANSWER && bench.messages.size() == 1);
  CHECK(!bench.driver.reading().output_on());
  CHECK(!bench.driver.set_output(true));
  bench.answering = true;
  bench.run(2000);
  CHECK(bench.driver.ready() && !bench.ever_on);  // forgotten, not caught up on
}

static void test_reconnect() {
  Bench bench;
  bench.driver.set_output(true);
  bench.driver.disconnect();
  CHECK(bench.messages.size() == 1 && !bench.driver.set_output(true));
  bench.answers.clear();
  bench.run(1000);
  bench.driver.connect(bench.now);
  bench.run(1000);
  CHECK(bench.driver.ready() && !bench.ever_on && bench.supply.writes == 0);
}

static void test_pause() {
  Bench bench;
  bench.driver.set_output(true);
  bench.settle();
  bench.driver.set_paused(true, bench.now);
  bench.sent.clear();
  bench.run(3000);
  CHECK(bench.sent.empty() && bench.supply.output_on && bench.driver.link() == Link::PAUSED);
  bench.supply.live().voltage_mv = 4440;
  bench.driver.set_paused(false, bench.now);
  bench.run(500);
  CHECK(bench.driver.ready() && bench.driver.setpoints().voltage_mv == 4440 && bench.supply.output_on);
}

static void test_holding_a_button() {
  Bench bench;
  bench.driver.set_output(true);
  bench.settle();
  bench.supply.writes = 0;
  for (int i = 0; i < 100; i++) {
    CHECK(bench.driver.set_voltage(bench.driver.target_voltage_mv() + 10));
    bench.run(30);
  }
  CHECK(bench.driver.target_voltage_mv() == 6000);
  bench.settle();
  CHECK(bench.supply.live().voltage_mv == 6000 && bench.supply.output_on && bench.messages.empty());
  CHECK(bench.supply.writes > 10 && bench.supply.writes < 40);
}

static void test_history() {
  History history;
  CHECK(history.line(WINDOW_1_MIN, TRACE_VOLTAGE, 440, 160, 10000).empty());
  uint32_t now = 0xFFFFF000;
  for (int i = 0; i < 6000; i++, now += 100)
    history.add(now, i == 5900 ? 9000 : 5000, 1000);
  CHECK(history.max(WINDOW_1_MIN, TRACE_VOLTAGE) == 9000);
  const auto points = history.line(WINDOW_1_MIN, TRACE_VOLTAGE, 440, 160, 10000);
  int top = 160;
  for (const auto &point : points) {
    CHECK(point.x >= 0 && point.x < 440 && point.y >= 0 && point.y < 160);
    top = std::min(top, point.y);
  }
  CHECK(top == 16);  // a peak of a single reading is there
  CHECK(points.front().x == 0 && points.back().x == 439);
  CHECK(history.line(WINDOW_1_HOUR, TRACE_CURRENT, 440, 160, 2000).front().x > 300);
  history.add(now + 100000, 1, 1);
  CHECK(history.max(WINDOW_1_MIN, TRACE_VOLTAGE) == 1);
  CHECK(history.max(WINDOW_10_MIN, TRACE_VOLTAGE) == 9000);

  Totals totals;
  for (uint32_t t = 0xFFFF0000, i = 0; i <= 36000; i++, t += 100)
    totals.add(t, true, 5000, 2000);
  CHECK(std::fabs(totals.amp_hours() - 2.0f) < 1e-3 && std::fabs(totals.watt_hours() - 10.0f) < 1e-3);
  CHECK(totals.seconds() == 3600);
}

int main() {
  test_frames();
  test_connect();
  test_setpoints();
  test_output();
  test_off_goes_first();
  test_no_restart_after_trip();
  test_trip();
  test_limits();
  test_presets();
  test_failed_preset_stops_what_follows();
  test_system();
  test_lost_answers();
  test_ignored_writes();
  test_no_answer();
  test_reconnect();
  test_pause();
  test_holding_a_button();
  test_history();
  printf("all tests passed (%d checks)\n", checks);
}
