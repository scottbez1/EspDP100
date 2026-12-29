#pragma once

/// Wire format of the ALIENTEK DP100: one frame per 64 byte HID report. No ESPHome and no USB in here, so that the
/// tests can build it on a PC. docs/protocol.md has the details and where they come from.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome::dp100 {

static constexpr uint16_t USB_VID = 0x2E3C;
static constexpr uint16_t USB_PID = 0xAF01;

static constexpr size_t REPORT_SIZE = 64;
static constexpr size_t HEADER_SIZE = 4;
static constexpr size_t CRC_SIZE = 2;
static constexpr size_t MAX_DATA = REPORT_SIZE - HEADER_SIZE - CRC_SIZE;
using Report = std::array<uint8_t, REPORT_SIZE>;

static constexpr uint8_t DIR_HOST = 0xFB;
static constexpr uint8_t DIR_DEVICE = 0xFA;

/// 0x11 to 0x15 update the firmware. Nothing here may ever send them.
enum Opcode : uint8_t {
  OP_DEVICE_INFO = 0x10,
  OP_BASIC_INFO = 0x30,
  OP_BASIC_SET = 0x35,
  /// Reads without data, writes with it. SYSTEM_SET (0x45) exists by name only.
  OP_SYSTEM_INFO = 0x40,
};

/// High nibble of the first BASIC_SET byte; the low one is a preset
enum BasicSetFlag : uint8_t {
  SET_READ_PRESET = 0x00,
  /// Output on or off, voltage and current. The protection limits in the frame are ignored.
  SET_LIVE = 0x20,
  /// Store a preset. For the active one this is also what changes the protection limits.
  SET_SAVE = 0x40,
  SET_READ_LIVE = 0x80,
  SET_ACTIVATE = 0xA0,
};

static constexpr uint8_t PRESET_COUNT = 10;
static constexpr uint16_t MAX_VOLTAGE_MV = 30000;
static constexpr uint16_t MAX_CURRENT_MA = 5000;
static constexpr uint16_t MAX_OVP_MV = 30500;
static constexpr uint16_t MAX_OCP_MA = 5050;
static constexpr uint16_t MAX_OPP_DW = 1050;
static constexpr uint16_t MIN_OTP_C = 50;
static constexpr uint16_t MAX_OTP_C = 80;
static constexpr uint8_t MAX_LEVEL = 4;
/// The supply works in steps of 10 mV
static constexpr uint16_t VOLTAGE_STEP_MV = 10;

/// CRC-16/MODBUS
inline uint16_t crc16(const uint8_t *data, size_t length) {
  uint16_t crc = 0xFFFF;
  while (length--) {
    crc ^= *data++;
    for (int bit = 0; bit < 8; bit++)
      crc = (crc & 1) != 0 ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

inline uint16_t get_u16(const uint8_t *data) { return data[0] | (data[1] << 8); }
inline void put_u16(uint8_t *data, uint16_t value) {
  data[0] = value & 0xFF;
  data[1] = value >> 8;
}

inline Report encode_frame(uint8_t direction, uint8_t opcode, const uint8_t *data, size_t length) {
  Report report{};
  length = std::min(length, MAX_DATA);
  report[0] = direction;
  report[1] = opcode;
  report[3] = length;
  if (length != 0)
    memcpy(&report[HEADER_SIZE], data, length);
  put_u16(&report[HEADER_SIZE + length], crc16(report.data(), HEADER_SIZE + length));
  return report;
}

struct Frame {
  uint8_t opcode;
  const uint8_t *data;
  size_t length;
};

/// `frame` points into `report`
inline bool decode_frame(uint8_t direction, const uint8_t *report, size_t size, Frame &frame) {
  if (size < HEADER_SIZE + CRC_SIZE || report[0] != direction)
    return false;
  const size_t length = report[3];
  if (HEADER_SIZE + length + CRC_SIZE > size)
    return false;
  if (crc16(report, HEADER_SIZE + length) != get_u16(report + HEADER_SIZE + length))
    return false;
  frame = {report[1], report + HEADER_SIZE, length};
  return true;
}

struct DeviceInfo {
  static constexpr size_t SIZE = 40;
  char model[17]{};
  /// Versions are ten times the number: 14 is 1.4
  uint16_t hardware{0};
  uint16_t firmware{0};
  uint16_t bootloader{0};

  bool decode(const uint8_t *data, size_t length) {
    if (length < SIZE)
      return false;
    size_t i = 0;
    for (; i < 16 && data[i] >= 0x20 && data[i] < 0x7F; i++)
      this->model[i] = data[i];
    this->model[i] = '\0';
    this->hardware = get_u16(data + 16);
    this->firmware = get_u16(data + 18);
    this->bootloader = get_u16(data + 20);
    return true;
  }
};

enum Mode : uint8_t {
  MODE_CC = 0,
  MODE_CV = 1,
  MODE_OFF = 2,
  MODE_NO_INPUT = 0x82,
};

enum Fault : uint8_t {
  FAULT_NONE = 0,
  FAULT_OVP = 1,
  FAULT_OCP = 2,
  FAULT_OPP = 3,
  FAULT_OTP = 4,
  FAULT_REP = 5,
  FAULT_UVP = 6,
};

struct Reading {
  static constexpr size_t SIZE = 16;
  uint16_t input_mv{0};
  uint16_t voltage_mv{0};
  uint16_t current_ma{0};
  /// The most the present input voltage allows
  uint16_t max_voltage_mv{0};
  /// 0.1 °C
  int16_t temperature1{0};
  int16_t temperature2{0};
  uint16_t rail_5v_mv{0};
  uint8_t mode{MODE_OFF};
  uint8_t fault{FAULT_NONE};

  /// The state byte of the setpoints can be out of date; this is what the output does
  bool output_on() const { return this->mode == MODE_CC || this->mode == MODE_CV; }
  bool has_input() const { return this->mode != MODE_NO_INPUT && this->fault != FAULT_UVP; }
  float power_w() const { return this->voltage_mv * 1e-3f * this->current_ma * 1e-3f; }
  float temperature_c() const { return std::max(this->temperature1, this->temperature2) * 0.1f; }

  bool decode(const uint8_t *data, size_t length) {
    if (length < SIZE)
      return false;
    this->input_mv = get_u16(data);
    this->voltage_mv = get_u16(data + 2);
    this->current_ma = get_u16(data + 4);
    this->max_voltage_mv = get_u16(data + 6);
    this->temperature1 = static_cast<int16_t>(get_u16(data + 8));
    this->temperature2 = static_cast<int16_t>(get_u16(data + 10));
    this->rail_5v_mv = get_u16(data + 12);
    this->mode = data[14];
    this->fault = data[15];
    return true;
  }
};

struct Setpoints {
  static constexpr size_t SIZE = 10;
  uint8_t preset{0};
  bool on{false};
  uint16_t voltage_mv{0};
  uint16_t current_ma{0};
  uint16_t ovp_mv{0};
  uint16_t ocp_ma{0};

  bool operator==(const Setpoints &) const = default;

  bool decode(const uint8_t *data, size_t length) {
    if (length < SIZE)
      return false;
    this->preset = data[0] & 0x0F;
    this->on = data[1] != 0;
    this->voltage_mv = get_u16(data + 2);
    this->current_ma = get_u16(data + 4);
    this->ovp_mv = get_u16(data + 6);
    this->ocp_ma = get_u16(data + 8);
    return true;
  }
  std::array<uint8_t, SIZE> encode(uint8_t flag) const {
    std::array<uint8_t, SIZE> data{};
    data[0] = flag | this->preset;
    data[1] = this->on ? 1 : 0;
    put_u16(&data[2], this->voltage_mv);
    put_u16(&data[4], this->current_ma);
    put_u16(&data[6], this->ovp_mv);
    put_u16(&data[8], this->ocp_ma);
    return data;
  }
};

struct SystemSettings {
  static constexpr size_t SIZE = 8;
  /// Firmware before 1.3 knows neither reverse protection nor output at power-up
  static constexpr size_t OLD_SIZE = 6;
  uint16_t otp_c{MAX_OTP_C};
  /// 0.1 W
  uint16_t opp_dw{MAX_OPP_DW};
  uint8_t backlight{0};
  uint8_t volume{0};
  bool reverse_protection{false};
  bool auto_output{false};
  bool extended{false};

  bool operator==(const SystemSettings &) const = default;

  bool decode(const uint8_t *data, size_t length) {
    if (length < OLD_SIZE)
      return false;
    this->otp_c = get_u16(data);
    this->opp_dw = get_u16(data + 2);
    this->backlight = data[4];
    this->volume = data[5];
    this->extended = length >= SIZE;
    this->reverse_protection = this->extended && data[6] != 0;
    this->auto_output = this->extended && data[7] != 0;
    return true;
  }
  size_t encode(std::array<uint8_t, SIZE> &data) const {
    put_u16(&data[0], this->otp_c);
    put_u16(&data[2], this->opp_dw);
    data[4] = this->backlight;
    data[5] = this->volume;
    data[6] = this->reverse_protection ? 1 : 0;
    data[7] = this->auto_output ? 1 : 0;
    return this->extended ? SIZE : OLD_SIZE;
  }
};

}  // namespace esphome::dp100
