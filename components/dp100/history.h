#pragma once

/// Voltage and current over the last minute, ten minutes and hour, and what has been delivered in total

#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

namespace esphome::dp100 {

enum Trace : uint8_t { TRACE_VOLTAGE, TRACE_CURRENT };
enum Window : uint8_t { WINDOW_1_MIN, WINDOW_10_MIN, WINDOW_1_HOUR };

struct Point {
  int x;
  int y;
};

class History {
 public:
  static constexpr size_t COLUMNS = 220;
  static constexpr size_t WINDOWS = 3;

  void clear() {
    for (auto &tier : this->tiers_)
      tier.count = 0;
  }

  void add(uint32_t now, uint16_t voltage_mv, uint16_t current_ma) {
    static constexpr uint32_t SECONDS[WINDOWS] = {60, 600, 3600};
    const uint16_t values[2] = {voltage_mv, current_ma};
    for (size_t i = 0; i < WINDOWS; i++) {
      Tier &tier = this->tiers_[i];
      const uint32_t period = SECONDS[i] * 1000 / COLUMNS;
      const uint32_t passed = tier.count == 0 ? 0 : (now - tier.started) / period;
      if (tier.count == 0 || passed >= COLUMNS) {
        // Nothing yet, or so long ago that none of it is in the window any more
        tier.head = 0;
        tier.count = 1;
        tier.started = now;
        tier.version++;
        tier.columns[0].set(values);
      } else if (passed != 0) {
        // Columns that were skipped show the value that came after them
        for (uint32_t n = 0; n < passed; n++) {
          tier.head = (tier.head + 1) % COLUMNS;
          tier.columns[tier.head].set(values);
        }
        tier.count = std::min<size_t>(tier.count + passed, COLUMNS);
        tier.started += passed * period;
        tier.version++;
      } else {
        tier.columns[tier.head].add(values);
      }
    }
  }

  /// Changes when there is something new to draw
  uint32_t version(Window window) const { return this->tiers_[window].version; }

  uint16_t max(Window window, Trace trace) const {
    const Tier &tier = this->tiers_[window];
    uint16_t result = 0;
    for (size_t i = 0; i < tier.count; i++)
      result = std::max(result, tier.at(i).max[trace]);
    return result;
  }

  /// A line from old to new, for a picture of this size with 0 at the bottom and `top` at the upper edge. The newest
  /// point is at the right. Each column spans its lowest to its highest value, so that short peaks stay visible.
  std::vector<Point> line(Window window, Trace trace, int width, int height, uint32_t top) const {
    const Tier &tier = this->tiers_[window];
    std::vector<Point> points;
    points.reserve(tier.count * 2);
    const auto y = [&](uint32_t value) {
      return top == 0 ? height - 1 : static_cast<int>(height - 1 - std::min(value, top) * (height - 1) / top);
    };
    for (size_t i = tier.count; i-- > 0;) {
      const Column &column = tier.at(i);
      const int x = width - 1 - static_cast<int>(i * (width - 1) / (COLUMNS - 1));
      int first = y(column.min[trace]), second = y(column.max[trace]);
      // Continue from the nearer end
      if (!points.empty() && std::abs(points.back().y - second) < std::abs(points.back().y - first))
        std::swap(first, second);
      points.push_back({x, first});
      if (second != first)
        points.push_back({x, second});
    }
    return points;
  }

 protected:
  struct Column {
    uint16_t min[2];
    uint16_t max[2];
    void set(const uint16_t *values) {
      for (int i = 0; i < 2; i++)
        this->min[i] = this->max[i] = values[i];
    }
    void add(const uint16_t *values) {
      for (int i = 0; i < 2; i++) {
        this->min[i] = std::min(this->min[i], values[i]);
        this->max[i] = std::max(this->max[i], values[i]);
      }
    }
  };
  struct Tier {
    std::array<Column, COLUMNS> columns{};
    size_t head{0};
    size_t count{0};
    uint32_t started{0};
    uint32_t version{0};
    /// 0 is the newest
    const Column &at(size_t age) const { return this->columns[(this->head + COLUMNS - age) % COLUMNS]; }
  };
  std::array<Tier, WINDOWS> tiers_{};
};

/// Charge, energy and time while the output is on
class Totals {
 public:
  void clear() {
    this->mams_ = this->uwms_ = this->on_ms_ = 0;
  }
  /// Forget the time since the last reading, for when there was none for a while
  void interrupt() { this->has_last_ = false; }

  void add(uint32_t now, bool on, uint16_t voltage_mv, uint16_t current_ma) {
    if (on && this->has_last_) {
      const uint32_t elapsed = now - this->last_;
      this->on_ms_ += elapsed;
      this->mams_ += static_cast<uint64_t>(current_ma) * elapsed;
      this->uwms_ += static_cast<uint64_t>(voltage_mv) * current_ma * elapsed;
    }
    this->last_ = now;
    this->has_last_ = on;
  }

  float amp_hours() const { return this->mams_ / 3.6e9; }
  float watt_hours() const { return this->uwms_ / 3.6e12; }
  uint32_t seconds() const { return this->on_ms_ / 1000; }

 protected:
  // mA x ms, uW x ms
  uint64_t mams_{0};
  uint64_t uwms_{0};
  uint64_t on_ms_{0};
  uint32_t last_{0};
  bool has_last_{false};
};

}  // namespace esphome::dp100
