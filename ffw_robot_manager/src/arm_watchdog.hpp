// Copyright 2026 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
#pragma once

#include <algorithm>
#include <atomic>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"

namespace ffw_robot_manager
{
// The device tick is a 15-bit millisecond counter. A first reading, an
// ambiguous long interval or a backwards jump only establishes a baseline.
inline bool advance_tick(double tick, int & previous)
{
  if (!std::isfinite(tick) || tick < 0 || tick > 32767 || tick != std::trunc(tick)) {
    return false;
  }
  const int current = static_cast<int>(tick);
  const int delta = (current - previous + 32768) % 32768;
  const bool advanced = previous >= 0 && delta > 0 && delta < 16384;
  previous = current;
  return advanced;
}

// A failed read can still report a successful group response between reports.
// Receipt of the diagnostics message alone never feeds this watchdog.
class ArmWatchdog
{
public:
  ArmWatchdog(const std::string & component, int64_t now_ms)
  : bus_(component + "/bus"), last_rx_ms_(now_ms), last_report_ms_(now_ms) {}

  // Only the subscription writes. Each activation has its own watchdog.
  void observe(
    const diagnostic_msgs::msg::DiagnosticArray & msg, int64_t now_ms, int64_t ros_now_ns)
  {
    const auto & stamp = msg.header.stamp;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u || ros_now_ns < 0) {return;}
    const int64_t transit_ns = ros_now_ns - (stamp.sec * 1000000000LL + stamp.nanosec);
    if (transit_ns < 0 || transit_ns > timeout_ms * 1000000) {return;}
    for (const auto & status : msg.status) {
      if (status.name != bus_) {continue;}
      uint64_t responses = 0;
      int64_t age = -1;
      bool running = false;
      for (const auto & field : status.values) {
        if (field.key == "phase") {
          running = field.value == "RUNNING";
        } else if (field.key == "valid_group_responses") {
          if (!parse(field.value, responses)) {return;}
        } else if (field.key == "last_valid_response_age_ms") {
          if (!parse(field.value, age)) {return;}
        }
      }
      if (!running || responses == 0 || responses < responses_ || age < 0 ||
        age > timeout_ms - transit_ns / 1000000)
      {
        return;
      }
      const int64_t reported = now_ms - transit_ns / 1000000;
      if (reported > last_report_ms_.load(std::memory_order_relaxed)) {
        last_report_ms_.store(reported, std::memory_order_relaxed);
      }
      if (responses == responses_) {return;}
      responses_ = responses;
      const int64_t rx = reported - age;
      if (rx > last_rx_ms_.load(std::memory_order_relaxed)) {
        last_rx_ms_.store(rx, std::memory_order_relaxed);
      }
      return;
    }
  }

  bool expired(int64_t now_ms, int64_t both_ticks_ms = -1) const
  {
    // Advancing ticks can show recovery before the next bus report arrives.
    // Losing diagnostics altogether must still trip the watchdog.
    const auto last_rx = last_rx_ms_.load(std::memory_order_relaxed);
    return now_ms - last_report_ms_.load(std::memory_order_relaxed) > timeout_ms ||
           now_ms - std::max(last_rx, both_ticks_ms) > timeout_ms;
  }

private:
  template<typename T>
  static bool parse(const std::string & text, T & value)
  {
    const char * end = text.data() + text.size();
    const auto result = std::from_chars(text.data(), end, value);
    return result.ec == std::errc{} && result.ptr == end;
  }

  static constexpr int64_t timeout_ms = 500;
  const std::string bus_;
  uint64_t responses_ = 0;
  std::atomic<int64_t> last_rx_ms_;
  std::atomic<int64_t> last_report_ms_;
};
}  // namespace ffw_robot_manager
