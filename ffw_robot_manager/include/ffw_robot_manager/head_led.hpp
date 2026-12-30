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
#ifndef FFW_ROBOT_MANAGER__HEAD_LED_HPP_
#define FFW_ROBOT_MANAGER__HEAD_LED_HPP_

#include <array>
#include <atomic>
#include <cstdint>

#include "robotis_interfaces/msg/control_mode_status.hpp"

namespace ffw_robot_manager
{
enum class LedMode : uint32_t { OFF = 0, RGB = 1, RGB_BLINK = 2, RGB_BREATHE = 3 };

class HeadLed
{
public:
  using Status = robotis_interfaces::msg::ControlModeStatus;
  using Values = std::array<double, 8>;

  void set_swerve(bool enabled) {swerve_.store(enabled, std::memory_order_relaxed);}

  void set_status(const Status & status)
  {
    mode_.store(mode_for(status), std::memory_order_relaxed);
  }

  Values values(bool fault) const
  {
    const auto mode = mode_.load(std::memory_order_relaxed);
    if (fault || mode == Mode::Error) {return error_color();}
    if (mode == Mode::Starting) {return color(0, 0, 255, LedMode::RGB_BREATHE);}
    if (mode == Mode::Switching) {return color(128, 0, 255, LedMode::RGB_BLINK);}
    if (mode == Mode::Model) {return color(0, 255, 255, LedMode::RGB_BREATHE);}
    if (mode == Mode::Idle) {return color(0, 0, 32, LedMode::RGB);}

    const double blue = swerve_.load(std::memory_order_relaxed) ? 0.0 : 255.0;
    const bool left = mode == Mode::Left || mode == Mode::Both;
    const bool right = mode == Mode::Right || mode == Mode::Both;
    return {{255, 255, blue, 255, 255, blue,
      static_cast<double>(left ? LedMode::RGB : LedMode::RGB_BREATHE),
      static_cast<double>(right ? LedMode::RGB : LedMode::RGB_BREATHE)}};
  }

  static Values shutdown(bool latched_error = false)
  {
    return latched_error ? error_color() : color(0, 255, 255, LedMode::RGB);
  }

private:
  static Values error_color() {return color(255, 0, 0, LedMode::RGB_BLINK);}

  enum class Mode : uint8_t {Starting, Switching, Model, Teleop, Left, Right, Both, Idle, Error};

  static Mode mode_for(const Status & status)
  {
    if (status.state == Status::STATE_ERROR) {return Mode::Error;}
    const auto & source = status.control_source;
    if (source == Status::CONTROL_SOURCE_STARTING) {return Mode::Starting;}
    if (source == Status::CONTROL_SOURCE_SWITCHING) {return Mode::Switching;}
    if (source == Status::CONTROL_SOURCE_MODEL_ACTION) {return Mode::Model;}
    if (source != Status::CONTROL_SOURCE_TELEOP) {return Mode::Idle;}
    if (status.active_arms == Status::ARMS_LEFT) {return Mode::Left;}
    if (status.active_arms == Status::ARMS_RIGHT) {return Mode::Right;}
    if (status.active_arms == Status::ARMS_BOTH) {return Mode::Both;}
    return Mode::Teleop;
  }

  static Values color(double red, double green, double blue, LedMode mode)
  {
    const double value = static_cast<double>(mode);
    return {{red, green, blue, red, green, blue, value, value}};
  }

  std::atomic<Mode> mode_{Mode::Starting};
  std::atomic<bool> swerve_{false};
};
}  // namespace ffw_robot_manager

#endif  // FFW_ROBOT_MANAGER__HEAD_LED_HPP_
