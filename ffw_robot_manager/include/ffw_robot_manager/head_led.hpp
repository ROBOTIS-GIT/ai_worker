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

  enum class Indication : uint8_t
  {
    Starting, TimedOut, Incomplete, Switching, Ready, Fault, Stopped
  };
  enum class Mode : uint8_t {Starting, Switching, Model, Teleop, Left, Right, Both, Idle, Error};

  Mode mode() const {return mode_.load(std::memory_order_relaxed);}

  // Called from update() or after it has stopped, never from a ROS callback.
  Values values(Indication state, int64_t now_ms)
  {
    const auto current = mode();
    if (state != Indication::Ready) {ready_since_ms_ = -1;}
    if (state == Indication::Fault || current == Mode::Error) {return error_color();}
    if (state == Indication::Stopped) {return color(0, 255, 255, LedMode::RGB);}
    if (state == Indication::TimedOut) {return color(255, 0, 0, LedMode::RGB);}
    if (state == Indication::Incomplete) {return color(255, 72, 0, LedMode::RGB_BLINK);}
    if (state == Indication::Starting || current == Mode::Starting || current == Mode::Idle) {
      return color(255, 72, 0, LedMode::RGB_BREATHE);
    }
    if (state == Indication::Switching || current == Mode::Switching) {
      return color(128, 0, 255, LedMode::RGB_BLINK);
    }
    // Interleave a host-generated pulse with the original source indication.
    // A board can keep a static color or a firmware effect after its writer dies.
    // Only repeated green-to-source transitions advertise a live bringup.
    if (ready_since_ms_ < 0) {ready_since_ms_ = now_ms;}
    if ((now_ms - ready_since_ms_) % 4000 < 600) {
      return color(0, 255, 0, LedMode::RGB);
    }
    if (current == Mode::Model) {return color(0, 255, 255, LedMode::RGB_BREATHE);}

    const double blue = swerve_.load(std::memory_order_relaxed) ? 0.0 : 255.0;
    const bool left = current == Mode::Left || current == Mode::Both;
    const bool right = current == Mode::Right || current == Mode::Both;
    return {{255, 255, blue, 255, 255, blue,
      static_cast<double>(left ? LedMode::RGB : LedMode::RGB_BREATHE),
      static_cast<double>(right ? LedMode::RGB : LedMode::RGB_BREATHE)}};
  }

private:
  static Values error_color() {return color(255, 0, 0, LedMode::RGB_BLINK);}

  static Mode mode_for(const Status & status)
  {
    if (status.state == Status::STATE_ERROR ||
      status.left_preset_state == Status::PRESET_ERROR ||
      status.right_preset_state == Status::PRESET_ERROR ||
      status.left_initial_pose_state == Status::INITIAL_POSE_ERROR ||
      status.right_initial_pose_state == Status::INITIAL_POSE_ERROR)
    {
      return Mode::Error;
    }
    const auto & source = status.control_source;
    if (source == Status::CONTROL_SOURCE_STARTING) {return Mode::Starting;}
    if (source == Status::CONTROL_SOURCE_SWITCHING) {return Mode::Switching;}
    if (status.state == Status::STATE_LOADING || status.state == Status::STATE_ACTIVATING) {
      return Mode::Switching;
    }
    if (status.state != Status::STATE_HOLDING && status.state != Status::STATE_ACTIVE) {
      return Mode::Idle;
    }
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

  int64_t ready_since_ms_ = -1;
  std::atomic<Mode> mode_{Mode::Starting};
  std::atomic<bool> swerve_{false};
};
}  // namespace ffw_robot_manager

#endif  // FFW_ROBOT_MANAGER__HEAD_LED_HPP_
