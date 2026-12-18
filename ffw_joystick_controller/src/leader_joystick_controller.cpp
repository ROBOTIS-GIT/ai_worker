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

#include "leader_joystick_controller/leader_joystick_controller.hpp"

#include <string>
#include <chrono>

#include "std_msgs/msg/string.hpp"

namespace leader_joystick_controller
{
namespace
{
constexpr char kHeadControlMode[] = "head_control";
constexpr char kSwerveMode[] = "swerve";
}  // namespace

controller_interface::CallbackReturn LeaderJoystickController::on_init()
{
  const auto result = joystick_controller::JoystickController::on_init();
  if (result != controller_interface::CallbackReturn::SUCCESS) {
    return result;
  }

  try {
    leader_param_listener_ = std::make_shared<ParamListener>(get_node());
    leader_params_ = leader_param_listener_->get_params();
  } catch (const std::exception & error) {
    fprintf(stderr, "Exception thrown during leader joystick init: %s\n", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeaderJoystickController::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  const auto result = joystick_controller::JoystickController::on_configure(previous_state);
  if (result != controller_interface::CallbackReturn::SUCCESS) {
    return result;
  }

  if (!leader_param_listener_) {
    RCLCPP_ERROR(get_node()->get_logger(), "Leader parameter listener is not initialized");
    return controller_interface::CallbackReturn::ERROR;
  }
  leader_params_ = leader_param_listener_->get_params();

  if (leader_params_.style != "default" && leader_params_.style != "advanced") {
    RCLCPP_ERROR(get_node()->get_logger(), "style must be 'default' or 'advanced'");
    return controller_interface::CallbackReturn::ERROR;
  }

  if (leader_params_.pedal) {
    pedal_buffer_.writeFromNonRT(PedalSample{});
    pedal_subscription_ = get_node()->create_subscription<std_msgs::msg::UInt8>(
      "foot_switch/state", rclcpp::QoS(1),
      [this](const std_msgs::msg::UInt8 & msg) {
        pedal_buffer_.writeFromNonRT(PedalSample{
          msg.data < kUnavailable ? msg.data : kUnavailable,
          std::chrono::steady_clock::now()});
      });
  }
  if (leader_params_.teleoperation_toggle_enabled) {
    current_mode_ = leader_params_.pedal ? kSwerveMode : kHeadControlMode;
    teleoperation_command_pub_ =
      get_node()->create_publisher<robotis_interfaces::msg::TeleoperationCommand>(
      leader_params_.teleoperation_command_topic, 10);
    const auto source_state_qos =
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    leader_action_enabled_ = false;
    last_source_for_log_.clear();
    previous_motion_enabled_ = false;
    source_subscription_ = get_node()->create_subscription<std_msgs::msg::String>(
      leader_params_.command_source_state_topic, source_state_qos,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        source_last_seen_ = std::chrono::steady_clock::now();
        const bool previously_enabled = leader_action_enabled_.load();
        leader_action_enabled_.store(msg->data == "teleop");
        if (msg->data != last_source_for_log_ ||
        (msg->data == "teleop" && !previously_enabled))
        {
          RCLCPP_INFO(get_node()->get_logger(), "Control source: %s; leader motion %s",
            msg->data == "model_action" ? "external" : msg->data.c_str(),
            msg->data == "teleop" ? "enabled" : "disabled");
          last_source_for_log_ = msg->data;
        }
      });
    source_client_ = get_node()->create_client<std_srvs::srv::Trigger>(
      leader_params_.toggle_source_service);
    source_request_pending_ = false;
    source_request_timer_ = get_node()->create_wall_timer(
      std::chrono::milliseconds(20), [this]() {
        if (std::chrono::steady_clock::now() - source_last_seen_ >
        std::chrono::milliseconds(500))
        {
          if (leader_action_enabled_.load()) {
            RCLCPP_WARN(get_node()->get_logger(),
              "Control source heartbeat lost; leader motion disabled");
          }
          leader_action_enabled_.store(false);
          if (source_request_in_flight_) {
            source_client_->remove_pending_request(source_request_id_);
            source_request_in_flight_ = false;
          }
        }
        if (!source_request_pending_.exchange(false) || source_request_in_flight_) {return;}
        if (!source_client_->service_is_ready()) {
          RCLCPP_WARN(get_node()->get_logger(),
            "Control source change not sent: service '%s' is unavailable",
            source_client_->get_service_name());
          return;
        }
        source_request_in_flight_ = true;
        const auto pending = source_client_->async_send_request(
          std::make_shared<std_srvs::srv::Trigger::Request>(),
          [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
            source_request_in_flight_ = false;
            const auto response = future.get();
            if (!response->success) {
              RCLCPP_WARN(get_node()->get_logger(), "%s", response->message.c_str());
            } else {
              RCLCPP_INFO(get_node()->get_logger(), "%s", response->message.c_str());
            }
          });
        source_request_id_ = pending.request_id;
      });
  }
  both_tact_press_start_time_ = rclcpp::Time(0);
  both_tact_long_press_triggered_ = false;
  teleoperation_request_id_ = 0;

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Leader joystick controller configured (style=%s, pedal=%s, button hold: %.2f s)",
    leader_params_.style.c_str(), leader_params_.pedal ? "true" : "false",
    leader_params_.pedal ? params_.long_press_duration :
    leader_params_.teleoperation_toggle_long_press_duration);
  return controller_interface::CallbackReturn::SUCCESS;
}

LeaderJoystickController::JoystickDeadzones
LeaderJoystickController::sample_joystick_deadzones()
{
  if (!leader_params_.pedal) {
    return {params_.deadzone, params_.deadzone};
  }
  // Sample once per update so both sticks and the button decoder see the same pedal state.
  const auto & sample = *pedal_buffer_.readFromRT();
  pedal_position_ =
    std::chrono::steady_clock::now() - sample.received <= std::chrono::milliseconds(250) ?
    sample.position : kUnavailable;
  return {
    (pedal_position_ & kLeft) ? 0.6 : 1.0,
    (pedal_position_ & kRight) ? 0.6 : 1.0};
}

void LeaderJoystickController::publish_teleoperation_toggle(const std::string & target_arm)
{
  if (!teleoperation_command_pub_ || !leader_action_enabled_) {
    RCLCPP_INFO(get_node()->get_logger(),
      "Teleoperation toggle for %s ignored: teleop source is not active", target_arm.c_str());
    return;
  }

  robotis_interfaces::msg::TeleoperationCommand command;
  command.request_id = ++teleoperation_request_id_;
  command.target_arm = target_arm;
  command.command = robotis_interfaces::msg::TeleoperationCommand::COMMAND_TOGGLE;
  teleoperation_command_pub_->publish(command);
  RCLCPP_INFO(get_node()->get_logger(),
    "Teleoperation toggle requested for %s", target_arm.c_str());
}

void LeaderJoystickController::toggle_leader_action_output()
{
  source_request_pending_.store(true);
  // Cyclo performs the source handoff; this controller waits for its /source heartbeat.
}

void LeaderJoystickController::handle_arm_button(const std::string & arm, bool long_press)
{
  if (leader_params_.pedal) {
    if (gesture_pedal_ == kUnavailable) {
      return;
    }
    if (!long_press && gesture_pedal_ == 0) {
      publish_teleoperation_toggle(arm);
      return;
    }
    if (!long_press && !(gesture_pedal_ & kMiddle)) {
      return;
    }
  } else if (long_press) {
    if (leader_params_.style == "advanced") {
      publish_teleoperation_toggle(arm);
    }
    return;
  }
  std_msgs::msg::String event;
  event.data = long_press ? arm + "_long_time" : arm;
  tact_trigger_pub_->publish(event);
}

void LeaderJoystickController::handle_tact_switches(
  bool left_tact_pressed, bool right_tact_pressed, const rclcpp::Time & current_time)
{
  if (!leader_params_.teleoperation_toggle_enabled) {
    joystick_controller::JoystickController::handle_tact_switches(
      left_tact_pressed, right_tact_pressed, current_time);
    return;
  }

  // left=bit1, right=bit0: 00=none, 01=right, 10=left, 11=both
  const uint8_t current_state =
    (left_tact_pressed ? 2 : 0) | (right_tact_pressed ? 1 : 0);
  const uint8_t prev_state =
    (prev_left_tact_switch_ ? 2 : 0) | (prev_right_tact_switch_ ? 1 : 0);

  if (prev_state == 0) {
    gesture_pedal_ = pedal_position_;
  } else if (pedal_position_ != gesture_pedal_) {
    // A release or disconnect mid-click must not turn a recording click into arm motion.
    gesture_pedal_ = kUnavailable;
  }

  const bool individual_long_press_triggered =
    left_tact_long_press_triggered_ || right_tact_long_press_triggered_;
  if (current_state == 3 && !individual_long_press_triggered) {
    if (!both_pressed_flag_ || (prev_state != 3 && !both_tact_long_press_triggered_)) {
      both_tact_press_start_time_ = current_time;
    } else if (!both_tact_long_press_triggered_) {
      const auto press_duration = current_time - both_tact_press_start_time_;
      if (press_duration.seconds() >=
        leader_params_.teleoperation_toggle_long_press_duration)
      {
        both_tact_long_press_triggered_ = true;
        const bool source_toggle_enabled = leader_params_.pedal ?
          gesture_pedal_ != kUnavailable : leader_params_.style == "advanced";
        if (source_toggle_enabled) {
          toggle_leader_action_output();
          RCLCPP_INFO(get_node()->get_logger(), "Control source toggle requested");
        }
      }
    }
  }

  // Remember the chord across staggered releases so it cannot emit a single short click.
  if (current_state == 3) {
    both_pressed_flag_ = true;
  }

  if (left_tact_pressed && !prev_left_tact_switch_) {
    left_tact_press_start_time_ = current_time;
    left_tact_long_press_triggered_ = false;
  }
  if (right_tact_pressed && !prev_right_tact_switch_) {
    right_tact_press_start_time_ = current_time;
    right_tact_long_press_triggered_ = false;
  }

  const double hold_duration = leader_params_.pedal ?
    params_.long_press_duration : leader_params_.teleoperation_toggle_long_press_duration;
  if (left_tact_pressed && !both_pressed_flag_ && !left_tact_long_press_triggered_ &&
    (current_time - left_tact_press_start_time_).seconds() >= hold_duration)
  {
    handle_arm_button("left", true);
    left_tact_long_press_triggered_ = true;
  }
  if (right_tact_pressed && !both_pressed_flag_ && !right_tact_long_press_triggered_ &&
    (current_time - right_tact_press_start_time_).seconds() >= hold_duration)
  {
    handle_arm_button("right", true);
    right_tact_long_press_triggered_ = true;
  }

  // Execute exactly one action after every participating button has been released.
  if (current_state == 0 && prev_state != 0) {
    if (both_pressed_flag_) {
      if (
        !both_tact_long_press_triggered_ &&
        !left_tact_long_press_triggered_ && !right_tact_long_press_triggered_)
      {
        if (leader_action_enabled_.load() &&
          (!leader_params_.pedal || (gesture_pedal_ & (kLeft | kRight))))
        {
          std_msgs::msg::String mode_msg;
          current_mode_ = current_mode_ == kHeadControlMode ? kSwerveMode : kHeadControlMode;
          mode_msg.data = current_mode_;
          mode_pub_->publish(mode_msg);
          RCLCPP_INFO(
            get_node()->get_logger(), "Joystick mode: %s", current_mode_.c_str());
        } else if (gesture_pedal_ == 0) {
          publish_teleoperation_toggle(robotis_interfaces::msg::TeleoperationCommand::TARGET_BOTH);
        }
      }
    } else if (prev_state == 1 && !right_tact_long_press_triggered_) {
      handle_arm_button("right", false);
    } else if (prev_state == 2 && !left_tact_long_press_triggered_) {
      handle_arm_button("left", false);
    }

    both_pressed_flag_ = false;
    both_tact_long_press_triggered_ = false;
    left_tact_long_press_triggered_ = false;
    right_tact_long_press_triggered_ = false;
  }

  prev_left_tact_switch_ = left_tact_pressed;
  prev_right_tact_switch_ = right_tact_pressed;
  prev_tact_switch_ = (current_state == 3);
}

}  // namespace leader_joystick_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  leader_joystick_controller::LeaderJoystickController,
  controller_interface::ControllerInterface)
