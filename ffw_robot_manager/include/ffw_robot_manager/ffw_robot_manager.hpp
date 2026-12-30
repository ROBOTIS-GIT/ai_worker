// Copyright 2025 ROBOTIS CO., LTD.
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
// Author: Woojin Wie

#ifndef FFW_ROBOT_MANAGER__FFW_ROBOT_MANAGER_HPP_
#define FFW_ROBOT_MANAGER__FFW_ROBOT_MANAGER_HPP_


#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "controller_manager_msgs/msg/controller_manager_activity.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "ffw_robot_manager/head_led.hpp"
#include "ffw_robot_manager/ffw_robot_manager_parameters.hpp"
#include "ffw_robot_manager/robot_type.hpp"

namespace ffw_robot_manager
{
struct BringupProfile;
class BringupReadiness;
class ControlSource;

class FfwRobotManager : public controller_interface::ControllerInterface
{
public:
  FfwRobotManager();

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

protected:
  // Resolve handles on activation. No lookups or DXL management requests in update().
  std::vector<size_t> error_indices_;
  bool led_error_set_ = false;

  // Parameter listener and parameters
  std::shared_ptr<ParamListener> param_listener_;
  Params params_;

  // Set only for a robot description which enables the byte GPIO on the sensor port.
  std::string monitored_arm_;
  std::array<size_t, 8> led_command_indices_{};
  std::shared_ptr<const BringupProfile> profile_;
  std::shared_ptr<BringupReadiness> readiness_;
  HeadLed::Values applied_led_{};
  bool led_applied_ = false;
  std::shared_ptr<ControlSource> source_;
  bool apply_led(const HeadLed::Values & values);
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr joystick_mode_sub_;
  rclcpp::Subscription<robotis_interfaces::msg::ControlModeStatus>::SharedPtr control_status_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;
  rclcpp::Subscription<controller_manager_msgs::msg::ControllerManagerActivity>::SharedPtr
    activity_sub_;
  rclcpp::TimerBase::SharedPtr source_check_;
  void start_readiness_monitor();

  struct DeviceTick
  {
    std::string interface_name;
    size_t index{std::numeric_limits<size_t>::max()};
    int previous_tick{-1};
    int64_t last_progress_ms{-1};
    bool new_sample{false};
  };
  std::vector<DeviceTick> device_ticks_;

  // Battery monitoring
  std::vector<rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr> battery_publishers_;
  std::vector<BatteryInfo> battery_configurations_;

  // Robot type configuration
  std::shared_ptr<RobotType> robot_type_;

  bool battery_monitoring_enabled_ = false;
  bool require_device_ticks_ = false;

  // Battery monitoring methods
  void setup_battery_monitoring();
  int64_t observe_device_ticks(int64_t now_ms);
  void update_battery_states();
  sensor_msgs::msg::BatteryState create_battery_state(
    double voltage, double soc, const std::string & frame_id);
};
}  // namespace ffw_robot_manager

#endif  // FFW_ROBOT_MANAGER__FFW_ROBOT_MANAGER_HPP_
