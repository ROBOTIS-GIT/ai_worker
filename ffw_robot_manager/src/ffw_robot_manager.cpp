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

#include "ffw_robot_manager/ffw_robot_manager.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include "bringup_readiness.hpp"
#include "hardware_interface/component_parser.hpp"

namespace ffw_robot_manager
{
namespace
{
const std::array<const char *, 8> led_items = {{
  "Neopixel_Head_Left_Red", "Neopixel_Head_Left_Green", "Neopixel_Head_Left_Blue",
  "Neopixel_Head_Right_Red", "Neopixel_Head_Right_Green", "Neopixel_Head_Right_Blue",
  "Neopixel_Head_Left_Mode", "Neopixel_Head_Right_Mode"
}};

int64_t steady_ms()
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

FfwRobotManager::FfwRobotManager() {}

controller_interface::CallbackReturn FfwRobotManager::on_init()
{
  try {
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration FfwRobotManager::command_interface_configuration()
const
{
  if (monitored_arm_.empty()) {
    return {controller_interface::interface_configuration_type::NONE, {}};
  }
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto * item : led_items) {
    config.names.emplace_back(std::string("led/") + item);
  }
  return config;
}

controller_interface::InterfaceConfiguration FfwRobotManager::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::ALL;
  return config;
}

controller_interface::CallbackReturn FfwRobotManager::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!param_listener_) {
    RCLCPP_ERROR(get_node()->get_logger(), "Error encountered during init");
    return controller_interface::CallbackReturn::ERROR;
  }
  params_ = param_listener_->get_params();

  if (params_.disable_torque_on_error) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "disable_torque_on_error=true requires runtime torque control, which is unavailable");
    return CallbackReturn::ERROR;
  }

  monitored_arm_.clear();
  profile_.reset();
  control_status_sub_.reset();
  source_.reset();
  auto profile = std::make_shared<BringupProfile>();
  profile->hardware = params_.required_hardware;
  profile->controllers = params_.required_controllers;
  profile->startup_ms = params_.bringup_timeout_ms;
  profile->indicate_errors = params_.set_led_error_on_error;
  require_device_ticks_ = false;
  size_t led_sources = 0;
  const auto & description = get_robot_description();
  if (!description.empty()) {
    try {
      for (const auto & hw : hardware_interface::parse_control_resources_from_urdf(description)) {
        profile->buses.push_back(BringupReadiness::bus_for(hw));
        const auto & p = hw.hardware_parameters;
        const auto output = p.find("on_change_byte_gpio");
        if (output != p.end() && output->second == "led") {++led_sources;}
        const auto arm = p.find("ffw_watchdog_source");
        if (arm == p.end() || arm->second != "true") {continue;}
        const auto diag = p.find("diagnostics_enabled");
        if (!monitored_arm_.empty() || diag == p.end() || diag->second != "true") {
          RCLCPP_ERROR(get_node()->get_logger(), "Expected one arm with diagnostics enabled");
          return CallbackReturn::ERROR;
        }
        monitored_arm_ = hw.name;
        require_device_ticks_ =
          hw.hardware_plugin_name == "dynamixel_hardware_interface/DynamixelHardware";
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_node()->get_logger(), "Cannot inspect LED configuration: %s", error.what());
      return CallbackReturn::ERROR;
    }
  }
  if (led_sources != (monitored_arm_.empty() ? 0u : 1u)) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "LED GPIO and arm diagnostics must be configured together");
    return CallbackReturn::ERROR;
  }

  if (!monitored_arm_.empty()) {
    profile->arm = monitored_arm_;
    if (require_device_ticks_ && !BringupReadiness::complete(*profile)) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Incomplete bringup LED profile for %s. Ready indication is disabled.",
        params_.ffw_type.c_str());
    }
    profile_ = std::move(profile);
    // The manager is configured before Cyclo starts. Keep the subscription
    // through deactivation so we never need to request a retained selection.
    source_ = std::make_shared<ControlSource>();
    control_status_sub_ = get_node()->create_subscription<HeadLed::Status>(
      "/control/status", rclcpp::QoS(1).reliable().durability_volatile(),
      [source = source_](const HeadLed::Status & msg, const rclcpp::MessageInfo & info) {
        ControlSource::Gid gid{};
        std::copy_n(info.get_rmw_message_info().publisher_gid.data, gid.size(), gid.begin());
        source->observe(msg, gid);
      });
  }
  setup_battery_monitoring();
  if (require_device_ticks_ && !robot_type_) {return CallbackReturn::ERROR;}

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FfwRobotManager::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!monitored_arm_.empty()) {
    for (size_t i = 0; i < led_items.size(); ++i) {
      const std::string name = std::string("led/") + led_items[i];
      const auto it = std::find_if(command_interfaces_.begin(), command_interfaces_.end(),
          [&](const auto & handle) {return handle.get_name() == name;});
      if (it == command_interfaces_.end()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Missing LED command interface %s", name.c_str());
        return CallbackReturn::ERROR;
      }
      led_command_indices_[i] = static_cast<size_t>(it - command_interfaces_.begin());
    }
    led_applied_ = false;
    led_error_set_ = false;
  }
  error_indices_.clear();
  // Mobile profiles use one tick per battery in the same order as the publishers.
  // A fixed base needs only one tick to observe group recovery between reports.
  device_ticks_.clear();
  for (auto & battery : battery_configurations_) {
    battery.voltage_index = std::numeric_limits<size_t>::max();
    if (require_device_ticks_) {device_ticks_.push_back({battery.interface_name});}
  }
  if (require_device_ticks_ && !battery_monitoring_enabled_) {
    device_ticks_.push_back({"dxl1"});
  }
  for (size_t i = 0; i < state_interfaces_.size(); ++i) {
    const auto & si = state_interfaces_[i];
    const auto & prefix = si.get_prefix_name();
    const auto & interface = si.get_interface_name();
    if (prefix.rfind("dxl", 0) != 0) {continue;}
    if (interface == "Error Code" || interface == "Hardware Error Status") {
      error_indices_.push_back(i);
    }
    for (auto & battery : battery_configurations_) {
      if (prefix != battery.interface_name) {continue;}
      if (interface == "Present Input Voltage") {battery.voltage_index = i;}
    }
    if (interface == "Realtime Tick") {
      for (auto & tick : device_ticks_) {
        if (prefix == tick.interface_name) {tick.index = i;}
      }
    }
  }
  if (require_device_ticks_) {
    const auto count = state_interfaces_.size();
    if (device_ticks_.size() != (battery_monitoring_enabled_ ? 2u : 1u) ||
      std::any_of(device_ticks_.begin(), device_ticks_.end(),
      [count](const auto & tick) {return tick.index >= count;}) ||
      std::any_of(battery_configurations_.begin(), battery_configurations_.end(),
      [count](const auto & b) {return b.voltage_index >= count;}))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Missing arm Realtime Tick or battery voltage");
      return CallbackReturn::ERROR;
    }
  }
  if (profile_) {start_readiness_monitor();}
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FfwRobotManager::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // An arm failure can deactivate the manager while the independent LED bus is still active.
  const auto stop = led_error_set_ ? HeadLed::Indication::Fault : HeadLed::Indication::Stopped;
  if (readiness_ && !apply_led(source_->led.values(stop, steady_ms()))) {
    RCLCPP_WARN(get_node()->get_logger(), "Could not set the shutdown LED commands");
  }
  source_check_.reset();
  activity_sub_.reset();
  diagnostics_sub_.reset();
  joystick_mode_sub_.reset();
  readiness_.reset();
  error_indices_.clear();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type FfwRobotManager::update(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{
  if (readiness_) {
    const auto now_ms = steady_ms();
    const auto tick_progress_ms = require_device_ticks_ ? observe_device_ticks(now_ms) : -1;
    if (!led_error_set_ && params_.set_led_error_on_error) {
      for (const size_t index : error_indices_) {
        const auto value = state_interfaces_[index].get_optional();
        if (value && std::isfinite(*value) && *value != 0.0) {
          led_error_set_ = true;
          break;
        }
      }
    }
    const auto state = readiness_->evaluate(now_ms, tick_progress_ms, led_error_set_);
    const auto values = source_->led.values(state, now_ms);
    if (!led_applied_ || applied_led_ != values) {
      led_applied_ = apply_led(values);
      if (led_applied_) {
        applied_led_ = values;
      } else {
        RCLCPP_WARN_THROTTLE(
          get_node()->get_logger(), *get_node()->get_clock(), 2000,
          "LED command rejected, retrying the latest state");
      }
    }
  }

  // Update battery states if monitoring is enabled
  if (battery_monitoring_enabled_) {
    update_battery_states();
  }

  return controller_interface::return_type::OK;
}

bool FfwRobotManager::apply_led(const HeadLed::Values & values)
{
  bool complete = true;
  for (size_t i = 0; i < values.size(); ++i) {
    const auto index = led_command_indices_[i];
    if (index >= command_interfaces_.size() || !command_interfaces_[index].set_value(values[i])) {
      complete = false;
    }
  }
  return complete;
}

void FfwRobotManager::start_readiness_monitor()
{
  // Diagnostics and lifecycle callbacks belong to this activation only.
  auto node = get_node();
  auto clock = node->get_clock();
  auto monitor = std::make_shared<BringupReadiness>(
    *profile_, source_, steady_ms(), clock->now().nanoseconds());
  readiness_ = monitor;
  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  joystick_mode_sub_ = node->create_subscription<std_msgs::msg::String>(
    "/reference/joystick/mode", qos, [source = source_](const std_msgs::msg::String & msg) {
      source->led.set_swerve(msg.data == "swerve");
    });
  activity_sub_ = node->create_subscription<BringupReadiness::Activity>(
    "controller_manager/activity", qos, [monitor, clock](const BringupReadiness::Activity & msg) {
      monitor->activity(msg, clock->now().nanoseconds());
    });
  diagnostics_sub_ = node->create_subscription<BringupReadiness::Reports>(
    "/diagnostics", rclcpp::QoS(32).best_effort().durability_volatile(),
    [monitor, clock](const BringupReadiness::Reports & msg) {
      monitor->diagnostics(msg, steady_ms(), clock->now().nanoseconds());
    });
  // Cyclo publishes mode changes, not a heartbeat. Check graph ownership outside update().
  std::weak_ptr<rclcpp_lifecycle::LifecycleNode> weak_node = node;
  const std::string topic = control_status_sub_->get_topic_name();
  source_check_ = node->create_wall_timer(std::chrono::milliseconds(250),
      [monitor, source = source_, weak_node, topic, last = std::make_shared<std::string>()]() {
        if (const auto owner = weak_node.lock()) {
          try {
            const auto sources = owner->get_publishers_info_by_topic(topic);
            const auto * gid = sources.size() == 1 ? &sources.front().endpoint_gid() : nullptr;
            source->check(gid, steady_ms());
          } catch (const std::exception &) {
            source->check(nullptr, steady_ms());
          }
          const auto current = monitor->description(steady_ms());
          if (current != *last) {
            RCLCPP_INFO(owner->get_logger(), "Bringup LED %s", current.c_str());
            *last = current;
          }
        }
    });
}

void FfwRobotManager::setup_battery_monitoring()
{
  battery_publishers_.clear();
  battery_configurations_.clear();
  // Create robot type configuration
  robot_type_ = create_robot_type(params_.ffw_type);
  if (!robot_type_) {
    RCLCPP_ERROR(get_node()->get_logger(), "Unknown robot type: %s", params_.ffw_type.c_str());
    battery_monitoring_enabled_ = false;
    return;
  }

  // Check if battery monitoring is enabled for this robot type
  if (robot_type_->is_battery_monitoring_enabled()) {
    battery_monitoring_enabled_ = true;

    // Get battery configurations from robot type
    battery_configurations_ = robot_type_->get_battery_configurations();

    // Create battery state publishers dynamically
    for (const auto & battery_config : battery_configurations_) {
      auto publisher = get_node()->create_publisher<sensor_msgs::msg::BatteryState>(
        battery_config.topic_name, 10);
      battery_publishers_.push_back(publisher);

      RCLCPP_INFO(get_node()->get_logger(), "Created battery publisher for %s at %s",
                  battery_config.name.c_str(), battery_config.topic_name.c_str());
    }

    RCLCPP_INFO(get_node()->get_logger(),
                "Battery monitoring enabled for %s with %zu batteries and model: %s",
                robot_type_->get_type_name().c_str(),
                battery_configurations_.size(),
                robot_type_->get_battery_model()->get_model_name().c_str());
  } else {
    battery_monitoring_enabled_ = false;
    RCLCPP_INFO(get_node()->get_logger(), "Battery monitoring disabled for robot type: %s",
                robot_type_->get_type_name().c_str());
  }
}

int64_t FfwRobotManager::observe_device_ticks(int64_t now_ms)
{
  int64_t progress_ms = now_ms;
  for (auto & device : device_ticks_) {
    const auto tick = state_interfaces_[device.index].get_optional();
    device.new_sample = tick && advance_tick(*tick, device.previous_tick);
    if (device.new_sample) {device.last_progress_ms = now_ms;}
    progress_ms = std::min(progress_ms, device.last_progress_ms);
  }
  return progress_ms;
}

void FfwRobotManager::update_battery_states()
{
  if (!battery_monitoring_enabled_) {
    return;
  }

  // Update all batteries dynamically
  for (size_t i = 0; i < battery_configurations_.size() && i < battery_publishers_.size(); ++i) {
    const auto & battery_config = battery_configurations_[i];
    // DHI holds its state handles during a failed group read. Never give
    // an unchanged device sample a new publication timestamp.
    if (require_device_ticks_ && !device_ticks_[i].new_sample) {continue;}
    auto & publisher = battery_publishers_[i];

    // Check if voltage index is valid (allow 0; ignore unset sentinel SIZE_MAX)
    if (battery_config.voltage_index != std::numeric_limits<size_t>::max() &&
      battery_config.voltage_index < state_interfaces_.size())
    {
      auto voltage_opt = state_interfaces_[battery_config.voltage_index].get_optional();
      if (voltage_opt && std::isfinite(*voltage_opt) && *voltage_opt > 0.0) {
        double voltage = voltage_opt.value();
        double soc_fraction = robot_type_->get_battery_model()->voltage_to_soc(voltage);
        // Prefer explicit frame_id from BatteryInfo when provided; otherwise derive
        const std::string frame_id = !battery_config.frame_id.empty() ?
          battery_config.frame_id :
          (!battery_config.name.empty() ?
          std::string("battery_") + battery_config.name :
          std::string("battery_") + battery_config.interface_name);
        auto battery_state = create_battery_state(voltage, soc_fraction, frame_id);
        publisher->publish(battery_state);
      }
    }
  }
}


sensor_msgs::msg::BatteryState FfwRobotManager::create_battery_state(
  double voltage, double soc, const std::string & frame_id)
{
  sensor_msgs::msg::BatteryState battery_state;
  battery_state.header.stamp = get_node()->now();
  battery_state.header.frame_id = frame_id;
  battery_state.voltage = static_cast<float>(voltage);
  battery_state.percentage = static_cast<float>(soc);
  battery_state.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
  battery_state.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;

  // Set power supply technology based on robot type's battery model
  if (robot_type_ && robot_type_->get_battery_model()) {
    battery_state.power_supply_technology =
      robot_type_->get_battery_model()->get_power_supply_technology();
  } else {
    battery_state.power_supply_technology =
      sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
  }

  battery_state.present = true;

  return battery_state;
}

}  // namespace ffw_robot_manager

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(ffw_robot_manager::FfwRobotManager,
  controller_interface::ControllerInterface)
