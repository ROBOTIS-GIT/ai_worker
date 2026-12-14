// Copyright 2021 ros2_control development team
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

#include \
  "leader_joint_trajectory_command_broadcaster/leader_joint_trajectory_command_broadcaster.hpp"

#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
#include <functional>
#include <cmath>
#include <algorithm>
#include <iterator>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"
#include "std_msgs/msg/header.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "urdf/model.h"

namespace rclcpp_lifecycle
{
class State;
}  // namespace rclcpp_lifecycle

namespace leader_joint_trajectory_command_broadcaster
{
LeaderJointTrajectoryCommandBroadcaster::~LeaderJointTrajectoryCommandBroadcaster()
{
  pose_reference_bridge_.reset();
}
const auto kUninitializedValue = std::numeric_limits<double>::quiet_NaN();
using hardware_interface::HW_IF_POSITION;

namespace
{
constexpr uint8_t kLeftArm = 1;
constexpr uint8_t kRightArm = 2;
constexpr uint8_t kBothArms = kLeftArm | kRightArm;

// Preserve incoming status text; rename control sources only in displayed logs.
std::string control_log_message(std::string message)
{
  for (const auto & label : {
        std::make_pair("Direct model joint", "Direct external joint"),
        std::make_pair("Model pose", "External pose"),
        std::make_pair("Model action", "External control")})
  {
    const auto offset = message.find(label.first);
    if (offset != std::string::npos) {
      message.replace(offset, std::char_traits<char>::length(label.first), label.second);
    }
  }
  return message;
}

uint8_t arms_from_name(const std::string & name)
{
  if (name == "left") {
    return kLeftArm;
  }
  if (name == "right") {
    return kRightArm;
  }
  if (name == "both") {
    return kBothArms;
  }
  return 0;
}

std::string arms_to_name(const uint8_t arms)
{
  switch (arms & kBothArms) {
    case kLeftArm:
      return "left";
    case kRightArm:
      return "right";
    case kBothArms:
      return "both";
    default:
      return "none";
  }
}

bool initial_pose_state_busy(const uint8_t state)
{
  return state == robotis_interfaces::msg::ControlModeStatus::INITIAL_POSE_WAITING ||
         state == robotis_interfaces::msg::ControlModeStatus::INITIAL_POSE_MOVING;
}

const char * control_state_name(const uint8_t state)
{
  using Status = robotis_interfaces::msg::ControlModeStatus;
  switch (state) {
    case Status::STATE_HOLDING: return "holding";
    case Status::STATE_LOADING: return "loading";
    case Status::STATE_ACTIVATING: return "activating";
    case Status::STATE_ACTIVE: return "active";
    case Status::STATE_ERROR: return "error";
    default: return "unknown";
  }
}

bool preset_state_busy(const uint8_t state)
{
  return state == robotis_interfaces::msg::ControlModeStatus::PRESET_WAITING ||
         state == robotis_interfaces::msg::ControlModeStatus::PRESET_MOVING;
}
}  // namespace

LeaderJointTrajectoryCommandBroadcaster::LeaderJointTrajectoryCommandBroadcaster() {}

controller_interface::CallbackReturn LeaderJointTrajectoryCommandBroadcaster::on_init()
{
  try {
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();
    if (!get_node()->has_parameter("initial_pose_trigger_duration")) {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.description = "Per-arm INIT hold in seconds. Defaults to trigger_duration.";
      get_node()->declare_parameter(
        "initial_pose_trigger_duration", rclcpp::ParameterType::PARAMETER_DOUBLE, descriptor);
    }
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
LeaderJointTrajectoryCommandBroadcaster::command_interface_configuration() const
{
  return controller_interface::InterfaceConfiguration{
    controller_interface::interface_configuration_type::NONE};
}

controller_interface::InterfaceConfiguration LeaderJointTrajectoryCommandBroadcaster::
state_interface_configuration()
const
{
  controller_interface::InterfaceConfiguration state_interfaces_config;

  state_interfaces_config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : params_.left_joints) {
    state_interfaces_config.names.push_back(joint + "/" + HW_IF_POSITION);
  }
  for (const auto & joint : params_.right_joints) {
    state_interfaces_config.names.push_back(joint + "/" + HW_IF_POSITION);
  }
  return state_interfaces_config;
}

controller_interface::CallbackReturn LeaderJointTrajectoryCommandBroadcaster::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!param_listener_) {
    RCLCPP_ERROR(get_node()->get_logger(), "Error encountered during init");
    return controller_interface::CallbackReturn::ERROR;
  }
  params_ = param_listener_->get_params();

  // Older configurations use trigger_duration for both gestures.
  get_node()->get_parameter_or(
    "initial_pose_trigger_duration", initial_pose_trigger_duration_, params_.trigger_duration);
  if (!std::isfinite(initial_pose_trigger_duration_) || initial_pose_trigger_duration_ < 0.0) {
    RCLCPP_ERROR(get_node()->get_logger(), "The per-arm INIT trigger duration must be nonnegative");
    return CallbackReturn::ERROR;
  }

  if (params_.style != "default" && params_.style != "advanced") {
    RCLCPP_ERROR(get_node()->get_logger(), "style must be 'default' or 'advanced'");
    return CallbackReturn::ERROR;
  }

  if (
    params_.enable_teleoperation &&
    (!std::isfinite(params_.slow_start_min_duration) ||
    !std::isfinite(params_.slow_start_max_duration) ||
    !std::isfinite(params_.slow_start_error_for_max_duration) ||
    params_.slow_start_min_duration < 0.0 ||
    params_.slow_start_max_duration < params_.slow_start_min_duration ||
    params_.slow_start_error_for_max_duration <= 0.0))
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Slow-start durations must satisfy 0 <= min <= max and error scale must be positive");
    return controller_interface::CallbackReturn::ERROR;
  }

  // Map interface if needed
  map_interface_to_joint_state_.clear();
  map_interface_to_joint_state_[HW_IF_POSITION] = params_.map_interface_to_joint_state.position;

  try {
    // Create publishers for left and right groups
    std::vector<std::string> groups = {"left", "right"};

    for (const auto & group_name : groups) {
      // Get joints for this group
      std::vector<std::string> group_joints;
      if (group_name == "left" && !params_.left_joints.empty()) {
        group_joints = params_.left_joints;
      } else if (group_name == "right" && !params_.right_joints.empty()) {
        group_joints = params_.right_joints;
      }

      if (group_joints.empty()) {
        continue;  // Skip empty groups
      }

      group_joint_names_[group_name] = group_joints;

      // Get offsets for this group
      if (group_name == "left" && !params_.left_offsets.empty()) {
        group_joint_offsets_[group_name] = params_.left_offsets;
      } else if (group_name == "right" && !params_.right_offsets.empty()) {
        group_joint_offsets_[group_name] = params_.right_offsets;
      } else {
        // Initialize empty offsets if not provided
        group_joint_offsets_[group_name] = std::vector<double>();
      }

      // Get reverse joints for this group
      if (group_name == "left" && !params_.left_reverse_joints.empty()) {
        group_reverse_joints_[group_name] = params_.left_reverse_joints;
      } else if (group_name == "right" && !params_.right_reverse_joints.empty()) {
        group_reverse_joints_[group_name] = params_.right_reverse_joints;
      } else {
        // Initialize empty reverse joints if not provided
        group_reverse_joints_[group_name] = std::vector<std::string>();
      }

      // Create topic name with group-specific namespace
      std::string topic_name;
      topic_name = "joint_trajectory_command_broadcaster_" + group_name + "/" +
        params_.output_topic_suffix;
      group_topic_names_[group_name] = topic_name;

      // Create publisher for this group
      joint_trajectory_publishers_[group_name] =
        get_node()->create_publisher<trajectory_msgs::msg::JointTrajectory>(
        topic_name, rclcpp::SystemDefaultsQoS());

      realtime_joint_trajectory_publishers_[group_name] =
        std::make_shared<realtime_tools::RealtimePublisher<trajectory_msgs::msg::JointTrajectory>>(
        joint_trajectory_publishers_[group_name]);

      RCLCPP_INFO(
        get_node()->get_logger(),
        "Created joint trajectory publisher for group '%s' on topic: %s with %zu joints",
        group_name.c_str(), joint_trajectory_publishers_[group_name]->get_topic_name(),
        group_joints.size());
    }

    // Store the groups for later use
    trajectory_groups_ = groups;
    follower_joint_snapshot_non_rt_ = FollowerJointSnapshot{};
    follower_joint_snapshot_buffer_.writeFromNonRT(follower_joint_snapshot_non_rt_);

    // Create subscriber for follower joint states
    const auto follower_qos = rclcpp::SensorDataQoS().keep_last(1);
    joint_states_subscriber_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
      params_.follower_joint_states_topic, follower_qos,
      std::bind(&LeaderJointTrajectoryCommandBroadcaster::joint_states_callback, this,
        std::placeholders::_1));

    RCLCPP_INFO(
      get_node()->get_logger(),
      "Subscribed to follower joint states topic: %s",
      joint_states_subscriber_->get_topic_name());

    if (params_.enable_teleoperation) {
      requested_control_mode_ =
        static_cast<uint16_t>(params_.default_control_mode);
      left_preset_id_ = static_cast<uint16_t>(params_.default_left_preset_id);
      right_preset_id_ = static_cast<uint16_t>(params_.default_right_preset_id);
      requested_arms_ = 0;
      active_arms_ = 0;
      initial_pose_available_arms_ = 0;
      initial_pose_busy_arms_ = 0;
      preset_busy_arms_ = 0;
      requested_arms_rt_.store(0, std::memory_order_relaxed);
      leader_action_enabled_rt_.store(false, std::memory_order_relaxed);
      previous_requested_arms_rt_ = 0;
      left_initial_pose_trigger_ = TriggerHoldState{};
      right_initial_pose_trigger_ = TriggerHoldState{};
      heartbeat_publisher_ =
        std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Empty>>(
        get_node()->create_publisher<std_msgs::msg::Empty>(
          params_.heartbeat_topic, rclcpp::QoS(1).best_effort()));
      if (params_.style == "default") {
        source_client_ = get_node()->create_client<std_srvs::srv::SetBool>(
          params_.set_source_service);
        default_trigger_timer_ = get_node()->create_wall_timer(
          std::chrono::milliseconds(20),
          std::bind(&LeaderJointTrajectoryCommandBroadcaster::process_default_trigger, this));
      }
      const auto status_qos = rclcpp::QoS(1).reliable().transient_local();
      control_command_publisher_ =
        get_node()->create_publisher<robotis_interfaces::msg::ControlModeCommand>(
        params_.control_command_topic, rclcpp::QoS(10).reliable());
      command_source_state_subscriber_ =
        get_node()->create_subscription<std_msgs::msg::String>(
        params_.command_source_state_topic, status_qos,
        std::bind(
          &LeaderJointTrajectoryCommandBroadcaster::command_source_state_callback,
          this, std::placeholders::_1));
      teleoperation_command_subscriber_ =
        get_node()->create_subscription<robotis_interfaces::msg::TeleoperationCommand>(
        params_.joystick_command_topic, rclcpp::SystemDefaultsQoS(),
        std::bind(
          &LeaderJointTrajectoryCommandBroadcaster::teleoperation_command_callback,
          this, std::placeholders::_1));
      source_watchdog_ = get_node()->create_wall_timer(std::chrono::milliseconds(100), [this]() {
            if (leader_action_enabled_rt_.load(std::memory_order_acquire) &&
            std::chrono::steady_clock::now() - source_last_seen_ > std::chrono::milliseconds(500))
            {
              RCLCPP_WARN(get_node()->get_logger(),
                "Control source heartbeat lost; leader action output disabled");
              auto lost = std::make_shared<std_msgs::msg::String>();
              lost->data = "none";
              command_source_state_callback(lost);
            }
      });
      control_status_subscriber_ =
        get_node()->create_subscription<robotis_interfaces::msg::ControlModeStatus>(
        params_.control_status_topic, status_qos,
        std::bind(
          &LeaderJointTrajectoryCommandBroadcaster::control_status_callback,
          this, std::placeholders::_1));
      set_control_mode_service_ =
        get_node()->create_service<robotis_interfaces::srv::SetControlMode>(
        params_.set_mode_service,
        std::bind(
          &LeaderJointTrajectoryCommandBroadcaster::set_control_mode_callback,
          this, std::placeholders::_1, std::placeholders::_2));
      set_teleoperation_service_ =
        get_node()->create_service<robotis_interfaces::srv::SetTeleoperation>(
        params_.set_teleoperation_service,
        std::bind(
          &LeaderJointTrajectoryCommandBroadcaster::set_teleoperation_callback,
          this, std::placeholders::_1, std::placeholders::_2));
      set_preset_service_ =
        get_node()->create_service<robotis_interfaces::srv::SetPreset>(
        params_.set_preset_service,
        std::bind(
          &LeaderJointTrajectoryCommandBroadcaster::set_preset_callback,
          this, std::placeholders::_1, std::placeholders::_2));
      RCLCPP_INFO(
        get_node()->get_logger(),
        "Cyclo teleoperation enabled: style=%s, default control mode=%u",
        params_.style.c_str(), static_cast<unsigned int>(requested_control_mode_));
    }
  } catch (const std::exception & e) {
    // get_node() may throw, logging raw here
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }

  if (!configure_pose_reference()) {return CallbackReturn::ERROR;}
  const std::string & urdf = get_robot_description();
  is_model_loaded_ = !urdf.empty() && model_.initString(urdf);
  if (!is_model_loaded_) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Failed to parse robot description. Will proceed without URDF-based filtering.");
  }

  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn LeaderJointTrajectoryCommandBroadcaster::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!init_joint_data()) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "None of requested interfaces exist. Controller will not run.");
    return CallbackReturn::ERROR;
  }

  // Check offsets for each group
  for (const auto & group_name : trajectory_groups_) {
    const auto & group_joints = group_joint_names_[group_name];
    const size_t num_joints = group_joints.size();

    if (group_joint_offsets_[group_name].empty()) {
      // If no offsets provided, use zeros
      group_joint_offsets_[group_name].assign(num_joints, 0.0);
    } else if (group_joint_offsets_[group_name].size() != num_joints) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "The number of provided offsets (%zu) for group '%s' does not match the number of "
        "joints (%zu).",
        group_joint_offsets_[group_name].size(), group_name.c_str(), num_joints);
      return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(
      get_node()->get_logger(),
      "Group '%s' configured with %zu joints and %zu offsets",
      group_name.c_str(), num_joints, group_joint_offsets_[group_name].size());
  }

  // No need to init JointState or DynamicJointState messages, only JointTrajectory
  // will be published. We'll construct it on-the-fly in update()
  reset_pose_reference(true);
  default_trigger_ = TriggerHoldState{};
  default_trigger_pending_.store(false);
  controller_active_.store(true);
  last_heartbeat_ = std::chrono::steady_clock::time_point{};

  if (params_.enable_teleoperation) {
    std::lock_guard<std::mutex> lock(teleoperation_mutex_);
    publish_control_command_locked();
  }

  return CallbackReturn::SUCCESS;
}


controller_interface::CallbackReturn LeaderJointTrajectoryCommandBroadcaster::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  controller_active_.store(false);
  default_trigger_pending_.store(false);
  {
    std::lock_guard<std::mutex> lock(default_start_mutex_);
    cancel_default_start();
  }
  default_trigger_ = TriggerHoldState{};
  joint_names_.clear();
  name_if_value_mapping_.clear();
  joints_synced_ = false;
  first_publish_ = true;
  trigger_counting_ = false;
  mode_changed_in_this_trigger_ = false;
  left_initial_pose_trigger_ = TriggerHoldState{};
  right_initial_pose_trigger_ = TriggerHoldState{};
  previous_requested_arms_rt_ = 0;

  reset_pose_reference();

  return CallbackReturn::SUCCESS;
}

template<typename T>
bool has_any_key(
  const std::unordered_map<std::string, T> & map, const std::vector<std::string> & keys)
{
  for (const auto & key_item : map) {
    const auto & key = key_item.first;
    if (std::find(keys.cbegin(), keys.cend(), key) != keys.cend()) {
      return true;
    }
  }
  return false;
}

bool LeaderJointTrajectoryCommandBroadcaster::init_joint_data()
{
  joint_names_.clear();
  if (state_interfaces_.empty()) {
    return false;
  }

  // Initialize mapping
  for (auto si = state_interfaces_.crbegin(); si != state_interfaces_.crend(); si++) {
    if (name_if_value_mapping_.count(si->get_prefix_name()) == 0) {
      name_if_value_mapping_[si->get_prefix_name()] = {};
    }
    std::string interface_name = si->get_interface_name();
    if (map_interface_to_joint_state_.count(interface_name) > 0) {
      interface_name = map_interface_to_joint_state_[interface_name];
    }
    name_if_value_mapping_[si->get_prefix_name()][interface_name] = kUninitializedValue;
  }

  // Filter out joints without position interface (since we want positions)
  for (const auto & name_ifv : name_if_value_mapping_) {
    const auto & interfaces_and_values = name_ifv.second;
    if (has_any_key(interfaces_and_values, {HW_IF_POSITION})) {
      if (
        !params_.use_urdf_to_filter || !is_model_loaded_ ||
        model_.getJoint(name_ifv.first))
      {
        joint_names_.push_back(name_ifv.first);
      }
    }
  }

  return true;
}

double get_value(
  const std::unordered_map<std::string, std::unordered_map<std::string, double>> & map,
  const std::string & name, const std::string & interface_name)
{
  const auto & interfaces_and_values = map.at(name);
  const auto interface_and_value = interfaces_and_values.find(interface_name);
  if (interface_and_value != interfaces_and_values.cend()) {
    return interface_and_value->second;
  } else {
    return kUninitializedValue;
  }
}

void LeaderJointTrajectoryCommandBroadcaster::joint_states_callback(
  const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg || msg->name.size() != msg->position.size()) {
    return;
  }

  std::unordered_map<std::string, size_t> message_indices;
  for (size_t i = 0; i < msg->name.size(); ++i) {
    if (!message_indices.emplace(msg->name[i], i).second) {
      return;
    }
  }

  FollowerJointSnapshot next_snapshot = follower_joint_snapshot_non_rt_;
  const rclcpp::Time received_time = get_node()->now();
  bool snapshot_updated = false;
  for (const auto & group : group_joint_names_) {
    size_t required_joint_count = 0;
    bool group_complete = true;
    for (const auto & joint_name : group.second) {
      if (joint_name.find("gripper") != std::string::npos) {
        continue;
      }
      ++required_joint_count;
      const auto message_it = message_indices.find(joint_name);
      if (
        message_it == message_indices.end() ||
        !std::isfinite(msg->position[message_it->second]))
      {
        group_complete = false;
        break;
      }
    }
    if (!group_complete || required_joint_count == 0) {
      continue;
    }
    for (const auto & joint_name : group.second) {
      if (joint_name.find("gripper") != std::string::npos) {
        continue;
      }
      next_snapshot.positions[joint_name] =
        msg->position[message_indices.at(joint_name)];
    }
    next_snapshot.group_received_times[group.first] = received_time;
    snapshot_updated = true;
  }

  if (snapshot_updated) {
    follower_joint_snapshot_non_rt_ = std::move(next_snapshot);
    follower_joint_snapshot_buffer_.writeFromNonRT(follower_joint_snapshot_non_rt_);
  }

  // Debug logging (only log occasionally to avoid spam)
  static int callback_count = 0;
  if (++callback_count % 100 == 0) {
    RCLCPP_DEBUG(get_node()->get_logger(),
      "Received follower joint states for %zu joints", msg->name.size());
  }
}

double LeaderJointTrajectoryCommandBroadcaster::calculate_mean_error(
  const FollowerJointSnapshot & follower_snapshot,
  const rclcpp::Time & current_time) const
{
  double total_error = 0.0;
  size_t total_joint_count = 0;
  for (const auto & group : group_joint_names_) {
    size_t group_joint_count = 0;
    for (const auto & joint_name : group.second) {
      if (joint_name.find("gripper") == std::string::npos) {
        ++group_joint_count;
      }
    }
    if (group_joint_count == 0) {
      continue;
    }
    double group_error = 0.0;
    if (!calculate_group_mean_error(
        group.first, follower_snapshot, current_time, group_error))
    {
      return std::numeric_limits<double>::max();
    }
    total_error += group_error * static_cast<double>(group_joint_count);
    total_joint_count += group_joint_count;
  }
  return total_joint_count > 0 ? total_error / static_cast<double>(total_joint_count) :
         std::numeric_limits<double>::max();
}

bool LeaderJointTrajectoryCommandBroadcaster::calculate_group_mean_error(
  const std::string & group_name,
  const FollowerJointSnapshot & follower_snapshot,
  const rclcpp::Time & current_time,
  double & mean_error,
  double * maximum_error) const
{
  mean_error = 0.0;
  if (maximum_error != nullptr) {
    *maximum_error = 0.0;
  }
  const auto received_time_it = follower_snapshot.group_received_times.find(group_name);
  if (received_time_it == follower_snapshot.group_received_times.end()) {
    return false;
  }
  const double feedback_age = (current_time - received_time_it->second).seconds();
  if (feedback_age < 0.0 || feedback_age > params_.follower_state_timeout) {
    return false;
  }

  const auto joints_it = group_joint_names_.find(group_name);
  if (joints_it == group_joint_names_.end()) {
    return false;
  }

  const auto offsets_it = group_joint_offsets_.find(group_name);
  const auto reverse_it = group_reverse_joints_.find(group_name);
  const std::vector<double> empty_offsets;
  const std::vector<std::string> empty_reverse_joints;
  const auto & offsets = offsets_it == group_joint_offsets_.end() ?
    empty_offsets : offsets_it->second;
  const auto & reverse_joints = reverse_it == group_reverse_joints_.end() ?
    empty_reverse_joints : reverse_it->second;

  double total_error = 0.0;
  size_t valid_joints = 0;
  for (size_t i = 0; i < joints_it->second.size(); ++i) {
    const auto & joint_name = joints_it->second[i];
    // Gripper commands remain immediate in MoveJ and must not prolong arm synchronization.
    if (joint_name.find("gripper") != std::string::npos) {
      continue;
    }
    const auto follower_it = follower_snapshot.positions.find(joint_name);
    if (
      follower_it == follower_snapshot.positions.end() ||
      !std::isfinite(follower_it->second))
    {
      return false;
    }

    double leader_position = get_value(name_if_value_mapping_, joint_name, HW_IF_POSITION);
    if (!std::isfinite(leader_position)) {
      return false;
    }
    if (
      std::find(reverse_joints.begin(), reverse_joints.end(), joint_name) !=
      reverse_joints.end())
    {
      leader_position = -leader_position;
    }
    if (i < offsets.size()) {
      leader_position += offsets[i];
    }
    if (!std::isfinite(leader_position)) {
      return false;
    }
    const double joint_error = std::abs(leader_position - follower_it->second);
    total_error += joint_error;
    if (maximum_error != nullptr) {
      *maximum_error = std::max(*maximum_error, joint_error);
    }
    ++valid_joints;
  }
  if (valid_joints == 0) {
    return false;
  }
  mean_error = total_error / static_cast<double>(valid_joints);
  return std::isfinite(mean_error);
}

bool LeaderJointTrajectoryCommandBroadcaster::check_trigger_active() const
{
  // Check if gripper trigger joints are above threshold
  double gripper_r_pos = get_value(name_if_value_mapping_, "gripper_r_joint1", HW_IF_POSITION);
  double gripper_l_pos = get_value(name_if_value_mapping_, "gripper_l_joint1", HW_IF_POSITION);

  // Return true if both grippers are above threshold
  return (!std::isnan(gripper_r_pos) &&
         gripper_r_pos * params_.trigger_sign >=
         params_.trigger_threshold * params_.trigger_sign) &&
         (!std::isnan(gripper_l_pos) &&
         gripper_l_pos * params_.trigger_sign >= params_.trigger_threshold * params_.trigger_sign);
}

void LeaderJointTrajectoryCommandBroadcaster::update_trigger_state(
  const rclcpp::Time & current_time)
{
  bool current_trigger_active = check_trigger_active();

  if (current_trigger_active && !trigger_counting_) {
    // Start trigger counting (only if mode hasn't changed in this trigger session)
    if (!mode_changed_in_this_trigger_) {
      trigger_counting_ = true;
      trigger_start_time_ = current_time;
      RCLCPP_INFO(get_node()->get_logger(), "Trigger activated - counting started");
    }
  } else if (!current_trigger_active) {
    // Trigger released - reset all states
    if (trigger_counting_) {
      trigger_counting_ = false;
      RCLCPP_INFO(get_node()->get_logger(), "Trigger released - counting stopped");
    }
    // Reset for next trigger session when trigger is completely released
    mode_changed_in_this_trigger_ = false;
  }

  // Check if trigger has been held for specified duration and mode hasn't changed in this session
  if (trigger_counting_ && !mode_changed_in_this_trigger_ &&
    (current_time - trigger_start_time_) >=
    rclcpp::Duration::from_seconds(params_.trigger_duration))
  {
    // Toggle auto mode state
    if (auto_mode_ == AutoMode::STOPPED) {
      auto_mode_ = AutoMode::ACTIVE;
      // Reset sync state when starting auto mode
      joints_synced_ = false;
      first_publish_ = true;
      RCLCPP_INFO(get_node()->get_logger(),
          "Auto mode ACTIVATED - follower will slowly follow leader");
    } else {
      auto_mode_ = AutoMode::STOPPED;
      RCLCPP_INFO(get_node()->get_logger(), "Auto mode STOPPED - follower paused");
    }

    // Mark that mode has changed in this trigger session
    mode_changed_in_this_trigger_ = true;
    trigger_counting_ = false;  // Stop counting
  }
}

void LeaderJointTrajectoryCommandBroadcaster::update_default_trigger_state(
  const rclcpp::Time & current_time)
{
  const bool left = check_arm_trigger_active(kLeftArm);
  const bool right = check_arm_trigger_active(kRightArm);
  if (!left && !right) {
    default_trigger_ = TriggerHoldState{};
    return;
  }
  if (!left || !right) {
    default_trigger_.counting = false;
    return;
  }
  if (default_trigger_.triggered) {
    return;
  }
  if (!default_trigger_.counting || current_time < default_trigger_.start_time) {
    default_trigger_.start_time = current_time;
    default_trigger_.counting = true;
  }
  if ((current_time - default_trigger_.start_time).seconds() >= params_.trigger_duration) {
    default_trigger_.triggered = true;
    default_trigger_pending_.store(true, std::memory_order_release);
  }
}

void LeaderJointTrajectoryCommandBroadcaster::cancel_default_start()
{
  if (source_client_ && default_source_request_id_ >= 0) {
    source_client_->remove_pending_request(default_source_request_id_);
  }
  default_source_request_id_ = -1;
  default_stop_transition_id_ = 0;
  default_start_waiting_ = false;
  default_source_accepted_ = false;
  default_source_transition_seen_ = false;
  ++default_start_generation_;
}

void LeaderJointTrajectoryCommandBroadcaster::process_default_trigger()
{
  std::lock_guard<std::mutex> lock(default_start_mutex_);
  if (!controller_active_.load()) {
    default_trigger_pending_.store(false);
    cancel_default_start();
    return;
  }

  const bool triggered = default_trigger_pending_.exchange(false);
  const auto now = std::chrono::steady_clock::now();
  if (default_start_waiting_) {
    if (triggered || (!default_source_accepted_ && now >= default_start_deadline_) ||
      now - source_last_seen_ > std::chrono::milliseconds(500))
    {
      cancel_default_start();
      RCLCPP_WARN(get_node()->get_logger(),
        "Both-trigger source change cancelled: another trigger request or timeout");
      return;
    }
    if (!default_source_accepted_ || !(default_request_teleop_ ?
      leader_action_enabled_rt_.load() : external_source_ready_))
    {
      return;
    }
    cancel_default_start();
    if (!default_request_teleop_) {
      RCLCPP_INFO(get_node()->get_logger(), "Both-trigger stop completed; source: external");
      return;
    }
    auto command = std::make_shared<robotis_interfaces::msg::TeleoperationCommand>();
    command->target_arm = "both";
    command->command = robotis_interfaces::msg::TeleoperationCommand::COMMAND_ENABLE;
    teleoperation_command_callback(command);
    RCLCPP_INFO(get_node()->get_logger(), "Teleop source acquired; both-arm start requested");
    return;
  }
  if (!triggered) {
    return;
  }
  default_request_teleop_ = !leader_action_enabled_rt_.load();
  default_start_waiting_ = true;
  default_source_accepted_ = false;
  // Bound the stop acknowledgement and service response, not pose preparation.
  default_start_deadline_ = now + std::chrono::seconds(10);
  if (!default_request_teleop_) {
    std::lock_guard<std::mutex> command_lock(teleoperation_mutex_);
    requested_arms_ = 0;
    default_stop_transition_id_ = ++transition_id_;
    publish_control_command_locked(0, 0, kBothArms);
    return;
  }
  request_default_source();
}

void LeaderJointTrajectoryCommandBroadcaster::request_default_source()
{
  if (!source_client_->service_is_ready()) {
    cancel_default_start();
    RCLCPP_WARN(get_node()->get_logger(),
      "Both-trigger source change not sent: service '%s' is unavailable; arms remain disabled",
      source_client_->get_service_name());
    return;
  }
  const auto generation = ++default_start_generation_;
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = default_request_teleop_;
  try {
    const auto pending = source_client_->async_send_request(request,
        [this, generation](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
          std::lock_guard<std::mutex> response_lock(default_start_mutex_);
          if (!controller_active_.load() || !default_start_waiting_ ||
          generation != default_start_generation_)
          {
            return;
          }
          default_source_request_id_ = -1;
          const auto response = future.get();
          if (!response->success) {
            cancel_default_start();
            RCLCPP_WARN(get_node()->get_logger(), "Both-trigger source change rejected: %s",
              response->message.c_str());
            return;
          }
          default_source_accepted_ = true;
        });
    default_source_request_id_ = pending.request_id;
    RCLCPP_INFO(get_node()->get_logger(),
      "Both-trigger %s requested; waiting for %s control source",
      default_request_teleop_ ? "start" : "stop",
      default_request_teleop_ ? "teleop" : "external");
  } catch (const std::exception & error) {
    cancel_default_start();
    RCLCPP_WARN(get_node()->get_logger(), "Both-trigger source change failed: %s", error.what());
  }
}

bool LeaderJointTrajectoryCommandBroadcaster::check_arm_trigger_active(const uint8_t arm) const
{
  const char * joint_name = arm == kLeftArm ? "gripper_l_joint1" : "gripper_r_joint1";
  const double position = get_value(name_if_value_mapping_, joint_name, HW_IF_POSITION);
  return !std::isnan(position) &&
         position * params_.trigger_sign >=
         params_.trigger_threshold * params_.trigger_sign;
}

void LeaderJointTrajectoryCommandBroadcaster::request_final_initial_pose(
  const uint8_t target_arms)
{
  if (!leader_action_enabled_rt_.load(std::memory_order_acquire)) {
    return;
  }
  uint8_t accepted_arms = 0;
  uint8_t unavailable_arms = 0;
  {
    std::lock_guard<std::mutex> lock(teleoperation_mutex_);
    unavailable_arms = target_arms & static_cast<uint8_t>(~initial_pose_available_arms_);
    accepted_arms = target_arms & initial_pose_available_arms_;
    if (accepted_arms != 0) {
      requested_arms_ &= static_cast<uint8_t>(~accepted_arms);
      initial_pose_busy_arms_ |= accepted_arms;
      ++transition_id_;
      publish_control_command_locked(0, accepted_arms);
    }
  }

  if (unavailable_arms != 0) {
    RCLCPP_INFO(
      get_node()->get_logger(),
      "Ignoring %s trigger: no initial pose configured for that arm in the current mode",
      arms_to_name(unavailable_arms).c_str());
  }
  if (accepted_arms == 0) {
    return;
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "%s trigger held; final initial pose requested",
    arms_to_name(accepted_arms).c_str());
}

void LeaderJointTrajectoryCommandBroadcaster::update_initial_pose_trigger_state(
  const rclcpp::Time & current_time)
{
  uint8_t triggered_arms = 0;
  auto update_arm =
    [this, &current_time, &triggered_arms](
    const uint8_t arm, TriggerHoldState & state)
    {
      const bool active = check_arm_trigger_active(arm);
      if (!active) {
        state = TriggerHoldState{};
        return;
      }
      if (state.triggered) {
        return;
      }
      if (!state.counting) {
        state.start_time = current_time;
        state.counting = true;
      }
      if (
        (current_time - state.start_time) >=
        rclcpp::Duration::from_seconds(initial_pose_trigger_duration_))
      {
        state.counting = false;
        state.triggered = true;
        triggered_arms |= arm;
      }
    };

  update_arm(kLeftArm, left_initial_pose_trigger_);
  update_arm(kRightArm, right_initial_pose_trigger_);
  if (triggered_arms != 0) {
    request_final_initial_pose(triggered_arms);
  }
}

void LeaderJointTrajectoryCommandBroadcaster::publish_control_command_locked(
  const uint8_t preset_arms, const uint8_t initial_pose_arms, const uint8_t pause_arms)
{
  if (!control_command_publisher_) {
    return;
  }

  robotis_interfaces::msg::ControlModeCommand command;
  command.transition_id = transition_id_;
  command.control_mode = requested_control_mode_;
  command.enabled_arms = arms_to_name(requested_arms_);
  command.initial_pose_target_arm = arms_to_name(initial_pose_arms);
  // On the control topic a targeted preset ID of zero cancels motion for that arm.
  // Preserve the selected preset IDs for the next request.
  command.preset_target_arm = arms_to_name(preset_arms | pause_arms);
  command.left_preset_id = (pause_arms & kLeftArm) ? 0 : left_preset_id_;
  command.right_preset_id = (pause_arms & kRightArm) ? 0 : right_preset_id_;
  requested_arms_rt_.store(requested_arms_, std::memory_order_release);
  control_command_publisher_->publish(command);
}

void LeaderJointTrajectoryCommandBroadcaster::teleoperation_command_callback(
  const robotis_interfaces::msg::TeleoperationCommand::SharedPtr msg)
{
  if (!msg || !params_.enable_teleoperation) {
    return;
  }
  if (!leader_action_enabled_rt_.load(std::memory_order_acquire)) {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "Arm teleoperation request ignored: teleop source is not active");
    return;
  }
  const uint8_t target_arms = arms_from_name(msg->target_arm);
  if (target_arms == 0) {
    RCLCPP_WARN(
      get_node()->get_logger(), "Ignoring teleoperation command with invalid target_arm: %s",
      msg->target_arm.c_str());
    return;
  }

  std::lock_guard<std::mutex> lock(teleoperation_mutex_);
  uint8_t pause_arms = 0;
  switch (msg->command) {
    case robotis_interfaces::msg::TeleoperationCommand::COMMAND_ENABLE:
      requested_arms_ |= target_arms;
      break;
    case robotis_interfaces::msg::TeleoperationCommand::COMMAND_DISABLE:
      pause_arms = target_arms;
      requested_arms_ &= ~target_arms;
      break;
    case robotis_interfaces::msg::TeleoperationCommand::COMMAND_TOGGLE:
      pause_arms = requested_arms_ & target_arms;
      requested_arms_ ^= target_arms;
      break;
    default:
      RCLCPP_WARN(
        get_node()->get_logger(), "Ignoring unknown teleoperation command: %u", msg->command);
      return;
  }
  ++transition_id_;
  publish_control_command_locked(0, 0, pause_arms);
}

void LeaderJointTrajectoryCommandBroadcaster::command_source_state_callback(
  const std_msgs::msg::String::SharedPtr msg)
{
  if (!msg || !params_.enable_teleoperation) {
    return;
  }
  const bool enabled = msg->data == "teleop";
  external_source_ready_ = msg->data == "model_action";
  {
    std::lock_guard<std::mutex> lock(default_start_mutex_);
    if (default_start_waiting_ && msg->data == "switching") {
      default_source_transition_seen_ = true;
    }
    const bool interrupted = default_source_transition_seen_ &&
      (default_request_teleop_ ? msg->data == "model_action" : enabled);
    if (default_start_waiting_ &&
      (msg->data == "none" || msg->data == "starting" || interrupted))
    {
      cancel_default_start();
      RCLCPP_WARN(get_node()->get_logger(),
        "Both-trigger source change cancelled: control source is unavailable or changed");
    }
  }
  source_last_seen_ = std::chrono::steady_clock::now();
  const bool previous =
    leader_action_enabled_rt_.exchange(enabled, std::memory_order_acq_rel);
  if (previous == enabled) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(teleoperation_mutex_);
    requested_arms_ = 0;
    active_arms_ = 0;
    initial_pose_busy_arms_ = 0;
    preset_busy_arms_ = 0;
    ++transition_id_;
    publish_control_command_locked();
  }
  RCLCPP_INFO(
    get_node()->get_logger(), "Leader action output %s (source=%s); teleoperation requests cleared",
    enabled ? "enabled" : "disabled",
    msg->data == "model_action" ? "external" : msg->data.c_str());
}

void LeaderJointTrajectoryCommandBroadcaster::set_control_mode_callback(
  const std::shared_ptr<robotis_interfaces::srv::SetControlMode::Request> request,
  std::shared_ptr<robotis_interfaces::srv::SetControlMode::Response> response)
{
  if (!params_.enable_teleoperation || request->control_mode == 0) {
    std::lock_guard<std::mutex> lock(teleoperation_mutex_);
    response->accepted = false;
    response->transition_id = transition_id_;
    response->message = !params_.enable_teleoperation ?
      "Mode change rejected: teleoperation is disabled in configuration" :
      "Mode change rejected: control mode zero is invalid";
    return;
  }
  {
    std::lock_guard<std::mutex> lock(teleoperation_mutex_);
    if (
      requested_arms_ != 0 || active_arms_ != 0 ||
      initial_pose_busy_arms_ != 0 || preset_busy_arms_ != 0)
    {
      response->accepted = false;
      response->transition_id = transition_id_;
      response->message = (requested_arms_ != 0 || active_arms_ != 0) ?
        "Mode change rejected: stop teleoperation on both arms first" :
        "Mode change rejected: initial pose or preset movement is in progress";
      return;
    }
    requested_control_mode_ = request->control_mode;
    initial_pose_available_arms_ = 0;
    response->accepted = true;
    response->transition_id = ++transition_id_;
    response->message = "Control mode request accepted";
    publish_control_command_locked();
  }
}

void LeaderJointTrajectoryCommandBroadcaster::set_teleoperation_callback(
  const std::shared_ptr<robotis_interfaces::srv::SetTeleoperation::Request> request,
  std::shared_ptr<robotis_interfaces::srv::SetTeleoperation::Response> response)
{
  const uint8_t target_arms = arms_from_name(request->target_arm);
  if (
    !params_.enable_teleoperation ||
    !leader_action_enabled_rt_.load(std::memory_order_acquire) || target_arms == 0)
  {
    std::lock_guard<std::mutex> lock(teleoperation_mutex_);
    response->accepted = false;
    response->transition_id = transition_id_;
    response->message = !params_.enable_teleoperation ?
      "Teleoperation request rejected: teleoperation is disabled in configuration" :
      !leader_action_enabled_rt_.load(std::memory_order_acquire) ?
      "Teleoperation request rejected: teleop source is not active" :
      "Teleoperation request rejected: target_arm must be left, right, or both";
    return;
  }
  {
    std::lock_guard<std::mutex> lock(teleoperation_mutex_);
    if (request->enabled) {
      requested_arms_ |= target_arms;
    } else {
      requested_arms_ &= static_cast<uint8_t>(~target_arms);
    }
    response->accepted = true;
    response->transition_id = ++transition_id_;
    response->message = "Arm state request accepted";
    publish_control_command_locked(0, 0, request->enabled ? 0 : target_arms);
  }
}

void LeaderJointTrajectoryCommandBroadcaster::set_preset_callback(
  const std::shared_ptr<robotis_interfaces::srv::SetPreset::Request> request,
  std::shared_ptr<robotis_interfaces::srv::SetPreset::Response> response)
{
  const uint8_t target_arms = arms_from_name(request->target_arm);
  if (
    !params_.enable_teleoperation ||
    !leader_action_enabled_rt_.load(std::memory_order_acquire) || target_arms == 0)
  {
    std::lock_guard<std::mutex> lock(teleoperation_mutex_);
    response->accepted = false;
    response->transition_id = transition_id_;
    response->message = !params_.enable_teleoperation ?
      "Preset request rejected: teleoperation is disabled in configuration" :
      !leader_action_enabled_rt_.load(std::memory_order_acquire) ?
      "Preset request rejected: teleop source is not active" :
      "Preset request rejected: target_arm must be left, right, or both";
    return;
  }
  if (
    ((target_arms & kLeftArm) != 0 &&
    request->left_preset_id == 0) ||
    ((target_arms & kRightArm) != 0 &&
    request->right_preset_id == 0))
  {
    std::lock_guard<std::mutex> lock(teleoperation_mutex_);
    response->accepted = false;
    response->transition_id = transition_id_;
    response->message = "Preset ID zero is invalid";
    return;
  }
  {
    std::lock_guard<std::mutex> lock(teleoperation_mutex_);
    // Disable the selected arms in the same command that starts their preset motion.
    requested_arms_ &= static_cast<uint8_t>(~target_arms);
    if ((target_arms & kLeftArm) != 0) {
      left_preset_id_ = request->left_preset_id;
    }
    if ((target_arms & kRightArm) != 0) {
      right_preset_id_ = request->right_preset_id;
    }
    response->accepted = true;
    response->transition_id = ++transition_id_;
    response->message = "Preset request accepted; selected arm teleoperation requests cleared";
    publish_control_command_locked(target_arms);
  }
}

void LeaderJointTrajectoryCommandBroadcaster::control_status_callback(
  const robotis_interfaces::msg::ControlModeStatus::SharedPtr msg)
{
  if (!msg || !leader_action_enabled_rt_.load(std::memory_order_acquire)) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(teleoperation_mutex_);
    if (msg->transition_id < transition_id_) {
      return;
    }
    // Runtime service requests and broadcaster requests share the same acknowledgement ID.
    transition_id_ = msg->transition_id;
    requested_control_mode_ = msg->requested_control_mode;
    requested_arms_ = arms_from_name(msg->requested_arms);
    requested_arms_rt_.store(requested_arms_, std::memory_order_release);
    active_arms_ = arms_from_name(msg->active_arms);
    initial_pose_available_arms_ = arms_from_name(msg->initial_pose_available_arms);
    initial_pose_busy_arms_ = 0;
    if (initial_pose_state_busy(msg->left_initial_pose_state)) {
      initial_pose_busy_arms_ |= kLeftArm;
    }
    if (initial_pose_state_busy(msg->right_initial_pose_state)) {
      initial_pose_busy_arms_ |= kRightArm;
    }
    preset_busy_arms_ = 0;
    if (preset_state_busy(msg->left_preset_state)) {
      preset_busy_arms_ |= kLeftArm;
    }
    if (preset_state_busy(msg->right_preset_state)) {
      preset_busy_arms_ |= kRightArm;
    }
  }
  // Cyclo acknowledges a pause before the control tick that cancels READY/INIT.
  if (params_.style == "default") {
    std::lock_guard<std::mutex> lock(default_start_mutex_);
    if (default_stop_transition_id_ != 0 && msg->transition_id >= default_stop_transition_id_) {
      using Status = robotis_interfaces::msg::ControlModeStatus;
      const bool stopped = msg->state == Status::STATE_HOLDING &&
        msg->requested_arms == Status::ARMS_NONE && msg->active_arms == Status::ARMS_NONE &&
        msg->left_preset_state == Status::PRESET_UNUSED &&
        msg->right_preset_state == Status::PRESET_UNUSED &&
        msg->left_initial_pose_state == Status::INITIAL_POSE_UNUSED &&
        msg->right_initial_pose_state == Status::INITIAL_POSE_UNUSED;
      if (msg->transition_id != default_stop_transition_id_ || msg->state == Status::STATE_ERROR) {
        cancel_default_start();
      } else if (stopped) {
        default_stop_transition_id_ = 0;
        request_default_source();
      }
    }
  }
  if (msg->state == robotis_interfaces::msg::ControlModeStatus::STATE_ERROR) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Cyclo control error: %s",
      control_log_message(msg->message).c_str());
  } else {
    RCLCPP_INFO(
      get_node()->get_logger(),
      "Cyclo state=%s mode=%u arms=%s presets=(%u,%u): %s",
      control_state_name(msg->state),
      static_cast<unsigned int>(msg->active_control_mode),
      msg->active_arms.c_str(),
      static_cast<unsigned int>(msg->left_preset_id),
      static_cast<unsigned int>(msg->right_preset_id), control_log_message(msg->message).c_str());
  }
}

controller_interface::return_type LeaderJointTrajectoryCommandBroadcaster::update(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  // Update stored values
  for (const auto & state_interface : state_interfaces_) {
    std::string interface_name = state_interface.get_interface_name();
    if (map_interface_to_joint_state_.count(interface_name) > 0) {
      interface_name = map_interface_to_joint_state_[interface_name];
    }
    auto value = state_interface.get_optional();
    if (value) {
      name_if_value_mapping_[state_interface.get_prefix_name()][interface_name] = *value;
    }
  }

  const auto heartbeat_now = std::chrono::steady_clock::now();
  if (heartbeat_publisher_ && controller_active_.load() &&
    heartbeat_now - last_heartbeat_ >= std::chrono::milliseconds(100))
  {
    if (heartbeat_publisher_->try_publish(std_msgs::msg::Empty{})) {
      last_heartbeat_ = heartbeat_now;
    }
  }

  // Default triggers can acquire teleop ownership, so inspect them before the output gate.
  if (params_.enable_teleoperation && params_.style == "default") {
    update_default_trigger_state(time);
  }

  // Use one immutable follower snapshot throughout this controller update.
  if (params_.enable_teleoperation &&
    !leader_action_enabled_rt_.load(std::memory_order_acquire))
  {
    previous_requested_arms_rt_ = 0;
    left_initial_pose_trigger_ = TriggerHoldState{};
    right_initial_pose_trigger_ = TriggerHoldState{};
    return controller_interface::return_type::OK;
  }
  const auto * follower_snapshot = follower_joint_snapshot_buffer_.readFromRT();
  // A callback can publish a newer snapshot after the controller cycle started.
  const auto feedback_check_time = get_node()->now();

  double mean_error = 0.0;
  uint8_t requested_arms = 0;
  uint8_t newly_enabled_arms = 0;
  if (params_.enable_teleoperation) {
    if (params_.style == "advanced" &&
      leader_action_enabled_rt_.load(std::memory_order_acquire))
    {
      update_initial_pose_trigger_state(time);
    } else {
      left_initial_pose_trigger_ = TriggerHoldState{};
      right_initial_pose_trigger_ = TriggerHoldState{};
    }
    requested_arms = requested_arms_rt_.load(std::memory_order_acquire);
    newly_enabled_arms = requested_arms &
      static_cast<uint8_t>(~previous_requested_arms_rt_);
    previous_requested_arms_rt_ = requested_arms;
  } else {
    // Keep the legacy gripper-trigger behavior for existing leader models.
    update_trigger_state(time);
    if (auto_mode_ == AutoMode::STOPPED) {
      return controller_interface::return_type::OK;
    }

    mean_error = calculate_mean_error(*follower_snapshot, feedback_check_time);
    const bool current_synced = mean_error <= params_.sync_threshold;
    if (first_publish_) {
      joints_synced_ = false;
      first_publish_ = false;
      RCLCPP_INFO(
        get_node()->get_logger(),
        "First publish - using adaptive time_from_start based on error");
    } else {
      if (!joints_synced_ && current_synced) {
        joints_synced_ = true;
        RCLCPP_INFO(
          get_node()->get_logger(),
          "Joints synced for the first time - switching to immediate time_from_start permanently");
      }
    }
  }

  // Publish JointTrajectory messages for each group with current positions
  for (const auto & group_name : trajectory_groups_) {
    const auto & group_joints = group_joint_names_[group_name];
    // Safely get group offsets and reverse joints
    std::vector<double> group_offsets;
    std::vector<std::string> group_reverse_joints;

    auto offsets_it = group_joint_offsets_.find(group_name);
    if (offsets_it != group_joint_offsets_.end()) {
      group_offsets = offsets_it->second;
    }

    auto reverse_it = group_reverse_joints_.find(group_name);
    if (reverse_it != group_reverse_joints_.end()) {
      group_reverse_joints = reverse_it->second;
    }

    if (group_joints.empty()) {
      continue;  // Skip empty groups
    }

    auto & realtime_publisher = realtime_joint_trajectory_publishers_[group_name];
    if (realtime_publisher) {
      trajectory_msgs::msg::JointTrajectory traj_msg;
      traj_msg.header.stamp = rclcpp::Time(0, 0);
      traj_msg.joint_names = group_joints;

      const size_t num_joints = group_joints.size();
      traj_msg.points.clear();
      traj_msg.points.resize(1);
      traj_msg.points[0].positions.resize(num_joints, kUninitializedValue);

      for (size_t i = 0; i < num_joints; ++i) {
        double pos_value =
          get_value(name_if_value_mapping_, group_joints[i], HW_IF_POSITION);

        // Check if the current joint is in the reverse_joints parameter
        if (
          std::find(
            group_reverse_joints.begin(),
            group_reverse_joints.end(),
            group_joints[i]) != group_reverse_joints.end())
        {
          pos_value = -pos_value;
        }

        // Apply offset
        if (i < group_offsets.size()) {
          pos_value += group_offsets[i];
        }

        traj_msg.points[0].positions[i] = pos_value;
      }

      // Mode-aware teleoperation publishes an error-based duration candidate. Cyclo latches
      // the first candidate after a group is enabled, performs the fixed-duration interpolation
      // internally, and still publishes immediate follower commands.
      if (params_.enable_teleoperation) {
        const uint8_t group_arm = arms_from_name(group_name);
        // The enable command and raw trajectories travel on different topics. A paused
        // sample can arrive after enable, so it must carry the same valid duration
        // candidate as an enabled sample. Cyclo alone decides when to start/latch it.
        if (group_arm == 0 || pose_reference_mode_rt_.load(std::memory_order_acquire)) {
          traj_msg.points[0].time_from_start = rclcpp::Duration(0, 0);
        } else {
          double group_mean_error = 0.0;
          double group_maximum_error = 0.0;
          if (!calculate_group_mean_error(
              group_name, *follower_snapshot, feedback_check_time, group_mean_error,
              &group_maximum_error))
          {
            RCLCPP_WARN_THROTTLE(
              get_node()->get_logger(), *get_node()->get_clock(), 2000,
              "%s raw leader command paused: follower feedback is incomplete or stale",
              group_name.c_str());
            continue;
          }
          const double error_ratio = std::clamp(
            group_maximum_error / params_.slow_start_error_for_max_duration, 0.0, 1.0);
          const double duration =
            params_.slow_start_min_duration +
            (params_.slow_start_max_duration - params_.slow_start_min_duration) * error_ratio;
          traj_msg.points[0].time_from_start = rclcpp::Duration::from_seconds(duration);
          if ((newly_enabled_arms & group_arm) != 0) {
            RCLCPP_DEBUG(
              get_node()->get_logger(),
              "%s slow-start duration candidate: maximum joint error %.4f rad, "
              "mean error %.4f rad, "
              "duration %.3f s",
              group_name.c_str(), group_maximum_error, group_mean_error, duration);
          }
        }
      } else if (joints_synced_) {
        traj_msg.points[0].time_from_start = rclcpp::Duration(0, 0);  // immediate when synced
      } else {
        // Adaptive timing based on mean error using parameters
        if(mean_error < params_.min_error) {
          mean_error = 0;
        }

        double error_ratio = std::min(mean_error / params_.max_error, 1.0);
        // Corrected logic: small error -> small delay, large error -> large delay
        double adaptive_delay = params_.min_delay + (params_.max_delay - params_.min_delay) *
          error_ratio;


        // Convert to nanoseconds
        int32_t delay_ns = static_cast<int32_t>(adaptive_delay * 1e9);
        traj_msg.points[0].time_from_start = rclcpp::Duration(0, delay_ns);
      }

      realtime_publisher->try_publish(traj_msg);
    }
  }

  return controller_interface::return_type::OK;
}

}  // namespace leader_joint_trajectory_command_broadcaster

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  leader_joint_trajectory_command_broadcaster::LeaderJointTrajectoryCommandBroadcaster,
  controller_interface::ControllerInterface)
