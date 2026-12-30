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

#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "controller_manager_msgs/msg/controller_manager_activity.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "rmw/types.h"

#include "arm_watchdog.hpp"
#include "ffw_robot_manager/head_led.hpp"

namespace ffw_robot_manager
{
struct BringupProfile
{
  struct Bus
  {
    std::string name;
    std::string port;
    // A controller with no state handles (e.g. the RCU itself) has no sample.
    // Its virtual motors do. Match exactly the identities in the DHI read group.
    std::map<std::string, bool> devices;
    int64_t stamp_ns = 0;
    std::string session;
    uint64_t publication = 0;
    uint64_t responses = 0;
    uint64_t write_failures = 0;
    int64_t recheck_after_ms = 0;
    int64_t until_ms = 0;
  };

  std::vector<std::string> controllers;
  std::vector<std::string> hardware;
  std::vector<Bus> buses;
  std::string arm;
  int64_t startup_ms = 30000;
  bool indicate_errors = true;
};

// One volatile subscription per configuration. Only a selection actually
// observed by this manager can survive a controller-only restart. Graph
// confirmation must be renewed after activation. Both ROS callbacks use the
// same mutually exclusive group. The update loop reads atomic values only.
class ControlSource
{
public:
  using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
  void observe(const HeadLed::Status & status, const Gid & gid);
  void check(const Gid * publisher, int64_t now_ms);
  bool live(int64_t now_ms, int64_t activated_ms) const;
  HeadLed led;

private:
  Gid gid_{};
  bool have_source_ = false;
  std::atomic<int64_t> confirmed_ms_{-1};
};

// One instance per activation. ROS callbacks share the default mutually exclusive
// group. The control loop reads only atomic observations and pre-resolved ticks.
class BringupReadiness
{
public:
  using Activity = controller_manager_msgs::msg::ControllerManagerActivity;
  using Reports = diagnostic_msgs::msg::DiagnosticArray;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  using Names = std::vector<std::string>;
  using Indication = HeadLed::Indication;

  using Profile = BringupProfile;
  using Bus = Profile::Bus;

  static Bus bus_for(const hardware_interface::HardwareInfo & hw);
  static bool complete(const Profile & profile);

  BringupReadiness(
    Profile profile, std::shared_ptr<ControlSource> source, int64_t now_ms, int64_t ros_ns);

  void diagnostics(const Reports & msg, int64_t now_ms, int64_t ros_ns);
  void activity(const Activity & msg, int64_t ros_ns);

  // Called by the controller only.
  Indication evaluate(int64_t now_ms, int64_t ticks_ms, bool & latched);
  // Called only from the executor to explain transitions without logging in update().
  std::string description(int64_t now_ms) const;

private:
  void update_bus(
    Bus & bus, const Reports & msg, const Status & status,
    int64_t stamp_ns, int64_t report_ms);
  bool devices_ok(const Bus & bus, const Reports & msg, uint64_t & oldest_ms);

  Profile profile_;
  const int64_t activated_ms_;
  const int64_t activated_ns_;
  const bool configured_;
  ArmWatchdog arm_;
  const std::shared_ptr<ControlSource> source_;
  int64_t activity_ns_ = 0;
  int64_t manager_ns_ = 0;
  std::string waiting_for_{"first controller manager activity"};
  std::atomic<int64_t> manager_until_{0};
  std::atomic<int64_t> buses_until_{0};
  std::atomic<bool> device_fault_{false};
  std::atomic<Indication> indication_{Indication::Starting};
  int64_t switching_since_ms_ = -1;
  bool was_ready_ = false;
};
}  // namespace ffw_robot_manager
