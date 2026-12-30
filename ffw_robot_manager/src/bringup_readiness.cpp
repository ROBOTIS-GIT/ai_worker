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
#include "bringup_readiness.hpp"

#include <algorithm>
#include <charconv>
#include <set>
#include <string_view>
#include <utility>

#include "lifecycle_msgs/msg/state.hpp"

namespace ffw_robot_manager
{
namespace
{
using Status = BringupReadiness::Status;
using Reports = BringupReadiness::Reports;
using Names = BringupReadiness::Names;
constexpr int64_t bus_ms = 500;  // DHI at 5 Hz.
constexpr int64_t manager_ms = 2500;  // diagnostic_updater at 1 Hz.
constexpr int64_t ns_per_ms = 1000000;

template<typename Header>
int64_t stamp(const Header & header)
{
  const auto & s = header.stamp;
  if (s.sec < 0 || s.nanosec >= 1000000000u) {return 0;}
  return s.sec * 1000000000LL + s.nanosec;
}

std::string_view field(const Status & status, std::string_view key)
{
  const std::string * value = nullptr;
  for (const auto & item : status.values) {
    if (item.key != key) {continue;}
    if (value) {return {};}  // Ambiguous evidence.
    value = &item.value;
  }
  return value ? std::string_view(*value) : std::string_view{};
}

bool number(const Status & status, const char * key, uint64_t & n)
{
  const auto value = field(status, key);
  if (value.empty()) {return false;}
  const auto end = value.data() + value.size();
  const auto result = std::from_chars(value.data(), end, n);
  return result.ec == std::errc{} && result.ptr == end;
}

bool unique(const Names & names)
{
  return !names.empty() && std::find(names.begin(), names.end(), "") == names.end() &&
         std::set<std::string>(names.begin(), names.end()).size() == names.size();
}

template<typename States>
std::string first_inactive(const States & actual, const Names & required)
{
  for (const auto & name : required) {
    bool seen = false;
    for (const auto & item : actual) {
      if (item.name != name) {continue;}
      if (seen || item.state.id != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE ||
        item.state.label != "active") {return name;}
      seen = true;
    }
    if (!seen) {return name;}
  }
  return {};
}

bool lists_component(const Status & status, const Names & hardware)
{
  for (const auto & name : hardware) {
    if (!field(status, name + ".state").empty()) {return true;}
  }
  return false;
}

bool active_fields(const Status & status, const Names & required)
{
  // Jazzy can report OK with inactive controllers or ERROR for timing jitter.
  // Read each lifecycle field independently of the timing summary.
  if (status.level == Status::STALE) {return false;}
  for (const auto & name : required) {
    if (field(status, name + ".state") != "active") {return false;}
  }
  return true;
}
}  // namespace

BringupReadiness::Bus BringupReadiness::bus_for(const hardware_interface::HardwareInfo & hw)
{
  Bus bus;
  bus.name = hw.name;
  const auto & params = hw.hardware_parameters;
  const auto enabled = params.find("diagnostics_enabled");
  const auto port = params.find("port_name");
  if (hw.hardware_plugin_name != "dynamixel_hardware_interface/DynamixelHardware" ||
    enabled == params.end() || enabled->second != "true" || port == params.end())
  {
    return bus;
  }
  bus.port = port->second;
  const auto scope = params.find("diagnostics_device_scope");
  const bool direct = scope != params.end() && scope->second == "direct_motors";
  for (const auto & gpio : hw.gpios) {
    const auto & p = gpio.parameters;
    const auto type = p.find("type");
    const auto id = p.find("ID");
    if (id == p.end() || type == p.end() || (direct && type->second != "dxl")) {continue;}
    const auto comm = p.find("comm_id");
    const auto & channel = comm == p.end() ? id->second : comm->second;
    auto & sampled = bus.devices[hw.name + "/dxl/" + channel + "/" + id->second];
    sampled |= !gpio.state_interfaces.empty();
  }
  return bus;
}

bool BringupReadiness::complete(const Profile & p)
{
  if (!unique(p.controllers) || !unique(p.hardware) ||
    std::find(p.controllers.begin(), p.controllers.end(), "ffw_robot_manager") ==
    p.controllers.end() || p.buses.size() != p.hardware.size())
  {
    return false;
  }
  std::set<std::string> hardware(p.hardware.begin(), p.hardware.end());
  if (!hardware.count(p.arm)) {return false;}
  std::set<std::string> ports;
  for (const auto & bus : p.buses) {
    if (!hardware.erase(bus.name) || bus.port.empty() || !ports.insert(bus.port).second ||
      std::none_of(bus.devices.begin(), bus.devices.end(), [](const auto & d) {return d.second;}))
    {
      return false;
    }
  }
  return true;
}

BringupReadiness::BringupReadiness(
  Profile profile, std::shared_ptr<ControlSource> source, int64_t now_ms, int64_t ros_ns)
: profile_(std::move(profile)), activated_ms_(now_ms), activated_ns_(ros_ns),
  configured_(complete(profile_)), arm_(profile_.arm, now_ms), source_(std::move(source)) {}

void BringupReadiness::activity(const Activity & msg, int64_t ros_ns)
{
  // Activity is an edge, not a heartbeat. Discard transient samples from a prior activation.
  const auto when = stamp(msg.header);
  if (when <= activated_ns_ || when > ros_ns || when <= activity_ns_ ||
    ros_ns - when >= manager_ms * ns_per_ms) {return;}
  activity_ns_ = when;
  auto pending = first_inactive(msg.hardware_components, profile_.hardware);
  if (pending.empty()) {pending = first_inactive(msg.controllers, profile_.controllers);}
  if (!pending.empty() || !waiting_for_.empty()) {manager_until_ = 0;}
  waiting_for_ = std::move(pending);
}

void BringupReadiness::diagnostics(const Reports & msg, int64_t now_ms, int64_t ros_ns)
{
  const auto when = stamp(msg.header);
  if (when <= activated_ns_ || when <= 0 || when > ros_ns) {return;}
  const int64_t transit_ms = (ros_ns - when + ns_per_ms - 1) / ns_per_ms;
  if (transit_ms >= manager_ms) {return;}
  const auto report_ms = now_ms - transit_ms;

  const Status * controllers = nullptr;
  const Status * hardware = nullptr;
  bool ambiguous = false;
  bool belongs_to_follower = false;
  for (const auto & s : msg.status) {
    if (s.hardware_id == "ros2_control") {
      if (s.name == "controller_manager: Controllers Activity") {
        belongs_to_follower |= !field(s, "ffw_robot_manager.state").empty();
        ambiguous |= controllers != nullptr;
        controllers = &s;
      } else if (s.name == "controller_manager: Hardware Components Activity") {
        belongs_to_follower |= lists_component(s, profile_.hardware);
        ambiguous |= hardware != nullptr;
        hardware = &s;
      }
    }
    if (s.name.size() < 4 || s.name.compare(s.name.size() - 4, 4, "/bus") != 0) {continue;}
    for (auto & bus : profile_.buses) {
      if (s.name != bus.name + "/bus" || s.hardware_id != bus.port || when <= bus.stamp_ns) {
        continue;
      }
      bus.stamp_ns = when;
      if (bus.name == profile_.arm) {arm_.observe(msg, now_ms, ros_ns);}
      update_bus(bus, msg, s, when, report_ms);
      auto earliest = report_ms + bus_ms;
      for (const auto & component : profile_.buses) {
        earliest = std::min(earliest, component.until_ms);
      }
      buses_until_ = earliest;
    }
  }
  // /leader/controller_manager publishes the same unqualified keys on
  // /diagnostics. A leader must neither invalidate nor refresh the follower.
  // An incomplete snapshot with a follower identity still revokes readiness.
  if (belongs_to_follower && when > manager_ns_ && when >= activity_ns_) {
    manager_ns_ = when;
    const bool ok = !ambiguous && waiting_for_.empty() && controllers && hardware &&
      active_fields(*controllers, profile_.controllers) &&
      active_fields(*hardware, profile_.hardware);
    manager_until_ = ok ? report_ms + manager_ms : 0;
  }
}

bool BringupReadiness::devices_ok(
  const Bus & bus, const Reports & msg, uint64_t & oldest_ms)
{
  std::set<std::string> seen;
  bool valid = true;
  for (const auto & s : msg.status) {
    const auto device = bus.devices.find(s.name);
    if (device == bus.devices.end()) {continue;}
    uint64_t seq = 0;
    if (!seen.insert(s.name).second || field(s, "diagnostics_schema") != "2" ||
      field(s, "component") != bus.name ||
      field(s, "bus") != bus.port || field(s, "producer_session") != bus.session ||
      !number(s, "publication_sequence", seq) || seq != bus.publication)
    {
      valid = false;
      continue;
    }
    const bool fault = field(s, "error_code") != "0" || field(s, "hardware_error_status") != "0";
    if (field(s, "estop_active") == "1" ||
      (profile_.indicate_errors && fault && s.level == Status::ERROR &&
      field(s, "sample_fresh") == "true"))
    {
      device_fault_ = true;
    }
    if (fault || field(s, "estop_active") != "0" || field(s, "invalid_value") != "false" ||
      s.level == Status::ERROR || field(s, "phase") != "RUNNING")
    {
      valid = false;
      continue;
    }
    if (!device->second) {
      // DHI reports NOT_CHECKED for command-only GPIOs and the parent RCU.
      valid &= s.level == Status::STALE && field(s, "sample_received") == "false";
      continue;
    }
    uint64_t age = 0;
    uint64_t samples = 0;
    if (!number(s, "sample_age_ms", age) || age >= bus_ms ||
      !number(s, "sample_count", samples) || !samples)
    {
      valid = false;
      continue;
    }
    oldest_ms = std::max(oldest_ms, age);
    const bool no_error_register = field(s, "error_code_available") == "false" &&
      field(s, "hardware_error_available") == "false";
    const auto freshness = field(s, "source_freshness");
    const auto imu_counter = field(s, "imu_sample_count_available");
    valid &= (s.level == Status::OK || (s.level == Status::WARN && no_error_register)) &&
      field(s, "sample_received") == "true" && field(s, "sample_fresh") == "true" &&
      ((freshness == "fresh" && imu_counter == "true") ||
      (freshness == "unknown" && imu_counter == "false"));
  }
  return valid && seen.size() == bus.devices.size();
}

void BringupReadiness::update_bus(
  Bus & bus, const Reports & msg, const Status & s, int64_t when, int64_t report_ms)
{
  bus.until_ms = 0;
  const auto session = field(s, "producer_session");
  uint64_t seq = 0;
  uint64_t count = 0;
  uint64_t age = 0;
  if (field(s, "diagnostics_schema") != "2" || session.empty() ||
    !number(s, "publication_sequence", seq) || !seq ||
    !number(s, "valid_group_responses", count))
  {
    return;
  }
  if (session != bus.session) {
    // A new producer needs two samples and another controller snapshot.
    if (!bus.session.empty()) {manager_until_ = 0;}
    bus.session = session;
    bus.publication = 0;
    bus.responses = 0;
    bus.write_failures = 0;
    bus.recheck_after_ms = 0;
  }
  if (seq <= bus.publication || std::count_if(
      msg.status.begin(), msg.status.end(), [&](const auto & entry) {
        return entry.name == s.name;
      }) != 1)
  {
    return;
  }
  const auto previous = bus.responses;
  bus.responses = std::max(count, previous);
  bus.publication = seq;
  uint64_t oldest_ms = 0;
  const bool valid_devices = devices_ok(bus, msg, oldest_ms);
  if (field(s, "phase") == "FAILED") {device_fault_ = true;}
  // A 5 Hz report can miss a one-cycle GPIO failure on a 100 Hz writer.
  // DHI retries a failed byte every 500 ms. Require two quiet retry intervals
  // before resuming the ready pattern, even if the latest cycle returned OK.
  uint64_t failures = 0;
  if (!number(s, "write_failures", failures) || failures < bus.write_failures) {return;}
  if (failures > bus.write_failures) {
    bus.write_failures = failures;
    bus.recheck_after_ms = report_ms + 1000;
  }
  if (!valid_devices || previous == 0 || count <= previous || report_ms < bus.recheck_after_ms ||
    (s.level != Status::OK && s.level != Status::WARN) ||
    field(s, "phase") != "RUNNING" || field(s, "read_verified") != "true" ||
    field(s, "read_dhi_result") != "0" || field(s, "write_dhi_result") != "0" ||
    !number(s, "last_valid_response_age_ms", age) || age >= bus_ms)
  {
    return;
  }
  // Include device age as well as the time in the ROS queue. A fresh bus can
  // carry an older device observation. Neither may precede this activation.
  const auto oldest = static_cast<int64_t>(std::max(age, oldest_ms));
  if (when - oldest * ns_per_ms <= activated_ns_) {return;}
  bus.until_ms = report_ms - oldest + bus_ms;
}

void ControlSource::observe(const HeadLed::Status & status, const Gid & gid)
{
  if (!have_source_ || gid_ != gid) {confirmed_ms_ = -1;}
  gid_ = gid;
  have_source_ = true;
  led.set_status(status);
}

void ControlSource::check(const Gid * publisher, int64_t now_ms)
{
  // ControlModeStatus is transient-local and event-driven, not a periodic sample.
  // A replacement process cannot inherit a departed publisher's selection.
  confirmed_ms_ = publisher && have_source_ && gid_ == *publisher ? now_ms : -1;
}

bool ControlSource::live(int64_t now_ms, int64_t activated_ms) const
{
  const auto checked = confirmed_ms_.load();
  return checked >= activated_ms && checked <= now_ms && now_ms - checked < 750;
}

BringupReadiness::Indication BringupReadiness::evaluate(
  int64_t now_ms, int64_t ticks_ms, bool & latched)
{
  if (device_fault_.load() || arm_.expired(now_ms, ticks_ms)) {latched = true;}
  const auto mode = source_->led.mode();
  const bool evidence = configured_ && now_ms < manager_until_.load() &&
    now_ms < buses_until_.load() && source_->live(now_ms, activated_ms_) &&
    ticks_ms >= activated_ms_ && ticks_ms <= now_ms && now_ms - ticks_ms < bus_ms;
  const bool timed_out = !was_ready_ && now_ms - activated_ms_ >= profile_.startup_ms;
  if (mode != HeadLed::Mode::Switching) {switching_since_ms_ = -1;}
  Indication result;
  if (latched || mode == HeadLed::Mode::Error) {
    result = Indication::Fault;
  } else if (!evidence || mode == HeadLed::Mode::Starting || mode == HeadLed::Mode::Idle) {
    result = was_ready_ ? Indication::Incomplete :
      (timed_out ? Indication::TimedOut : Indication::Starting);
  } else if (mode == HeadLed::Mode::Switching) {
    if (switching_since_ms_ < 0) {switching_since_ms_ = now_ms;}
    result = timed_out || now_ms - switching_since_ms_ >= profile_.startup_ms ?
      Indication::TimedOut : Indication::Switching;
  } else {
    was_ready_ = true;
    result = Indication::Ready;
  }
  indication_.store(result, std::memory_order_relaxed);
  return result;
}

std::string BringupReadiness::description(int64_t now_ms) const
{
  std::string text;
  switch (indication_.load(std::memory_order_relaxed)) {
    case Indication::Ready: return "ready";
    case Indication::Switching: return "switching control source";
    case Indication::Fault: return "fault (arm watchdog, hardware or control status)";
    case Indication::TimedOut: text = "timeout"; break;
    case Indication::Incomplete: text = "not ready"; break;
    default: text = "starting"; break;
  }
  if (!configured_) {return text + " (no complete DHI profile)";}
  if (!waiting_for_.empty()) {return text + " (waiting for " + waiting_for_ + ")";}
  if (now_ms >= manager_until_.load()) {return text + " (controller manager diagnostics)";}
  for (const auto & bus : profile_.buses) {
    if (now_ms < bus.recheck_after_ms) {return text + " (" + bus.name + " write failures)";}
    if (now_ms >= bus.until_ms) {return text + " (" + bus.name + " RX or device diagnostics)";}
  }
  if (!source_->live(now_ms, activated_ms_)) {
    return text + " (waiting for /control/status publisher)";
  }
  return text + " (control handoff or device clocks)";
}
}  // namespace ffw_robot_manager
