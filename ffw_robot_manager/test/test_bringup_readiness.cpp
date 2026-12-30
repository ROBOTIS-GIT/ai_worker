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
#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "bringup_readiness.hpp"

namespace
{
using Gate = ffw_robot_manager::BringupReadiness;
using Source = ffw_robot_manager::ControlSource;
using HeadLed = ffw_robot_manager::HeadLed;
using Indication = HeadLed::Indication;
using Array = Gate::Reports;
using Status = Gate::Status;

int64_t ros(int64_t ms)
{
  return (ms + 10000) * 1000000;
}

template<typename Msg>
void date(Msg & msg, int64_t ms)
{
  msg.header.stamp.sec = static_cast<int32_t>(ros(ms) / 1000000000);
  msg.header.stamp.nanosec = static_cast<uint32_t>(ros(ms) % 1000000000);
}

void set(Status & s, const std::string & key, const std::string & value)
{
  for (auto & kv : s.values) {
    if (kv.key == key) {kv.value = value; return;}
  }
  auto & kv = s.values.emplace_back();
  kv.key = key;
  kv.value = value;
}

Gate::Profile profile()
{
  Gate::Profile p;
  p.arm = "arm";
  p.hardware = {"arm", "base", "head"};
  p.controllers = {"arm_l_controller", "ffw_robot_manager", "swerve_drive_controller"};
  for (const auto & name : p.hardware) {
    auto & b = p.buses.emplace_back();
    b.name = name;
    b.port = "/dev/" + name;
    b.devices[name + "/dxl/1/1"] = true;
  }
  p.startup_ms = 2000;
  return p;
}

Gate::Activity event(int64_t t)
{
  Gate::Activity a;
  date(a, t);
  const auto p = profile();
  auto add = [](auto & entries, const Gate::Names & names) {
      for (const auto & name : names) {
        auto & entry = entries.emplace_back();
        entry.name = name;
        entry.state.id = 3;
        entry.state.label = "active";
      }
    };
  add(a.controllers, p.controllers);
  add(a.hardware_components, p.hardware);
  return a;
}

Array manager(int64_t t)
{
  Array msg;
  date(msg, t);
  msg.status.resize(2);
  const auto p = profile();
  for (size_t i = 0; i != 2; ++i) {
    auto & s = msg.status[i];
    s.name = i ? "controller_manager: Hardware Components Activity" :
      "controller_manager: Controllers Activity";
    s.hardware_id = "ros2_control";
    for (const auto & name : (i ? p.hardware : p.controllers)) {
      set(s, name + ".state", "active");
    }
  }
  return msg;
}

Array report(const std::string & name, int64_t t, int count, const std::string & session = "one")
{
  Array msg;
  date(msg, t);
  msg.status.resize(2);
  for (auto & s : msg.status) {
    set(s, "producer_session", session);
    set(s, "publication_sequence", std::to_string(t));
    set(s, "diagnostics_schema", "2");
    set(s, "phase", "RUNNING");
  }
  auto & s = msg.status.front();
  s.name = name + "/bus";
  s.hardware_id = "/dev/" + name;
  set(s, "read_verified", "true");
  set(s, "read_dhi_result", "0");
  set(s, "write_dhi_result", "0");
  set(s, "write_failures", "0");
  set(s, "last_valid_response_age_ms", "2");
  set(s, "valid_group_responses", std::to_string(count));
  auto & d = msg.status.back();
  d.name = name + "/dxl/1/1";
  set(d, "component", name);
  set(d, "bus", s.hardware_id);
  set(d, "sample_received", "true");
  set(d, "sample_fresh", "true");
  set(d, "sample_count", std::to_string(count));
  set(d, "sample_age_ms", "2");
  set(d, "imu_sample_count_available", "false");
  set(d, "invalid_value", "false");
  set(d, "error_code", "0");
  set(d, "hardware_error_status", "0");
  set(d, "estop_active", "0");
  set(d, "error_code_available", "true");
  set(d, "hardware_error_available", "false");
  set(d, "source_freshness", "unknown");
  return msg;
}

class Readiness : public ::testing::Test
{
protected:
  std::shared_ptr<Source> source = std::make_shared<Source>();
  Gate gate{profile(), source, 0, ros(0)};
  Source::Gid gid{{1}};
  bool latched = false;

  void observe(const Array & m, int64_t t) {gate.diagnostics(m, t, ros(t));}

  void rx(int t)
  {
    for (const auto name : {"arm", "base", "head"}) {observe(report(name, t, t), t);}
  }

  void selection(int t)
  {
    HeadLed::Status status;
    status.state = HeadLed::Status::STATE_HOLDING;
    status.control_source = HeadLed::Status::CONTROL_SOURCE_MODEL_ACTION;
    source->observe(status, gid);
    source->check(&gid, t);
  }

  Indication state(int t) {return gate.evaluate(t, t, latched);}

  void ready()
  {
    gate.activity(event(20), ros(20));
    observe(manager(40), 40);
    selection(50);
    rx(100);
    rx(300);
    ASSERT_EQ(state(301), Indication::Ready);
  }
};

TEST_F(Readiness, NeitherHealthySerialNorASelectionCanProveControllerReadiness)
{
  rx(100);
  rx(300);
  selection(300);
  EXPECT_EQ(state(300), Indication::Starting);
  observe(manager(310), 310);
  EXPECT_EQ(state(310), Indication::Starting);
  gate.activity(event(320), ros(320));
  EXPECT_EQ(state(320), Indication::Starting);
  observe(manager(330), 330);
  EXPECT_EQ(state(330), Indication::Ready);
}

TEST_F(Readiness, ManagerOnlyFirstResponseAndTicksAreInsufficient)
{
  gate.activity(event(20), ros(20));
  observe(manager(40), 40);
  selection(50);
  EXPECT_EQ(state(60), Indication::Starting);
  rx(100);
  EXPECT_EQ(state(100), Indication::Starting);
  observe(report("arm", 300, 300), 300);
  observe(report("head", 300, 300), 300);
  EXPECT_EQ(state(300), Indication::Starting);
  observe(report("base", 305, 305), 305);
  EXPECT_EQ(gate.evaluate(306, -1, latched), Indication::Starting);
  EXPECT_EQ(state(307), Indication::Ready);
  EXPECT_EQ(state(810), Indication::Fault);
}

TEST_F(Readiness, InactiveAndMissingImmediatelyRevokeReadyUntilFreshReconfirmation)
{
  ready();
  auto a = event(315);
  a.controllers[0].state.id = 2;
  gate.activity(a, ros(315));
  EXPECT_EQ(state(316), Indication::Incomplete);
  EXPECT_NE(gate.description(316).find("arm_l_controller"), std::string::npos);
  observe(manager(320), 320);
  EXPECT_EQ(state(320), Indication::Incomplete);
  gate.activity(event(340), ros(340));
  observe(manager(335), 341);
  EXPECT_EQ(state(341), Indication::Incomplete);
  observe(manager(350), 350);
  ASSERT_EQ(state(351), Indication::Ready);
  a = event(360);
  a.hardware_components.pop_back();
  gate.activity(a, ros(360));
  EXPECT_EQ(state(360), Indication::Incomplete);
}

TEST_F(Readiness, PeriodicSpecificStatesOverrideAggregateSeverity)
{
  ready();
  auto m = manager(325);
  set(m.status[0], "swerve_drive_controller.state", "inactive");
  observe(m, 325);
  EXPECT_EQ(state(326), Indication::Incomplete);
  m = manager(340);
  m.status[1].level = Status::ERROR;  // Periodicity and timing, with every required state active.
  observe(m, 340);
  EXPECT_EQ(state(340), Indication::Ready);
  m = manager(350);
  m.status[1].values.pop_back();
  observe(m, 350);
  EXPECT_EQ(state(350), Indication::Incomplete);
  m = manager(365);
  m.status[0].level = Status::STALE;
  observe(m, 365);
  EXPECT_EQ(state(365), Indication::Incomplete);
  m = manager(370);
  m.status.push_back(m.status.front());
  observe(m, 370);
  EXPECT_EQ(state(370), Indication::Incomplete);
}

TEST_F(Readiness, LeaderReportsCannotInvalidateOrRefreshFollowerState)
{
  ready();
  for (int t = 400; t <= 2600; t += 200) {
    auto leader = manager(t);
    for (auto & status : leader.status) {
      status.values.clear();
    }
    set(leader.status[0], "joint_state_broadcaster.state", "active");
    set(leader.status[0], "joystick_controller_left.state", "active");
    set(leader.status[1], "ffw_a2_leader.state", "active");
    observe(leader, t);
    rx(t);
    selection(t);
    EXPECT_EQ(state(t), t < 2540 ? Indication::Ready : Indication::Incomplete);
  }
  observe(manager(2610), 2610);
  ASSERT_EQ(state(2610), Indication::Ready);
  auto partial = manager(2620);
  partial.status[1].values.clear();
  observe(partial, 2620);
  EXPECT_EQ(state(2621), Indication::Incomplete);
  observe(manager(2630), 2630);
  ASSERT_EQ(state(2630), Indication::Ready);
  partial = manager(2640);
  partial.status.erase(partial.status.begin());
  observe(partial, 2640);
  EXPECT_EQ(state(2641), Indication::Incomplete);
}

TEST_F(Readiness, ActivityIsAnEdgeAndPeriodicEvidenceMustNotExpire)
{
  ready();
  for (int t = 500; t <= 2700; t += 200) {
    rx(t);
    selection(t);
    if (t < 2500) {EXPECT_EQ(state(t), Indication::Ready);}
  }
  EXPECT_EQ(state(2700), Indication::Incomplete);
  observe(manager(2701), 2701);
  EXPECT_EQ(state(2701), Indication::Ready);
}

TEST_F(Readiness, RejectStaleDuplicateDelayedAndUnrelatedReports)
{
  ready();
  observe(report("base", 300, 400), 480);
  observe(report("base", 510, 410), 490);
  observe(report("base", -5, 500), 500);
  auto r = report("base", 600, 600);
  r.status.front().hardware_id = "/another_port";
  observe(r, 600);
  observe(report("head", 700, 700), 700);
  observe(report("arm", 700, 700), 700);
  selection(700);
  EXPECT_EQ(state(798), Indication::Incomplete);
  observe(report("base", 805, 805), 1100);
  observe(report("arm", 1150, 1150), 1150);
  observe(report("head", 1150, 1150), 1150);
  EXPECT_EQ(state(1200), Indication::Ready);
  // Report timestamp 805 minus 2 ms sample age plus the 500 ms deadline.
  EXPECT_EQ(state(1302), Indication::Ready);
  EXPECT_EQ(state(1303), Indication::Incomplete);
}

TEST_F(Readiness, SourceRequiresTheActualPublisherAndDoesNotOutliveIt)
{
  ready();
  source->check(nullptr, 330);
  EXPECT_EQ(state(330), Indication::Incomplete);
  const Source::Gid other{{2}};
  source->check(&other, 340);
  EXPECT_EQ(state(340), Indication::Incomplete);
  selection(350);
  ASSERT_EQ(state(355), Indication::Ready);
  rx(650);
  rx(950);
  EXPECT_EQ(state(1100), Indication::Incomplete);
}

TEST_F(Readiness, CannotSubstituteARepeatedReadOrAnUnverifiedWrite)
{
  ready();
  observe(report("base", 320, 300), 320);
  EXPECT_EQ(state(320), Indication::Incomplete);
  int t = 330;
  for (const auto & item : std::vector<std::pair<std::string, std::string>>{
      {"read_verified", "false"}, {"valid_group_responses", "0"},
      {"last_valid_response_age_ms", "500"}, {"last_valid_response_age_ms", "0ms"},
      {"last_valid_response_age_ms", "-1"}, {"phase", "INACTIVE"},
      {"read_dhi_result", "-3002"}, {"write_dhi_result", "3"},
      {"publication_sequence", "1"}, {"producer_session", ""}})
  {
    auto invalid = report("base", t, t);
    set(invalid.status[0], item.first, item.second);
    observe(invalid, t++);
    EXPECT_EQ(state(t), Indication::Incomplete) << item.first;
  }
}

TEST_F(Readiness, ASecondContradictoryReportCannotQualifyTheSameBus)
{
  ready();
  auto r = report("base", 320, 320);
  r.status.push_back(r.status.front());
  r.status.back().level = Status::ERROR;
  observe(r, 320);
  EXPECT_EQ(state(320), Indication::Incomplete);
  observe(report("base", 335, 335), 335);
  EXPECT_EQ(state(335), Indication::Ready);
  r = report("base", 350, 350);
  r.status[0].values.push_back(r.status[0].values.front());
  observe(r, 350);
  EXPECT_EQ(state(350), Indication::Incomplete);
}

TEST_F(Readiness, FailedByteRetriesCannotHideBehindSuccessfulNoOpCycles)
{
  ready();
  for (int t = 400; t <= 3000; t += 200) {
    observe(report("base", t, t), t);
    observe(report("arm", t, t), t);
    auto r = report("head", t, t);
    // The instantaneous result remains OK. A failed byte is retried in between reports.
    set(r.status.front(), "write_failures", std::to_string(std::min(4, 1 + (t - 400) / 500)));
    observe(r, t);
    selection(t);
    if (t % 1000 == 0) {observe(manager(t), t);}
    EXPECT_EQ(state(t), t < 3000 ? Indication::Incomplete : Indication::Ready);
  }
  auto older = report("head", 3010, 3010);
  observe(older, 3010);
  EXPECT_EQ(state(3011), Indication::Incomplete);
}

TEST_F(Readiness, GoingBackwardsInOneSessionCannotCreateNewEvidence)
{
  ready();
  observe(report("base", 310, 1), 310);
  observe(report("base", 350, 2), 350);
  EXPECT_EQ(state(350), Indication::Incomplete);
  observe(report("base", 360, 301), 360);
  EXPECT_EQ(state(360), Indication::Ready);
}

TEST_F(Readiness, ASourceHandoffIsNeverAReadySignal)
{
  ready();
  HeadLed::Status status;
  status.state = HeadLed::Status::STATE_ACTIVATING;
  status.control_source = HeadLed::Status::CONTROL_SOURCE_SWITCHING;
  source->observe(status, gid);
  for (int t = 400; t <= 2400; t += 200) {
    rx(t);
    source->check(&gid, t);
    observe(manager(t), t);
    EXPECT_EQ(state(t), t < 2400 ? Indication::Switching : Indication::TimedOut);
  }
  selection(2420);
  EXPECT_EQ(state(2420), Indication::Ready);
}

TEST_F(Readiness, AStatusOrSourceAloneCannotKeepFrozenDeviceClocksReady)
{
  ready();
  for (int t = 400; t <= 1000; t += 200) {
    rx(t);
    selection(t);
  }
  EXPECT_EQ(gate.evaluate(1000, 301, latched), Indication::Incomplete);
  EXPECT_EQ(state(1001), Indication::Ready);
}

TEST_F(Readiness, NewProducerMustAdvanceAndReconfirmLifecycle)
{
  ready();
  observe(report("base", 350, 1, "new"), 350);
  EXPECT_EQ(state(350), Indication::Incomplete);
  observe(report("base", 390, 2, "new"), 390);
  EXPECT_EQ(state(390), Indication::Incomplete);
  observe(manager(400), 400);
  EXPECT_EQ(state(400), Indication::Ready);
}

TEST_F(Readiness, AllowOnlyConfiguredLimitationsOfDeviceCoverage)
{
  ready();
  auto r = report("base", 340, 340);
  r.status[0].level = Status::WARN;
  r.status[1].level = Status::WARN;
  set(r.status[1], "error_code_available", "false");
  observe(r, 340);
  EXPECT_EQ(state(340), Indication::Ready);
  r = report("base", 350, 350);
  r.status[1].level = Status::WARN;
  observe(r, 350);
  EXPECT_EQ(state(350), Indication::Incomplete);
  r = report("base", 360, 360);
  r.status.pop_back();
  observe(r, 360);
  EXPECT_EQ(state(360), Indication::Incomplete);
  r = report("head", 366, 366);
  set(r.status[1], "source_freshness", "not_fresh");
  observe(r, 366);
  observe(report("base", 370, 370), 370);
  EXPECT_EQ(state(370), Indication::Incomplete);
}

TEST_F(Readiness, EstopAndHardwareErrorsTakePriorityOverNormalSource)
{
  ready();
  auto r = report("base", 340, 340);
  set(r.status[1], "estop_active", "1");
  observe(r, 340);
  EXPECT_EQ(state(341), Indication::Fault);
  rx(350);
  EXPECT_EQ(state(355), Indication::Fault);
  EXPECT_TRUE(latched);
}

TEST_F(Readiness, SourceAndTimedOutStartupCannotBeMistakenForReady)
{
  gate.activity(event(20), ros(20));
  for (int t = 100; t <= 2100; t += 200) {
    rx(t);
    observe(manager(t), t);
    EXPECT_EQ(state(t), t < 2000 ? Indication::Starting : Indication::TimedOut);
  }
  selection(2110);
  EXPECT_EQ(state(2110), Indication::Ready);
  HeadLed::Status error;
  error.state = HeadLed::Status::STATE_ERROR;
  source->observe(error, gid);
  EXPECT_EQ(state(2111), Indication::Fault);
}

TEST_F(Readiness, OldestDeviceLimitsValidityEvenWithCurrentBusAndPublisher)
{
  ready();
  auto r = report("head", 720, 720);
  set(r.status.back(), "sample_age_ms", "410");
  observe(r, 770);
  for (const auto name : {"base", "arm"}) {
    observe(report(name, 780, 780), 780);
                                                                                }
  selection(780);
  EXPECT_EQ(state(809), Indication::Ready);
  EXPECT_EQ(state(810), Indication::Incomplete);
  r = report("head", 820, 820);
  set(r.status.back(), "sample_count", "0");
  observe(r, 820);
  EXPECT_EQ(state(821), Indication::Incomplete);
  r = report("head", 830, 830);
  set(r.status.back(), "imu_sample_count_available", "true");
  observe(r, 830);
  EXPECT_EQ(state(831), Indication::Incomplete);
  r = report("head", 840, 840);
  set(r.status.back(), "imu_sample_count_available", "true");
  set(r.status.back(), "source_freshness", "fresh");
  observe(r, 840);
  EXPECT_EQ(state(841), Indication::Ready);
}

TEST_F(Readiness, ASteadyLifecycleDoesNotNeedRepeatedEventsButAlwaysNeedsNewRx)
{
  ready();
  for (int t = 400; t <= 120000; t += 200) {
    rx(t);
    if (t % 1000 == 0) {observe(manager(t), t);}
    source->check(&gid, t);
    ASSERT_EQ(state(t), Indication::Ready);
  }
  for (int t = 120200; t <= 121000; t += 200) {
    for (const auto name : {"arm", "base"}) {
      observe(report(name, t, t), t);
    }
    observe(manager(t), t);
    source->check(&gid, t);
    EXPECT_EQ(state(t), t < 120498 ? Indication::Ready : Indication::Incomplete);
  }
  observe(report("head", 121010, 121010), 121010);
  EXPECT_EQ(state(121011), Indication::Ready);
}

TEST_F(Readiness, SourceOwnershipMustBeCheckedAgainAfterControllerRestart)
{
  ready();
  EXPECT_FALSE(source->live(340, 330));
  const Source::Gid second{{2}};
  source->check(&second, 350);
  EXPECT_FALSE(source->live(351, 330));
  source->check(&gid, 360);
  EXPECT_TRUE(source->live(361, 330));
  Source fresh;
  fresh.check(&gid, 360);
  EXPECT_FALSE(fresh.live(361, 330));
}

TEST_F(Readiness, ReactivationDropsCachedEventsAndReports)
{
  ready();
  Gate next(profile(), source, 330, ros(330));
  next.activity(event(310), ros(350));
  next.diagnostics(manager(315), 350, ros(350));
  for (const auto name : {"arm", "base", "head"}) {
    next.diagnostics(report(name, 320, 320), 350, ros(350));
    next.diagnostics(report(name, 340, 340), 350, ros(350));
  }
  HeadLed::Status s;
  s.state = HeadLed::Status::STATE_HOLDING;
  s.control_source = HeadLed::Status::CONTROL_SOURCE_MODEL_ACTION;
  source->observe(s, gid);
  source->check(&gid, 355);
  EXPECT_EQ(next.evaluate(356, 350, latched), Indication::Starting);
  next.activity(event(370), ros(370));
  next.diagnostics(manager(380), 380, ros(380));
  EXPECT_EQ(next.evaluate(381, 381, latched), Indication::Starting);
  for (const auto name : {"arm", "base", "head"}) {
    next.diagnostics(report(name, 400, 400), 400, ros(400));
  }
  EXPECT_EQ(next.evaluate(405, 405, latched), Indication::Ready);
}

TEST(ReadinessProfile, RejectEmptyDuplicateIncompleteOrNonReceivingBuses)
{
  auto p = profile();
  EXPECT_TRUE(Gate::complete(p));
  p.controllers.clear();
  EXPECT_FALSE(Gate::complete(p));
  p = profile();
  p.controllers.push_back(p.controllers.front());
  EXPECT_FALSE(Gate::complete(p));
  p = profile();
  p.hardware.pop_back();
  EXPECT_FALSE(Gate::complete(p));
  p = profile();
  p.buses[1].port = p.buses[0].port;
  EXPECT_FALSE(Gate::complete(p));
  p = profile();
  p.buses[2].devices.begin()->second = false;
  EXPECT_FALSE(Gate::complete(p));
}
}  // namespace
