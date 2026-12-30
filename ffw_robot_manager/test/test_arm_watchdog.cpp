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
#include <limits>
#include <string>
#include "arm_watchdog.hpp"

namespace
{
using ffw_robot_manager::ArmWatchdog;
using diagnostic_msgs::msg::DiagnosticArray;

DiagnosticArray report(
  const std::string & count, const std::string & age, const std::string & phase = "RUNNING")
{
  DiagnosticArray msg;
  msg.header.stamp.sec = 1;
  auto & bus = msg.status.emplace_back();
  bus.name = "arm/bus";
  auto add = [&bus](const char * key, const std::string & value) {
      auto & field = bus.values.emplace_back();
      field.key = key;
      field.value = value;
    };
  add("phase", phase);
  add("valid_group_responses", count);
  add("last_valid_response_age_ms", age);
  return msg;
}

TEST(ArmWatchdog, DeadlineAccountsForSampleAgeAndDelivery)
{
  ArmWatchdog watch("arm", 0);
  watch.observe(report("10", "40"), 250, 1010000000);
  EXPECT_FALSE(watch.expired(700));
  EXPECT_TRUE(watch.expired(701));
}

TEST(ArmWatchdog, OldOrUnrelatedReportsDoNotExtendDeadline)
{
  ArmWatchdog watch("arm", 0);
  watch.observe(report("0", "0"), 10, 1000000000);
  watch.observe(report("1", "0", "INACTIVE"), 100, 1000000000);
  watch.observe(report("1", "0", "FAILED"), 100, 1000000000);
  watch.observe(report("3", "-1"), 200, 1000000000);
  watch.observe(report("4", "0ms"), 200, 1000000000);
  watch.observe(report("4", "0"), 200, 999999999);
  watch.observe(report("4", "0"), 600, 1501000000);
  auto other = report("6", "0");
  other.status.front().name = "base/bus";
  watch.observe(other, 450, 1000000000);
  EXPECT_TRUE(watch.expired(501));
}

TEST(ArmWatchdog, ReplayedCountCannotKeepTheArmAlive)
{
  ArmWatchdog watch("arm", 0);
  watch.observe(report("15", "0"), 100, 1000000000);
  watch.observe(report("15", "0"), 400, 1000000000);
  watch.observe(report("14", "0"), 500, 1000000000);
  EXPECT_TRUE(watch.expired(601));
}

TEST(ArmWatchdog, ReadFailureStillReportsLastSuccessfulGroup)
{
  ArmWatchdog watch("arm", 0);
  watch.observe(report("1", "0"), 100, 1000000000);
  auto failure = report("16", "30");
  failure.status.front().level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  watch.observe(failure, 300, 1000000000);
  EXPECT_FALSE(watch.expired(700));
  EXPECT_TRUE(watch.expired(771));
}

TEST(ArmWatchdog, BothDeviceClocksCanConfirmRecoveryBetweenReports)
{
  ArmWatchdog watch("arm", 0);
  watch.observe(report("11", "0"), 100, 1000000000);
  watch.observe(report("11", "400"), 500, 1000000000);
  EXPECT_TRUE(watch.expired(601));
  EXPECT_TRUE(watch.expired(601, 100));
  EXPECT_FALSE(watch.expired(601, 550));
  EXPECT_TRUE(watch.expired(1001, 990));  // Missing diagnostics.
}

TEST(ArmWatchdog, DeviceClocksAloneCannotReplaceDiagnostics)
{
  ArmWatchdog watch("arm", 0);
  watch.observe(report("0", "0"), 300, 1000000000);
  watch.observe(report("12", "0", "FAILED"), 400, 1000000000);
  EXPECT_TRUE(watch.expired(501, 500));
}

TEST(DeviceTick, RequiresProgressAndHandlesWrapAndReset)
{
  using ffw_robot_manager::advance_tick;
  int previous = -1;
  EXPECT_FALSE(advance_tick(32766, previous));
  EXPECT_FALSE(advance_tick(32766, previous));
  EXPECT_TRUE(advance_tick(0, previous));
  EXPECT_TRUE(advance_tick(10, previous));
  EXPECT_FALSE(advance_tick(7, previous));
  EXPECT_TRUE(advance_tick(17, previous));
  EXPECT_FALSE(advance_tick(16384 + 17, previous));
}

TEST(DeviceTick, InvalidReadingsCannotCreateANewSample)
{
  using ffw_robot_manager::advance_tick;
  int previous = 33;
  EXPECT_FALSE(advance_tick(-1, previous));
  EXPECT_FALSE(advance_tick(32768, previous));
  EXPECT_FALSE(advance_tick(34.1, previous));
  EXPECT_FALSE(advance_tick(std::numeric_limits<double>::quiet_NaN(), previous));
  EXPECT_FALSE(advance_tick(std::numeric_limits<double>::infinity(), previous));
  EXPECT_EQ(33, previous);
}
}  // namespace
