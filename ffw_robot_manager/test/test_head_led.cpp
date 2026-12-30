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

#include "ffw_robot_manager/head_led.hpp"

namespace
{
using ffw_robot_manager::HeadLed;
using Status = HeadLed::Status;
using Values = HeadLed::Values;

TEST(HeadLed, FollowsControlSourceAndShutsDownSolidCyan)
{
  HeadLed led;
  Status status;
  EXPECT_EQ(led.values(false), (Values{{0, 0, 255, 0, 0, 255, 3, 3}}));
  status.control_source = Status::CONTROL_SOURCE_SWITCHING;
  led.set_status(status);
  EXPECT_EQ(led.values(false), (Values{{128, 0, 255, 128, 0, 255, 2, 2}}));
  status.control_source = Status::CONTROL_SOURCE_MODEL_ACTION;
  led.set_status(status);
  EXPECT_EQ(led.values(false), (Values{{0, 255, 255, 0, 255, 255, 3, 3}}));
  status.control_source = "unrecognized";
  led.set_status(status);
  EXPECT_EQ(led.values(false), (Values{{0, 0, 32, 0, 0, 32, 1, 1}}));
  EXPECT_EQ(HeadLed::shutdown(), (Values{{0, 255, 255, 0, 255, 255, 1, 1}}));
}

TEST(HeadLed, DeactivationKeepsLatchedArmFault)
{
  HeadLed led;
  EXPECT_EQ(HeadLed::shutdown(true), led.values(true));
  EXPECT_EQ(HeadLed::shutdown(false), (Values{{0, 255, 255, 0, 255, 255, 1, 1}}));
}

TEST(HeadLed, TeleoperationShowsSwerveAndActiveArms)
{
  HeadLed led;
  Status status;
  status.control_source = Status::CONTROL_SOURCE_TELEOP;
  status.active_arms = Status::ARMS_LEFT;
  led.set_status(status);
  EXPECT_EQ(led.values(false), (Values{{255, 255, 255, 255, 255, 255, 1, 3}}));
  led.set_swerve(true);
  status.active_arms = Status::ARMS_RIGHT;
  led.set_status(status);
  EXPECT_EQ(led.values(false), (Values{{255, 255, 0, 255, 255, 0, 3, 1}}));
  status.active_arms = Status::ARMS_BOTH;
  led.set_status(status);
  EXPECT_EQ(led.values(false), (Values{{255, 255, 0, 255, 255, 0, 1, 1}}));
  status.active_arms = Status::ARMS_NONE;
  led.set_status(status);
  EXPECT_EQ(led.values(false), (Values{{255, 255, 0, 255, 255, 0, 3, 3}}));
}

TEST(HeadLed, FaultsOverrideControlModes)
{
  HeadLed led;
  Status status;
  status.control_source = Status::CONTROL_SOURCE_MODEL_ACTION;
  status.state = Status::STATE_ERROR;
  led.set_status(status);
  const Values red{{255, 0, 0, 255, 0, 0, 2, 2}};
  EXPECT_EQ(led.values(false), red);
  status.state = Status::STATE_ACTIVE;
  led.set_status(status);
  EXPECT_NE(led.values(false), red);
  EXPECT_EQ(led.values(true), red);
}
}  // namespace
