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
using Indication = HeadLed::Indication;

TEST(HeadLed, InitialAndIncompleteNeverShowNormalColors)
{
  HeadLed led;
  Status status;
  const Values boot{{255, 72, 0, 255, 72, 0, 3, 3}};
  EXPECT_EQ(led.values(Indication::Ready, 0), boot);
  status.state = Status::STATE_ACTIVE;
  status.control_source = Status::CONTROL_SOURCE_MODEL_ACTION;
  led.set_status(status);
  EXPECT_EQ(led.values(Indication::Starting, 0), boot);
  EXPECT_EQ(led.values(Indication::Incomplete, 0), (Values{{255, 72, 0, 255, 72, 0, 2, 2}}));
  EXPECT_EQ(led.values(Indication::TimedOut, 0), (Values{{255, 0, 0, 255, 0, 0, 1, 1}}));
  const Values pulse{{0, 255, 0, 0, 255, 0, 1, 1}};
  const Values model{{0, 255, 255, 0, 255, 255, 3, 3}};
  EXPECT_EQ(led.values(Indication::Ready, 130), pulse);
  EXPECT_EQ(led.values(Indication::Ready, 729), pulse);
  EXPECT_EQ(led.values(Indication::Ready, 730), model);
  EXPECT_EQ(led.values(Indication::Ready, 4129), model);
  EXPECT_EQ(led.values(Indication::Ready, 4130), pulse);
  EXPECT_EQ(led.values(Indication::Incomplete, 4131), (Values{{255, 72, 0, 255, 72, 0, 2, 2}}));
  EXPECT_EQ(led.values(Indication::Ready, 5000), pulse);
  status.control_source = Status::CONTROL_SOURCE_SWITCHING;
  led.set_status(status);
  EXPECT_EQ(led.values(Indication::Ready, 0), (Values{{128, 0, 255, 128, 0, 255, 2, 2}}));
  status.control_source = "unrecognized";
  led.set_status(status);
  EXPECT_EQ(led.values(Indication::Ready, 0), boot);
}

TEST(HeadLed, ShutdownRequestsSolidCyanUnlessAnErrorOverridesIt)
{
  HeadLed led;
  EXPECT_EQ(led.values(Indication::Stopped, 0), (Values{{0, 255, 255, 0, 255, 255, 1, 1}}));
  Status status;
  status.left_initial_pose_state = Status::INITIAL_POSE_ERROR;
  led.set_status(status);
  const Values red{{255, 0, 0, 255, 0, 0, 2, 2}};
  EXPECT_EQ(led.values(Indication::Stopped, 0), red);
  EXPECT_EQ(led.values(Indication::Starting, 0), red);
}

TEST(HeadLed, TeleoperationShowsSwerveAndActiveArms)
{
  HeadLed led;
  Status status;
  status.state = Status::STATE_ACTIVE;
  status.control_source = Status::CONTROL_SOURCE_TELEOP;
  status.active_arms = Status::ARMS_LEFT;
  led.set_status(status);
  EXPECT_EQ(led.values(Indication::Ready, 90), (Values{{0, 255, 0, 0, 255, 0, 1, 1}}));
  EXPECT_EQ(led.values(Indication::Ready, 690), (Values{{255, 255, 255, 255, 255, 255, 1, 3}}));
  led.set_swerve(true);
  status.active_arms = Status::ARMS_RIGHT;
  led.set_status(status);
  EXPECT_EQ(led.values(Indication::Ready, 690), (Values{{255, 255, 0, 255, 255, 0, 3, 1}}));
  status.active_arms = Status::ARMS_BOTH;
  led.set_status(status);
  EXPECT_EQ(led.values(Indication::Ready, 690), (Values{{255, 255, 0, 255, 255, 0, 1, 1}}));
  status.active_arms = Status::ARMS_NONE;
  led.set_status(status);
  EXPECT_EQ(led.values(Indication::Ready, 690), (Values{{255, 255, 0, 255, 255, 0, 3, 3}}));
}

TEST(HeadLed, FaultsOverrideControlModes)
{
  HeadLed led;
  Status status;
  status.control_source = Status::CONTROL_SOURCE_MODEL_ACTION;
  status.state = Status::STATE_ERROR;
  led.set_status(status);
  const Values red{{255, 0, 0, 255, 0, 0, 2, 2}};
  EXPECT_EQ(led.values(Indication::Ready, 0), red);
  status.state = Status::STATE_ACTIVE;
  led.set_status(status);
  EXPECT_NE(led.values(Indication::Ready, 0), red);
  EXPECT_EQ(led.values(Indication::Fault, 0), red);
}
}  // namespace
