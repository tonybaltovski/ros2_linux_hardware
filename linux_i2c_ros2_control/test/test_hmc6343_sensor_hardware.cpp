// Copyright 2026 Tony Baltovski
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cmath>

#include "gtest/gtest.h"
#include "linux_i2c_ros2_control/hmc6343_sensor_hardware.hpp"

TEST(Hmc6343SensorHardware, ConvertsCompassHeadingToTrueEnuYaw)
{
  using linux_i2c_ros2_control::compass_yaw_enu;
  EXPECT_NEAR(compass_yaw_enu(0.0, 0.0), M_PI / 2.0, 1e-12);
  EXPECT_NEAR(compass_yaw_enu(90.0, 0.0), 0.0, 1e-12);
  EXPECT_NEAR(compass_yaw_enu(0.0, M_PI / 2.0), 0.0, 1e-12);
  EXPECT_NEAR(std::abs(compass_yaw_enu(270.0, 0.0)), M_PI, 1e-12);
}
