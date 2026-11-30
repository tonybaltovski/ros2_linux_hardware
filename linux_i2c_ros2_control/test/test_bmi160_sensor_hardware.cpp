// Copyright 2026 Tony Baltovski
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

#include <cmath>

#include "gtest/gtest.h"
#include "linux_i2c_ros2_control/bmi160_sensor_hardware.hpp"

namespace
{
hardware_interface::HardwareInfo make_info(bool timestamp)
{
  hardware_interface::HardwareInfo info;
  info.name = "imu";
  info.type = "sensor";
  info.is_async = false;
  hardware_interface::ComponentInfo sensor;
  sensor.name = "bmi160";
  if (timestamp)
  {
    hardware_interface::InterfaceInfo state;
    state.name = "sample_time_seconds";
    sensor.state_interfaces.push_back(state);
  }
  info.sensors.push_back(sensor);
  return info;
}

TEST(Bmi160SensorHardware, ExportsTimestampOnlyWhenDeclared)
{
  linux_i2c_ros2_control::Bmi160SensorHardware legacy;
  ASSERT_EQ(legacy.on_init(make_info(false)), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(legacy.export_state_interfaces().size(), 10u);

  linux_i2c_ros2_control::Bmi160SensorHardware timed;
  ASSERT_EQ(timed.on_init(make_info(true)), hardware_interface::CallbackReturn::SUCCESS);
  auto states = timed.export_state_interfaces();
  ASSERT_EQ(states.size(), 11u);
  EXPECT_EQ(states.back().get_name(), "bmi160/sample_time_seconds");
  EXPECT_TRUE(std::isnan(states.back().get_optional().value()));

  auto async_info = make_info(true);
  async_info.is_async = true;
  linux_i2c_ros2_control::Bmi160SensorHardware asynchronous;
  EXPECT_EQ(asynchronous.on_init(async_info), hardware_interface::CallbackReturn::ERROR);
}

TEST(Bmi160SensorHardware, InvalidatesMotionAndTimeWhenReadUnavailable)
{
  linux_i2c_ros2_control::Bmi160SensorHardware sensor;
  ASSERT_EQ(sensor.on_init(make_info(true)), hardware_interface::CallbackReturn::SUCCESS);
  auto states = sensor.export_state_interfaces();
  ASSERT_EQ(states.size(), 11u);
  for (std::size_t i = 4; i < states.size(); ++i)
  {
    ASSERT_TRUE(states[i].set_value(1.0));
  }

  EXPECT_EQ(
    sensor.read(rclcpp::Time(0), rclcpp::Duration(0, 0)), hardware_interface::return_type::ERROR);
  for (std::size_t i = 4; i < states.size(); ++i)
  {
    EXPECT_TRUE(std::isnan(states[i].get_optional().value()));
  }
  EXPECT_DOUBLE_EQ(states[3].get_optional().value(), 1.0);
}

}  // namespace
