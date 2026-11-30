// Copyright 2020 Tony Baltovski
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

#include "gtest/gtest.h"
#include "linux_i2c_ros2_control/pca9685_pwm_system.hpp"
#include "pluginlib/class_loader.hpp"

namespace linux_i2c_ros2_control
{
class Pca9685PwmSystemTest
{
public:
  static uint16_t pulse_ticks(const Pca9685PwmSystem & system)
  {
    return system.pulse_ticks(system.channels_.at(0));
  }
};
}  // namespace linux_i2c_ros2_control

namespace
{
hardware_interface::HardwareInfo make_info()
{
  hardware_interface::HardwareInfo info;
  info.name = "thrusters";
  info.type = "system";
  info.hardware_parameters = {{"i2c_bus", "1"}, {"device_id", "64"}, {"pwm_frequency", "50"}};
  for (int i = 0; i < 2; ++i)
  {
    hardware_interface::ComponentInfo gpio;
    gpio.name = i == 0 ? "left" : "right";
    gpio.parameters = {
      {"channel", std::to_string(i)},
      {"min_pulse_us", "1100"},
      {"center_pulse_us", "1500"},
      {"max_pulse_us", "1900"}};
    hardware_interface::InterfaceInfo command;
    command.name = "normalized";
    gpio.command_interfaces.push_back(command);
    info.gpios.push_back(gpio);
  }
  return info;
}

TEST(Pca9685PwmSystem, RequiresExplicitValidConfiguration)
{
  auto info = make_info();
  linux_i2c_ros2_control::Pca9685PwmSystem system;
  EXPECT_EQ(system.on_init(info), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(system.export_command_interfaces().size(), 2u);

  info.gpios[1].parameters["channel"] = "0";
  linux_i2c_ros2_control::Pca9685PwmSystem duplicate;
  EXPECT_EQ(duplicate.on_init(info), hardware_interface::CallbackReturn::ERROR);

  info = make_info();
  info.gpios[0].parameters.erase("center_pulse_us");
  linux_i2c_ros2_control::Pca9685PwmSystem missing;
  EXPECT_EQ(missing.on_init(info), hardware_interface::CallbackReturn::ERROR);

  info = make_info();
  info.gpios[0].parameters["max_pulse_us"] = "30000";
  linux_i2c_ros2_control::Pca9685PwmSystem too_long;
  EXPECT_EQ(too_long.on_init(info), hardware_interface::CallbackReturn::ERROR);

  info = make_info();
  info.hardware_parameters["pwm_frequency"] = "nan";
  linux_i2c_ros2_control::Pca9685PwmSystem nonfinite;
  EXPECT_EQ(nonfinite.on_init(info), hardware_interface::CallbackReturn::ERROR);

  info = make_info();
  info.gpios[0].command_interfaces[0].name = "velocity";
  linux_i2c_ros2_control::Pca9685PwmSystem bad_interface;
  EXPECT_EQ(bad_interface.on_init(info), hardware_interface::CallbackReturn::ERROR);
}

TEST(Pca9685PwmSystem, SupportsOneAndManyChannels)
{
  auto info = make_info();
  info.gpios.resize(1);
  linux_i2c_ros2_control::Pca9685PwmSystem single;
  ASSERT_EQ(single.on_init(info), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(single.export_command_interfaces().size(), 1u);

  for (int i = 1; i < 16; ++i)
  {
    auto channel = info.gpios.front();
    channel.name = "channel_" + std::to_string(i);
    channel.parameters["channel"] = std::to_string(i);
    info.gpios.push_back(channel);
  }
  linux_i2c_ros2_control::Pca9685PwmSystem all;
  ASSERT_EQ(all.on_init(info), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(all.export_command_interfaces().size(), 16u);
  info.gpios.push_back(info.gpios.front());
  linux_i2c_ros2_control::Pca9685PwmSystem too_many;
  EXPECT_EQ(too_many.on_init(info), hardware_interface::CallbackReturn::ERROR);
}

TEST(Pca9685PwmSystem, LoadsAsHardwarePlugin)
{
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
    "hardware_interface", "hardware_interface::SystemInterface");
  auto plugin = loader.createSharedInstance("linux_i2c_ros2_control/Pca9685PwmSystem");
  EXPECT_EQ(plugin->on_init(make_info()), hardware_interface::CallbackReturn::SUCCESS);
}

TEST(Pca9685PwmSystem, MapsAsymmetricPulseWidths)
{
  auto info = make_info();
  info.gpios[0].parameters["min_pulse_us"] = "1000";
  info.gpios[0].parameters["center_pulse_us"] = "1400";
  info.gpios[0].parameters["max_pulse_us"] = "2000";
  linux_i2c_ros2_control::Pca9685PwmSystem system;
  ASSERT_EQ(system.on_init(info), hardware_interface::CallbackReturn::SUCCESS);
  auto commands = system.export_command_interfaces();
  ASSERT_EQ(commands.size(), 2u);

  const auto check = [&](double command, uint16_t expected)
  {
    ASSERT_TRUE(commands[0].set_value(command));
    EXPECT_EQ(linux_i2c_ros2_control::Pca9685PwmSystemTest::pulse_ticks(system), expected);
  };
  check(-1.0, 205);
  check(-0.5, 246);
  check(0.0, 287);
  check(0.5, 348);
  check(1.0, 410);
}

TEST(Pca9685PwmSystem, RejectsWriteBeforeActivation)
{
  linux_i2c_ros2_control::Pca9685PwmSystem system;
  ASSERT_EQ(system.on_init(make_info()), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(
    system.write(rclcpp::Time(0), rclcpp::Duration(0, 0)), hardware_interface::return_type::ERROR);
}
}  // namespace
