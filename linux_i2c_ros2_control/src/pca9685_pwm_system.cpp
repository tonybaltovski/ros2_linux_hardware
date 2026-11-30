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

#include "linux_i2c_ros2_control/pca9685_pwm_system.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace linux_i2c_ros2_control
{
namespace
{
const auto kLogger = rclcpp::get_logger("linux_i2c_ros2_control.Pca9685PwmSystem");

double required_number(
  const std::unordered_map<std::string, std::string> & params, const std::string & key)
{
  const auto it = params.find(key);
  if (it == params.end())
  {
    throw std::invalid_argument("missing parameter '" + key + "'");
  }
  std::size_t parsed = 0;
  const double result = std::stod(it->second, &parsed);
  if (parsed != it->second.size() || !std::isfinite(result))
  {
    throw std::invalid_argument("invalid parameter '" + key + "': " + it->second);
  }
  return result;
}

uint8_t required_byte(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  unsigned int max)
{
  const double value = required_number(params, key);
  if (value < 0 || value > max || std::floor(value) != value)
  {
    throw std::invalid_argument("parameter '" + key + "' is out of range");
  }
  return static_cast<uint8_t>(value);
}
}  // namespace

hardware_interface::CallbackReturn Pca9685PwmSystem::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (
    hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  try
  {
    bus_ = required_byte(info_.hardware_parameters, "i2c_bus", 255);
    address_ = required_byte(info_.hardware_parameters, "device_id", 127);
    frequency_ = required_number(info_.hardware_parameters, "pwm_frequency");
    if (frequency_ < 24.0 || frequency_ > 1526.0)
    {
      throw std::invalid_argument("pwm_frequency must be between 24 and 1526 Hz");
    }
    const double prescale = std::clamp(
      std::round(
        linux_i2c_devices::PCA9685_INTERNAL_CLK /
        (linux_i2c_devices::PCA9685_MAX_COUNT * frequency_)) -
        1.0,
      3.0, 255.0);
    ticks_per_us_ = linux_i2c_devices::PCA9685_INTERNAL_CLK / (prescale + 1.0) / 1e6;

    if (info_.gpios.empty() || info_.gpios.size() > linux_i2c_devices::PCA9685_NUM_CHANNELS)
    {
      throw std::invalid_argument("one to sixteen PWM GPIOs are required");
    }
    channels_.clear();
    channels_.reserve(info_.gpios.size());
    for (const auto & gpio : info_.gpios)
    {
      Channel channel;
      if (
        gpio.name.empty() || gpio.command_interfaces.size() != 1 ||
        gpio.command_interfaces[0].name != "normalized" || !gpio.state_interfaces.empty())
      {
        throw std::invalid_argument("each GPIO requires one normalized command interface");
      }
      channel.name = gpio.name;
      channel.channel = required_byte(gpio.parameters, "channel", 15);
      channel.min_pulse_us = required_number(gpio.parameters, "min_pulse_us");
      channel.center_pulse_us = required_number(gpio.parameters, "center_pulse_us");
      channel.max_pulse_us = required_number(gpio.parameters, "max_pulse_us");
      if (
        channel.min_pulse_us * ticks_per_us_ < 1.0 ||
        channel.min_pulse_us >= channel.center_pulse_us ||
        channel.center_pulse_us >= channel.max_pulse_us ||
        std::round(channel.max_pulse_us * ticks_per_us_) >= linux_i2c_devices::PCA9685_MAX_COUNT)
      {
        throw std::invalid_argument("invalid pulse widths for GPIO '" + gpio.name + "'");
      }
      for (const auto & existing : channels_)
      {
        if (existing.channel == channel.channel || existing.name == channel.name)
        {
          throw std::invalid_argument("PWM GPIO names and channels must be distinct");
        }
      }
      channels_.push_back(channel);
    }
  }
  catch (const std::logic_error & e)
  {
    RCLCPP_ERROR(kLogger, "Invalid PWM configuration: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Pca9685PwmSystem::on_configure(const rclcpp_lifecycle::State &)
{
  i2c_ = linux_i2c_interface::I2cInterface::get_shared(bus_);
  pwm_ = std::make_unique<linux_i2c_devices::Pca9685>(i2c_, address_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Pca9685PwmSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!pwm_ || pwm_->initialize() < 0 || pwm_->set_pwm_frequency(frequency_) < 0)
  {
    RCLCPP_ERROR(kLogger, "Failed to initialize PCA9685");
    disable_outputs();
    return hardware_interface::CallbackReturn::ERROR;
  }
  for (auto & channel : channels_)
  {
    channel.command = 0.0;
    if (pwm_->set_pwm(channel.channel, 0, pulse_ticks(channel)) < 0)
    {
      RCLCPP_ERROR(kLogger, "Failed to set center pulse on '%s'", channel.name.c_str());
      disable_outputs();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  active_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool Pca9685PwmSystem::disable_outputs()
{
  active_ = false;
  if (!pwm_)
  {
    return true;
  }
  bool success = true;
  for (auto & channel : channels_)
  {
    channel.command = 0.0;
    if (pwm_->set_pwm(channel.channel, 0, 0) < 0)
    {
      RCLCPP_ERROR(kLogger, "Failed to disable output '%s'", channel.name.c_str());
      success = false;
    }
  }
  return success;
}

hardware_interface::CallbackReturn Pca9685PwmSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  return disable_outputs() ? hardware_interface::CallbackReturn::SUCCESS
                           : hardware_interface::CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn Pca9685PwmSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (!disable_outputs())
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  pwm_.reset();
  i2c_.reset();
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface> Pca9685PwmSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> result;
  for (auto & channel : channels_)
  {
    result.emplace_back(channel.name, "normalized", &channel.command);
  }
  return result;
}

uint16_t Pca9685PwmSystem::pulse_ticks(const Channel & channel) const
{
  const double span = channel.command < 0.0
                        ? channel.center_pulse_us - channel.min_pulse_us
                        : channel.max_pulse_us - channel.center_pulse_us;
  return static_cast<uint16_t>(
    std::round((channel.center_pulse_us + channel.command * span) * ticks_per_us_));
}

hardware_interface::return_type Pca9685PwmSystem::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Pca9685PwmSystem::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_ || !pwm_)
  {
    RCLCPP_ERROR(kLogger, "Cannot write to inactive PWM hardware");
    return hardware_interface::return_type::ERROR;
  }
  for (const auto & channel : channels_)
  {
    if (!std::isfinite(channel.command) || std::abs(channel.command) > 1.0)
    {
      RCLCPP_ERROR(kLogger, "Invalid normalized command for '%s'", channel.name.c_str());
      disable_outputs();
      return hardware_interface::return_type::ERROR;
    }
  }
  for (const auto & channel : channels_)
  {
    if (pwm_->set_pwm(channel.channel, 0, pulse_ticks(channel)) < 0)
    {
      RCLCPP_ERROR(kLogger, "Failed to write PWM for '%s'", channel.name.c_str());
      disable_outputs();
      return hardware_interface::return_type::ERROR;
    }
  }
  return hardware_interface::return_type::OK;
}

}  // namespace linux_i2c_ros2_control

PLUGINLIB_EXPORT_CLASS(
  linux_i2c_ros2_control::Pca9685PwmSystem, hardware_interface::SystemInterface)
