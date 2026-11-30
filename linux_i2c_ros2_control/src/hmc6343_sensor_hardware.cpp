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

#include "linux_i2c_ros2_control/hmc6343_sensor_hardware.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace linux_i2c_ros2_control
{

hardware_interface::CallbackReturn Hmc6343SensorHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SensorInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.sensors.size() != 1 || info_.is_async)
  {
    RCLCPP_ERROR(get_logger(), "Compass requires one sensor and synchronous reads");
    return hardware_interface::CallbackReturn::ERROR;
  }
  try
  {
    const auto parse = [&](const std::string & name)
    {
      const auto & text = info_.hardware_parameters.at(name);
      std::size_t end = 0;
      const double value = std::stod(text, &end);
      if (end != text.size() || !std::isfinite(value))
      {
        throw std::invalid_argument(name);
      }
      return value;
    };
    const double bus = parse("i2c_bus");
    const double address = parse("device_id");
    declination_ = parse("magnetic_declination_rad");
    if (
      bus < 0 || bus > 255 || std::floor(bus) != bus || address < 0 || address > 127 ||
      std::floor(address) != address || std::abs(declination_) > M_PI)
    {
      throw std::invalid_argument("out-of-range compass parameter");
    }
    bus_ = static_cast<uint8_t>(bus);
    address_ = static_cast<uint8_t>(address);
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(get_logger(), "Invalid compass configuration: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  sensor_name_ = info_.sensors[0].name;
  invalidate();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Hmc6343SensorHardware::on_configure(const rclcpp_lifecycle::State &)
{
  try
  {
    i2c_ = linux_i2c_interface::I2cInterface::get_shared(bus_);
    compass_ = std::make_unique<linux_i2c_devices::Hmc6343>(i2c_, address_);
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(get_logger(), "Failed to configure compass: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Hmc6343SensorHardware::on_activate(const rclcpp_lifecycle::State &)
{
  invalidate();
  if (!compass_ || compass_->initialize() < 0)
  {
    RCLCPP_ERROR(get_logger(), "Failed to initialize compass");
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Hmc6343SensorHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  invalidate();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Hmc6343SensorHardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  invalidate();
  compass_.reset();
  i2c_.reset();
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Hmc6343SensorHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> states;
  states.emplace_back(sensor_name_, "yaw", &yaw_);
  states.emplace_back(sensor_name_, "sample_time_seconds", &sample_time_);
  return states;
}

void Hmc6343SensorHardware::invalidate()
{
  yaw_ = std::numeric_limits<double>::quiet_NaN();
  sample_time_ = std::numeric_limits<double>::quiet_NaN();
}

hardware_interface::return_type Hmc6343SensorHardware::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!compass_)
  {
    invalidate();
    RCLCPP_ERROR(get_logger(), "Compass driver not configured");
    return hardware_interface::return_type::ERROR;
  }
  const auto started = std::chrono::steady_clock::now();
  double heading_deg = 0.0;
  if (compass_->read_heading_deg(heading_deg) < 0 || heading_deg < 0.0 || heading_deg >= 360.0)
  {
    invalidate();
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Invalid compass reading");
    return hardware_interface::return_type::OK;
  }
  yaw_ = compass_yaw_enu(heading_deg, declination_);
  sample_time_ = std::chrono::duration<double>(started.time_since_epoch()).count();
  return hardware_interface::return_type::OK;
}

}  // namespace linux_i2c_ros2_control

PLUGINLIB_EXPORT_CLASS(linux_i2c_ros2_control::Hmc6343SensorHardware, hardware_interface::SensorInterface)
