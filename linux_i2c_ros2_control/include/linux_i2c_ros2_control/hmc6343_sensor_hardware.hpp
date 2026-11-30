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

#pragma once

#include <limits>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/sensor_interface.hpp"
#include "linux_i2c_devices/hmc6343.hpp"
#include "linux_i2c_interface/i2c_interface.hpp"

namespace linux_i2c_ros2_control
{

inline double compass_yaw_enu(double heading_degrees, double declination_radians)
{
  return std::remainder(
    M_PI / 2.0 - (heading_degrees * M_PI / 180.0 + declination_radians), 2.0 * M_PI);
}

class Hmc6343SensorHardware : public hardware_interface::SensorInterface
{
public:
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  void invalidate();
  std::string sensor_name_;
  uint8_t bus_{1};
  uint8_t address_{linux_i2c_devices::HMC6343_DEFAULT_ADDRESS};
  double declination_{0.0};
  double yaw_{std::numeric_limits<double>::quiet_NaN()};
  double sample_time_{std::numeric_limits<double>::quiet_NaN()};
  std::shared_ptr<linux_i2c_interface::I2cInterface> i2c_;
  std::unique_ptr<linux_i2c_devices::Hmc6343> compass_;
};

}  // namespace linux_i2c_ros2_control
