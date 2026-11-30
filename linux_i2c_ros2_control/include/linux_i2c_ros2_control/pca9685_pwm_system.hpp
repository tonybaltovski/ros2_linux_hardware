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

#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "linux_i2c_devices/pca9685.hpp"
#include "linux_i2c_interface/i2c_interface.hpp"

namespace linux_i2c_ros2_control
{

class Pca9685PwmSystem : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  friend class Pca9685PwmSystemTest;

  struct Channel
  {
    std::string name;
    uint8_t channel{0};
    double min_pulse_us{0.0};
    double center_pulse_us{0.0};
    double max_pulse_us{0.0};
    double command{0.0};
  };

  bool disable_outputs();
  uint16_t pulse_ticks(const Channel & channel) const;

  std::vector<Channel> channels_;
  uint8_t bus_{0};
  uint8_t address_{0};
  double frequency_{0.0};
  double ticks_per_us_{0.0};
  bool active_{false};
  std::shared_ptr<linux_i2c_interface::I2cInterface> i2c_;
  std::unique_ptr<linux_i2c_devices::Pca9685> pwm_;
};

}  // namespace linux_i2c_ros2_control
