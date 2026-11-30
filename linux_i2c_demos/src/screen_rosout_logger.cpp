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

/**
 * @file screen_rosout_logger.cpp
 * @brief ROS 2 node that subscribes to /rosout and displays log messages on
 *        an I2C screen (LCM1602 LCD or SSD1306 OLED), filtered by severity.
 *
 * Parameters are declared via generate_parameter_library; see
 * screen_rosout_logger_parameters.yaml for the schema.
 */

#include <algorithm>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "linux_i2c_demos/screen_rosout_logger_parameters.hpp"
#include "linux_i2c_devices/lcm1602.hpp"
#include "linux_i2c_devices/screen.hpp"
#include "linux_i2c_devices/ssd1306.hpp"
#include "linux_i2c_interface/i2c_interface.hpp"
#include "mock_screen.hpp"

#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>

class ScreenRosoutLogger : public rclcpp::Node
{
public:
  ScreenRosoutLogger() : Node("screen_rosout_logger")
  {
    param_listener_ =
      std::make_shared<screen_rosout_logger::ParamListener>(this->get_node_parameters_interface());
    const auto params = param_listener_->get_params();

    if (params.display_type == "mock")
    {
      screen_ = std::make_unique<MockScreen>(
        *this, static_cast<uint8_t>(params.rows), static_cast<uint8_t>(params.columns));
    }
    else if (params.display_type == "ssd1306")
    {
      auto i2c_interface =
        std::make_shared<linux_i2c_interface::I2cInterface>(static_cast<uint8_t>(params.i2c_bus));
      screen_ = std::make_unique<linux_i2c_devices::Ssd1306>(
        i2c_interface, static_cast<uint8_t>(params.device_id));
      RCLCPP_INFO(
        this->get_logger(), "SSD1306 OLED on bus %ld at address 0x%02lX", params.i2c_bus,
        params.device_id);
    }
    else
    {
      auto i2c_interface =
        std::make_shared<linux_i2c_interface::I2cInterface>(static_cast<uint8_t>(params.i2c_bus));
      screen_ = std::make_unique<linux_i2c_devices::Lcm1602>(
        i2c_interface, static_cast<uint8_t>(params.device_id), static_cast<uint8_t>(params.rows),
        static_cast<uint8_t>(params.columns));
      RCLCPP_INFO(
        this->get_logger(), "LCM1602 LCD on bus %ld at address 0x%02lX (%ldx%ld)", params.i2c_bus,
        params.device_id, params.columns, params.rows);
    }

    if (screen_->initialize() < 0)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize screen");
    }
    if (screen_->clear() < 0)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to clear screen");
    }

    uint8_t rows = screen_->get_rows();
    uint8_t cols = screen_->get_columns();
    line_buffer_.assign(rows, std::string(cols, ' '));

    sub_log_ = this->create_subscription<rcl_interfaces::msg::Log>(
      "/rosout", 100, std::bind(&ScreenRosoutLogger::log_callback, this, std::placeholders::_1));
  }

  ~ScreenRosoutLogger()
  {
    if (screen_)
    {
      if (screen_->stop() < 0)
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to stop screen");
      }
    }
  }

private:
  static std::string log_to_string(const rcl_interfaces::msg::Log::SharedPtr & log_msg)
  {
    std::stringstream ss;
    switch (log_msg->level)
    {
      case rcl_interfaces::msg::Log::DEBUG:
        ss << "[DEBUG] ";
        break;
      case rcl_interfaces::msg::Log::INFO:
        ss << "[INFO] ";
        break;
      case rcl_interfaces::msg::Log::WARN:
        ss << "[WARN] ";
        break;
      case rcl_interfaces::msg::Log::ERROR:
        ss << "[ERROR] ";
        break;
      case rcl_interfaces::msg::Log::FATAL:
        ss << "[FATAL] ";
        break;
      default:
        ss << static_cast<int>(log_msg->level) << " ";
    }
    ss << "[" << log_msg->name << "] " << log_msg->msg;
    return ss.str();
  }

  std::string fit_to_row(const std::string & text) const
  {
    uint8_t cols = screen_->get_columns();
    std::string row = text.substr(0, cols);
    row.resize(cols, ' ');
    return row;
  }

  void log_callback(const rcl_interfaces::msg::Log::SharedPtr log_msg)
  {
    const auto params = param_listener_->get_params();
    if (log_msg->level < params.min_logger_level)
    {
      return;
    }

    uint8_t rows = screen_->get_rows();
    std::rotate(line_buffer_.begin(), line_buffer_.begin() + 1, line_buffer_.end());
    line_buffer_[rows - 1] = fit_to_row(log_to_string(log_msg));

    if (screen_->clear() < 0)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to clear screen");
    }
    for (uint8_t r = 0; r < rows; ++r)
    {
      if (screen_->set_cursor(r, 0) < 0)
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to set cursor at row %d", r);
      }
      if (screen_->print_msg(line_buffer_[r]) < 0)
      {
        RCLCPP_ERROR(this->get_logger(), "Failed to print message");
      }
    }
  }

  std::shared_ptr<screen_rosout_logger::ParamListener> param_listener_;
  rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr sub_log_;
  std::unique_ptr<linux_i2c_devices::Screen> screen_;
  std::vector<std::string> line_buffer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScreenRosoutLogger>());
  rclcpp::shutdown();
  return 0;
}
