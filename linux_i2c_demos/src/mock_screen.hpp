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

#include <cstdint>
#include <string>
#include <vector>

#include "linux_i2c_devices/screen.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class MockScreen : public linux_i2c_devices::Screen
{
public:
  MockScreen(rclcpp::Node & node, uint8_t rows, uint8_t columns)
  : rows_(rows), columns_(columns), lines_(rows, std::string(columns, ' '))
  {
    publisher_ = node.create_publisher<std_msgs::msg::String>("~/mock_display", 10);
  }

  int initialize() override { return 0; }
  int clear() override
  {
    lines_.assign(rows_, std::string(columns_, ' '));
    row_ = column_ = 0;
    publish();
    return 0;
  }
  int set_cursor(uint8_t row, uint8_t column) override
  {
    if (row >= rows_ || column >= columns_)
    {
      return -1;
    }
    row_ = row;
    column_ = column;
    return 0;
  }
  int print_char(char c) override { return print_msg(std::string(1, c)); }
  int print_msg(const std::string & msg) override
  {
    for (const char c : msg)
    {
      lines_[row_][column_] = c;
      if (++column_ == columns_)
      {
        column_ = 0;
        row_ = (row_ + 1) % rows_;
      }
    }
    publish();
    return 0;
  }
  int stop() override { return 0; }
  uint8_t get_rows() const override { return rows_; }
  uint8_t get_columns() const override { return columns_; }

private:
  void publish()
  {
    std_msgs::msg::String msg;
    for (size_t i = 0; i < lines_.size(); ++i)
    {
      if (i != 0)
      {
        msg.data += '\n';
      }
      msg.data += lines_[i];
    }
    publisher_->publish(msg);
  }

  uint8_t rows_;
  uint8_t columns_;
  uint8_t row_{0};
  uint8_t column_{0};
  std::vector<std::string> lines_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
};
