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

#include <chrono>
#include <string>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "../src/mock_screen.hpp"

TEST(MockScreen, PublishesDisplayAndRejectsInvalidCursor)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<rclcpp::Node>(
      "mock_screen_test", rclcpp::NodeOptions().use_intra_process_comms(true));
    std::string display;
    auto subscription = node->create_subscription<std_msgs::msg::String>(
      "~/mock_display", 10,
      [&display](const std_msgs::msg::String & msg) { display = msg.data; });
    MockScreen screen(*node, 2, 4);
    EXPECT_EQ(screen.initialize(), 0);
    EXPECT_EQ(screen.set_cursor(2, 0), -1);
    EXPECT_EQ(screen.set_cursor(0, 4), -1);
    EXPECT_EQ(screen.print_msg("abcdef"), 0);
    rclcpp::spin_some(node);
    EXPECT_EQ(display, "abcd\nef  ");
    EXPECT_EQ(screen.clear(), 0);
    rclcpp::spin_some(node);
    EXPECT_EQ(display, "    \n    ");
    EXPECT_EQ(screen.stop(), 0);
  }
  rclcpp::shutdown();
}
