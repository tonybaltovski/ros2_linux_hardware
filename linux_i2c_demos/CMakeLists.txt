cmake_minimum_required(VERSION 3.14)
project(linux_i2c_demos)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(linux_i2c_devices REQUIRED)
find_package(linux_i2c_interface REQUIRED)

generate_parameter_library(screen_rosout_logger_parameters
  src/screen_rosout_logger_parameters.yaml
)
add_executable(screen_rosout_logger src/screen_rosout_logger.cpp)
target_link_libraries(screen_rosout_logger
  linux_i2c_devices::linux_i2c_devices
  linux_i2c_interface::linux_i2c_interface
  rclcpp::rclcpp
  ${rcl_interfaces_TARGETS}
  ${std_msgs_TARGETS}
  screen_rosout_logger_parameters
)

generate_parameter_library(screen_from_str_topic_parameters
  src/screen_from_str_topic_parameters.yaml
)
add_executable(screen_from_str_topic src/screen_from_str_topic.cpp)
target_link_libraries(screen_from_str_topic
  linux_i2c_devices::linux_i2c_devices
  linux_i2c_interface::linux_i2c_interface
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  screen_from_str_topic_parameters
)

generate_parameter_library(pca9685_servo_control_parameters
  src/pca9685_servo_control_parameters.yaml
)
add_executable(pca9685_servo_control src/pca9685_servo_control.cpp)
target_link_libraries(pca9685_servo_control
  linux_i2c_devices::linux_i2c_devices
  linux_i2c_interface::linux_i2c_interface
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  pca9685_servo_control_parameters
)

generate_parameter_library(hmc6343_publisher_parameters
  src/hmc6343_publisher_parameters.yaml
)
add_executable(hmc6343_publisher src/hmc6343_publisher.cpp)
target_link_libraries(hmc6343_publisher
  linux_i2c_devices::linux_i2c_devices
  linux_i2c_interface::linux_i2c_interface
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  hmc6343_publisher_parameters
)

generate_parameter_library(bmi160_publisher_parameters
  src/bmi160_publisher_parameters.yaml
)
add_executable(bmi160_publisher src/bmi160_publisher.cpp)
target_link_libraries(bmi160_publisher
  linux_i2c_devices::linux_i2c_devices
  linux_i2c_interface::linux_i2c_interface
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  bmi160_publisher_parameters
)

install(TARGETS
  screen_rosout_logger screen_from_str_topic pca9685_servo_control hmc6343_publisher bmi160_publisher
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mock_screen test/test_mock_screen.cpp)
  target_link_libraries(test_mock_screen
    linux_i2c_devices::linux_i2c_devices
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
  )
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_cpplint
    ament_cmake_uncrustify
  )
  set(ament_cmake_clang_format_CONFIG_FILE .clang-format)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
