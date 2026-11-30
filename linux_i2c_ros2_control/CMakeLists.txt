cmake_minimum_required(VERSION 3.14)
project(linux_i2c_ros2_control)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(linux_i2c_devices REQUIRED)
find_package(linux_i2c_interface REQUIRED)
find_package(linux_gpio_interface REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/bmi160_sensor_hardware.cpp
  src/gpio_system.cpp
  src/hmc6343_sensor_hardware.cpp
  src/pca9685_pwm_system.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME}
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  linux_i2c_devices::linux_i2c_devices
  linux_i2c_interface::linux_i2c_interface
  linux_gpio_interface::linux_gpio_interface
)

pluginlib_export_plugin_description_file(
  hardware_interface bmi160_sensor_hardware_plugin.xml
)
pluginlib_export_plugin_description_file(
  hardware_interface gpio_system_plugin.xml
)

pluginlib_export_plugin_description_file(
  hardware_interface hmc6343_sensor_hardware_plugin.xml
)
pluginlib_export_plugin_description_file(
  hardware_interface pca9685_pwm_system_plugin.xml
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES bmi160_sensor_hardware_plugin.xml gpio_system_plugin.xml
    hmc6343_sensor_hardware_plugin.xml pca9685_pwm_system_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pca9685_pwm_system test/test_pca9685_pwm_system.cpp)
  target_link_libraries(test_pca9685_pwm_system ${PROJECT_NAME})
  ament_add_gtest(test_bmi160_sensor_hardware test/test_bmi160_sensor_hardware.cpp)
  target_link_libraries(test_bmi160_sensor_hardware ${PROJECT_NAME})
  ament_add_gtest(test_hmc6343_sensor_hardware test/test_hmc6343_sensor_hardware.cpp)
  target_link_libraries(test_hmc6343_sensor_hardware ${PROJECT_NAME})
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_mock_hardware test/test_mock_hardware.py)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_cpplint
    ament_cmake_uncrustify
  )
  set(ament_cmake_clang_format_CONFIG_FILE .clang-format)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  linux_i2c_devices
  linux_i2c_interface
  linux_gpio_interface
)

ament_package()
