cmake_minimum_required(VERSION 3.8)
project(agrobot_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/esp32_system_interface.cpp
  src/bno085_shtp.cpp
  src/bno085_sensor_interface.cpp
  src/ultrasonic_serial_interface.cpp
)
target_include_directories(${PROJECT_NAME} PRIVATE include)
ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

# Export the pluginlib XML file
pluginlib_export_plugin_description_file(hardware_interface agrobot_hardware.xml)

install(TARGETS ${PROJECT_NAME}
  DESTINATION lib
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bno085_shtp test/test_bno085_shtp.cpp)
  target_include_directories(test_bno085_shtp PRIVATE include)
  target_link_libraries(test_bno085_shtp ${PROJECT_NAME})
  ament_add_gtest(test_ultrasonic_line test/test_ultrasonic_line.cpp)
  target_include_directories(test_ultrasonic_line PRIVATE include)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

ament_package()
