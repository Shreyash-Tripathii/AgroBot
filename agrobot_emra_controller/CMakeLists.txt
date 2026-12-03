cmake_minimum_required(VERSION 3.8)
project(agrobot_emra_controller)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# ---- ROS-free core (unit-testable, benchmarked without ROS) ----
add_library(emra_ctrl_core STATIC src/local_grid.cpp src/controller_core.cpp)
target_include_directories(emra_ctrl_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
set_target_properties(emra_ctrl_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ---- Nav2 controller plugin ----
add_library(${PROJECT_NAME}_plugin SHARED src/emra_controller.cpp)
target_include_directories(${PROJECT_NAME}_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}_plugin PUBLIC emra_ctrl_core)
ament_target_dependencies(${PROJECT_NAME}_plugin PUBLIC
  rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav2_util pluginlib
  geometry_msgs nav_msgs sensor_msgs std_msgs tf2 tf2_ros tf2_geometry_msgs)
pluginlib_export_plugin_description_file(nav2_core emra_controller_plugin.xml)

# ---- benchmark (no ROS needed to run) ----
add_executable(emra_ctrl_bench bench/emra_ctrl_bench.cpp)
target_link_libraries(emra_ctrl_bench emra_ctrl_core)

# emra_ctrl_core is exported as agrobot_emra_controller::emra_ctrl_core (EMRA optimiser + distance transforms),
# reused by agrobot_emra_localization.
install(TARGETS emra_ctrl_core
  EXPORT export_emra_ctrl_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS ${PROJECT_NAME}_plugin
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS emra_ctrl_bench DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(PROGRAMS scripts/run_trials.py DESTINATION lib/${PROJECT_NAME} OPTIONAL)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_emra_controller test/test_emra_controller.cpp)
  target_link_libraries(test_emra_controller emra_ctrl_core)
  target_compile_definitions(test_emra_controller PRIVATE TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
endif()

ament_export_targets(export_emra_ctrl_core HAS_LIBRARY_TARGET)
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(${PROJECT_NAME}_plugin)
ament_export_dependencies(rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav2_util pluginlib)
ament_package()
