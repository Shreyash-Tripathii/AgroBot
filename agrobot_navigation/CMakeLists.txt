cmake_minimum_required(VERSION 3.8)
project(agrobot_navigation)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(nav2_bringup REQUIRED)
find_package(slam_toolbox REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Threads REQUIRED)

set(EMRA_INCLUDE ${CMAKE_CURRENT_SOURCE_DIR}/include)

# ---- EMRA local controller (Nav2 plugin) ----
# ROS-free core (unit-testable, benchmarked without ROS)
add_library(emra_ctrl_core STATIC src/emra_controller/local_grid.cpp src/emra_controller/controller_core.cpp)
target_include_directories(emra_ctrl_core PUBLIC $<BUILD_INTERFACE:${EMRA_INCLUDE}>)
set_target_properties(emra_ctrl_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(agrobot_emra_controller_plugin SHARED src/emra_controller/emra_controller.cpp)
target_link_libraries(agrobot_emra_controller_plugin PUBLIC emra_ctrl_core)
ament_target_dependencies(agrobot_emra_controller_plugin PUBLIC
  rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav2_util pluginlib
  geometry_msgs nav_msgs sensor_msgs std_msgs tf2 tf2_ros tf2_geometry_msgs)
pluginlib_export_plugin_description_file(nav2_core plugins/emra_controller_plugin.xml)

add_executable(emra_ctrl_bench bench/emra_ctrl_bench.cpp)
target_link_libraries(emra_ctrl_bench emra_ctrl_core)

# ---- EMRA localizer (replaces AMCL; reuses the controller's optimiser and distance transforms) ----
add_library(emra_loc_core STATIC src/emra_localization/localization_core.cpp)
target_link_libraries(emra_loc_core PUBLIC emra_ctrl_core)
set_target_properties(emra_loc_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(emra_localizer src/emra_localization/emra_localizer_node.cpp)
target_link_libraries(emra_localizer emra_loc_core)
ament_target_dependencies(emra_localizer rclcpp rclcpp_lifecycle nav2_util nav2_msgs nav_msgs sensor_msgs
  geometry_msgs std_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs)

add_executable(emra_loc_bench bench/emra_loc_bench.cpp)
target_link_libraries(emra_loc_bench emra_loc_core)
target_compile_definitions(emra_loc_bench PRIVATE DATA_DIR="${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/data")

# ---- EMRA smoother (Nav2 plugin: AS-EMRA B-spline / Voronoi-field path smoothing) ----
add_library(emra_smooth_core STATIC
  src/emra_smoother/grid_map_view.cpp src/emra_smoother/path_validator.cpp src/emra_smoother/bspline.cpp
  src/emra_smoother/emra_optimizer.cpp src/emra_smoother/path_problem.cpp src/emra_smoother/smooth_core.cpp)
target_include_directories(emra_smooth_core PUBLIC $<BUILD_INTERFACE:${EMRA_INCLUDE}>)
target_link_libraries(emra_smooth_core PUBLIC Threads::Threads)
set_target_properties(emra_smooth_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(agrobot_emra_smoother_plugin SHARED src/emra_smoother/emra_smoother.cpp)
target_link_libraries(agrobot_emra_smoother_plugin emra_smooth_core)
ament_target_dependencies(agrobot_emra_smoother_plugin rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav2_util
  nav_msgs std_msgs pluginlib tf2 tf2_ros tf2_geometry_msgs)
pluginlib_export_plugin_description_file(nav2_core plugins/emra_smoother_plugin.xml)

# ---- install ----
ament_python_install_package(${PROJECT_NAME})   # agrobot_navigation.maps
install(TARGETS agrobot_emra_controller_plugin agrobot_emra_smoother_plugin
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS emra_localizer emra_loc_bench emra_ctrl_bench DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY test/emra_localization/data DESTINATION share/${PROJECT_NAME})
install(DIRECTORY
  config
  maps
  launch
  behavior_trees
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/global_localizer.py
  scripts/map_autosaver.py
  scripts/frontier_explorer.py
  scripts/emra/run_trials.py
  scripts/emra/loc_eval.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_emra_controller test/emra_controller/test_emra_controller.cpp)
  target_link_libraries(test_emra_controller emra_ctrl_core)
  target_compile_definitions(test_emra_controller PRIVATE
    TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/emra_controller/data")
  ament_add_gtest(test_localization test/emra_localization/test_localization.cpp TIMEOUT 300)
  target_link_libraries(test_localization emra_loc_core)
  target_compile_definitions(test_localization PRIVATE
    TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/emra_localization/data")
  ament_add_gtest(test_emra_smoother test/emra_smoother/test_emra_smoother.cpp TIMEOUT 300)
  target_link_libraries(test_emra_smoother emra_smooth_core)
endif()

ament_package()
