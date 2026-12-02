cmake_minimum_required(VERSION 3.8)
project(agrobot_emra_smoother)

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
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Threads REQUIRED)

# ---- ROS-free core: the original AS-EMRA planner pieces + the smoothing pipeline ----
add_library(emra_smooth_core STATIC
  src/grid_map_view.cpp src/path_validator.cpp src/bspline.cpp src/emra_optimizer.cpp src/path_problem.cpp
  src/smooth_core.cpp)
target_include_directories(emra_smooth_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(emra_smooth_core PUBLIC Threads::Threads)
set_target_properties(emra_smooth_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(${PROJECT_NAME}_plugin SHARED src/emra_smoother.cpp)
target_link_libraries(${PROJECT_NAME}_plugin emra_smooth_core)
ament_target_dependencies(${PROJECT_NAME}_plugin rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav2_util
  nav_msgs std_msgs pluginlib tf2 tf2_ros tf2_geometry_msgs)
pluginlib_export_plugin_description_file(nav2_core emra_smoother_plugin.xml)

install(TARGETS ${PROJECT_NAME}_plugin emra_smooth_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_emra_smoother test/test_emra_smoother.cpp TIMEOUT 300)
  target_link_libraries(test_emra_smoother emra_smooth_core)
endif()

ament_export_libraries(${PROJECT_NAME}_plugin)
ament_package()
