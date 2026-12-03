cmake_minimum_required(VERSION 3.8)
project(agrobot_emra_localization)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(agrobot_emra_controller REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# ---- ROS-free core ----
add_library(emra_loc_core STATIC src/localization_core.cpp)
target_include_directories(emra_loc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(emra_loc_core PUBLIC agrobot_emra_controller::emra_ctrl_core)
set_target_properties(emra_loc_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ---- node ----
add_executable(emra_localizer src/emra_localizer_node.cpp)
target_link_libraries(emra_localizer emra_loc_core)
ament_target_dependencies(emra_localizer rclcpp rclcpp_lifecycle nav2_util nav2_msgs nav_msgs sensor_msgs
  geometry_msgs std_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs)

# ---- offline benchmark (no ROS at run time) ----
add_executable(emra_loc_bench bench/emra_loc_bench.cpp)
target_link_libraries(emra_loc_bench emra_loc_core)
target_compile_definitions(emra_loc_bench PRIVATE DATA_DIR="${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/data")

install(TARGETS emra_localizer emra_loc_bench DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY test/data DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/loc_eval.py DESTINATION lib/${PROJECT_NAME} OPTIONAL)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_localization test/test_localization.cpp TIMEOUT 300)
  target_link_libraries(test_localization emra_loc_core)
  target_compile_definitions(test_localization PRIVATE TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
endif()

# emra_loc_core is exported as agrobot_emra_localization::emra_loc_core (used by the offline evaluation tools)
install(TARGETS emra_loc_core EXPORT export_emra_loc_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_emra_loc_core HAS_LIBRARY_TARGET)
ament_export_dependencies(agrobot_emra_controller)
ament_package()
