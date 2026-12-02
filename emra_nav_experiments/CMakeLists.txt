cmake_minimum_required(VERSION 3.8)
project(emra_nav_experiments)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(agrobot_emra_localization REQUIRED)
find_package(Threads REQUIRED)

add_library(emra_nav_timed_controller SHARED src/timed_controller.cpp)
ament_target_dependencies(emra_nav_timed_controller rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav2_util pluginlib std_msgs)
pluginlib_export_plugin_description_file(nav2_core timed_controller_plugin.xml)

# offline scan-bank evaluation: links the SAME localization core as the node, and the optimiser library of the
# smoother (EMRA / MRA / PSO implementations of the earlier study) for the ablation
add_executable(emra_scan_eval src/scan_eval.cpp ${CMAKE_CURRENT_SOURCE_DIR}/../agrobot_emra_smoother/src/emra_optimizer.cpp)
target_include_directories(emra_scan_eval PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../agrobot_emra_smoother/include)
target_link_libraries(emra_scan_eval agrobot_emra_localization::emra_loc_core Threads::Threads)

install(TARGETS emra_nav_timed_controller LIBRARY DESTINATION lib)
install(TARGETS emra_scan_eval DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(experiment_tests test TIMEOUT 600)
endif()

ament_package()
