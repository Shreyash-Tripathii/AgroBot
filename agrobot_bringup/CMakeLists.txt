cmake_minimum_required(VERSION 3.8)
project(agrobot_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)


install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}
)
# Foxglove: layouts + extension sources (not the npm build products)
install(DIRECTORY foxglove/layouts DESTINATION share/${PROJECT_NAME}/foxglove)
install(DIRECTORY foxglove/extension/src DESTINATION share/${PROJECT_NAME}/foxglove/extension)
install(FILES foxglove/extension/package.json foxglove/extension/package-lock.json foxglove/extension/tsconfig.json
  foxglove/extension/README.md foxglove/extension/CHANGELOG.md foxglove/extension/.gitignore
  DESTINATION share/${PROJECT_NAME}/foxglove/extension)

# Install Python nodes
install(PROGRAMS
  scripts/lidar_manager.py
  scripts/telemetry_monitor.py
  scripts/generate_layouts.py
  scripts/arm_commander.py
  scripts/autonomy_manager.py
  scripts/spin_test.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
