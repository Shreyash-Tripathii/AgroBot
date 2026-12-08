cmake_minimum_required(VERSION 3.8)
project(agrobot_voxel_mapping)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/build_voxel_map.py
  scripts/evaluate_map.py
  scripts/voxel_map_server.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_mvs test/test_mvs.py)
  ament_add_pytest_test(test_voxels test/test_voxels.py)
  ament_add_pytest_test(test_gt_eval test/test_gt_eval.py)
  ament_add_pytest_test(test_bag_io test/test_bag_io.py)
  ament_add_pytest_test(test_survey test/test_survey.py)
endif()

ament_package()
