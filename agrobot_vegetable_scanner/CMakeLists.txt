cmake_minimum_required(VERSION 3.8)
project(agrobot_vegetable_scanner)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Python libraries: the colour / ONNX detection pipeline (veg_maturity) and the scanner core
ament_python_install_package(veg_maturity)
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/detector_node.py
  scripts/canopy_scanner_node.py
  scripts/crop_registry_node.py
  scripts/row_scan_mission.py
  scripts/validate_run.py
  scripts/generate_row_world.py
  scripts/prepare_dataset.py
  scripts/export_for_rpi.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch worlds models foxglove weights DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_scanner_core test/test_scanner_core.py)
  ament_add_pytest_test(test_maturity test/test_maturity.py)
  ament_add_pytest_test(test_pipeline test/test_pipeline.py)
  ament_add_pytest_test(test_onnx_backend test/test_onnx_backend.py)
endif()

ament_package()
