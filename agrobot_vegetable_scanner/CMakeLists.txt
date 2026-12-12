cmake_minimum_required(VERSION 3.8)
project(agrobot_vegetable_scanner)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Python libraries: the colour / ONNX detection pipeline (veg_maturity) and the scanner core
ament_python_install_package(veg_maturity)
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/detector_node.py
  scripts/camera_node.py
  scripts/check_camera_mount.py
  scripts/survey_push.sh
  scripts/process_survey.py
  scripts/canopy_scanner_node.py
  scripts/crop_registry_node.py
  scripts/row_scan_mission.py
  scripts/validate_run.py
  scripts/generate_row_world.py
  scripts/prepare_dataset.py
  scripts/export_for_rpi.py
  # 3D voxel map (was agrobot_voxel_mapping)
  scripts/build_voxel_map.py
  scripts/evaluate_map.py
  scripts/voxel_map_server.py
  scripts/check_costmaps.py
  scripts/check_moveit_wall.py
  scripts/make_test_wall.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch worlds models foxglove weights DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_scanner_core test/test_scanner_core.py)
  ament_add_pytest_test(test_maturity test/test_maturity.py)
  ament_add_pytest_test(test_pipeline test/test_pipeline.py)
  ament_add_pytest_test(test_onnx_backend test/test_onnx_backend.py)
  ament_add_pytest_test(test_mvs test/test_mvs.py)
  ament_add_pytest_test(test_voxels test/test_voxels.py)
  ament_add_pytest_test(test_gt_eval test/test_gt_eval.py)
  ament_add_pytest_test(test_bag_io test/test_bag_io.py)
  ament_add_pytest_test(test_survey test/test_survey.py)
  ament_add_pytest_test(test_raycast test/test_raycast.py)
  ament_add_pytest_test(test_refine test/test_refine.py)
  ament_add_pytest_test(test_patchmatch test/test_patchmatch.py)
  ament_add_pytest_test(test_camera test/test_camera.py)
  ament_add_pytest_test(test_survey_roundtrip test/test_survey_roundtrip.py)
  ament_add_pytest_test(test_survey_push test/test_survey_push.py)
endif()

ament_package()
