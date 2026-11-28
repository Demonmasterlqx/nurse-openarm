# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(openarm_mit_bringup NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_module(scripts/openarm_mode.py DESTINATION_SUFFIX ${PROJECT_NAME})
ament_get_python_install_dir(python_dir)
install(FILES test/smoke_common.py scripts/friction_analysis.py scripts/motion_clients.py DESTINATION ${python_dir}/${PROJECT_NAME})
install(PROGRAMS scripts/friction_calibration.py DESTINATION lib/${PROJECT_NAME} RENAME friction_calibration)
install(PROGRAMS scripts/openarm_home.py DESTINATION lib/${PROJECT_NAME} RENAME openarm_home)
install(PROGRAMS scripts/openarm_mode.py DESTINATION lib/${PROJECT_NAME} RENAME openarm_mode)
install(DIRECTORY config launch test DESTINATION share/${PROJECT_NAME}
  PATTERN "*.pyc" EXCLUDE)
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_bringup test/test_bringup.py)
  ament_add_pytest_test(test_friction test/test_friction.py)
endif()
ament_package()
