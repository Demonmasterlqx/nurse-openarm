# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(openarm_mit_bringup NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_module(scripts/openarm_mode.py DESTINATION_SUFFIX ${PROJECT_NAME})
install(PROGRAMS scripts/openarm_mode.py DESTINATION lib/${PROJECT_NAME} RENAME openarm_mode)
install(DIRECTORY config launch test DESTINATION share/${PROJECT_NAME}
  PATTERN "*.pyc" EXCLUDE)
ament_package()
