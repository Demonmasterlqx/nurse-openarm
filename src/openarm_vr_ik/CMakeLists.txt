# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(openarm_vr_ik NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
get_filename_component(VR_PYTHON "${PROJECT_SOURCE_DIR}/../../vr_teleop/.venv/bin/python3" ABSOLUTE)
foreach(node ik_node scripted_target)
  configure_file(node.in ${node} @ONLY)
  install(PROGRAMS ${CMAKE_CURRENT_BINARY_DIR}/${node} DESTINATION lib/${PROJECT_NAME})
endforeach()
install(DIRECTORY config launch models DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
ament_package()
