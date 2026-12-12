cmake_minimum_required(VERSION 3.22)
project(openarm_face NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/openarm_face_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(FILES udev/99-openarm-face.rules DESTINATION share/${PROJECT_NAME}/udev)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(face_driver test/test_driver.py)
endif()

ament_package()
