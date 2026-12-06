cmake_minimum_required(VERSION 3.8)
project(rv_debug)

find_package(ament_cmake_auto REQUIRED)

install(PROGRAMS
  src/ballistics_node.cpp
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
)
