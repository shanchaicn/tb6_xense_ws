cmake_minimum_required(VERSION 3.5)

project(xense_gripper)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(control_msgs REQUIRED)

add_library(xense_gripper_server SHARED
  src/xense_gripper_action_server.cpp
)

target_include_directories(xense_gripper_server PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(xense_gripper_server
  rclcpp
  rclcpp_action
  rclcpp_components
  sensor_msgs
  std_srvs
  control_msgs
)

rclcpp_components_register_node(xense_gripper_server
  PLUGIN "xense_gripper::GripperActionServer"
  EXECUTABLE xense_gripper_node
)

install(
  TARGETS xense_gripper_server
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_cmake_clang_format REQUIRED)
  find_package(ament_cmake_cppcheck REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)

  set(CPP_DIRECTORIES src include)
  ament_clang_format(${CPP_DIRECTORIES})
  ament_cppcheck(${CPP_DIRECTORIES})
  ament_lint_cmake(CMakeLists.txt)
endif()

ament_package()

