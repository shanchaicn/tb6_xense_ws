cmake_minimum_required(VERSION 3.5)
project(xense_gripper_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(srv_files
  "srv/EnableMode.srv"
  "srv/SetLedColor.srv"
  "srv/SetSpeed.srv"
  "srv/SetControlParam.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${srv_files}
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()

