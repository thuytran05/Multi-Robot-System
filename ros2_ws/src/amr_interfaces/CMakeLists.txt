cmake_minimum_required(VERSION 3.12)
project(amr_interfaces)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotTelemetry.msg"
  "msg/TaskInfo.msg"
  "msg/TrafficState.msg"
  "srv/FleetControl.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
