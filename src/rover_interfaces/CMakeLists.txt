cmake_minimum_required(VERSION 3.8)
project(rover_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)

# Fra2mo <-> Armando (action, mutual exclusion services), sample registry (message, service)
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PickPlaceSample.action"
  "msg/Sample.msg"
  "srv/ArmAtHome.srv"
  "srv/BaseStopped.srv"
  "srv/SetSampleStatus.srv"
  DEPENDENCIES geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
