cmake_minimum_required(VERSION 3.8)
project(rover_description)

# Description-only package: no compiled code. Controllers, Gazebo worlds, simulation launch
# and ros_gz_bridge configuration live in rover_bringup; the MoveIt configuration that uses
# srdf/rover.srdf.xacro lives in rover_manipulation.
find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  meshes
  models
  srdf
  urdf
  DESTINATION share/${PROJECT_NAME}
)


ament_package()
