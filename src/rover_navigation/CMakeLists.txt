cmake_minimum_required(VERSION 3.8)
project(rover_navigation)

# Configuration-only package (YAML + launch files).
find_package(ament_cmake REQUIRED)

# Install the necessary folders
install(DIRECTORY
  config
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
