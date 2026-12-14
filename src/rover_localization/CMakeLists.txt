cmake_minimum_required(VERSION 3.8)
project(rover_localization)

# Configuration-only package (YAML + launch files + saved maps).
find_package(ament_cmake REQUIRED)

# Install the necessary folders
install(DIRECTORY
  config
  launch
  maps
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
