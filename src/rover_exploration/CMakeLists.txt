cmake_minimum_required(VERSION 3.8)
project(rover_exploration)

find_package(ament_cmake REQUIRED)

# Initial motion before explore_lite
install(PROGRAMS
  src/initial_motion.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install the necessary folders
install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)


ament_package()
