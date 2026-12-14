cmake_minimum_required(VERSION 3.8)
project(rover_manipulation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# TCP pose goal + task priority -> MoveIt approximate IK (LMA plugin of the group of the
# priority) -> collision-free planning -> execution
add_executable(arm_goal_node src/arm_goal_node.cpp)
target_compile_features(arm_goal_node PUBLIC cxx_std_17)
ament_target_dependencies(arm_goal_node
  rclcpp
  Eigen3
  geometry_msgs
  moveit_core
  moveit_msgs
  moveit_ros_planning
  moveit_ros_planning_interface
  shape_msgs
  std_msgs
  tf2
  tf2_eigen
  tf2_geometry_msgs
  tf2_ros
)

# gripper_node: attach/detach of the samples from the gripper contact sensor
add_executable(gripper_node src/gripper_node.cpp)
target_compile_features(gripper_node PUBLIC cxx_std_17)
ament_target_dependencies(gripper_node
  rclcpp
  ros_gz_interfaces
  std_msgs
)

install(TARGETS arm_goal_node gripper_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME})

ament_package()
