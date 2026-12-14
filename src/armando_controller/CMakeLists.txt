cmake_minimum_required(VERSION 3.8)
project(armando_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(armando_kdl REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# Joint-space feedback linearization and joint reference trajectory, on the KDL model of
# armando_kdl (no ROS dependency)
add_library(${PROJECT_NAME}_lib SHARED
  src/joint_trajectory.cpp
  src/kdl_control.cpp
)
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(${PROJECT_NAME}_lib PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME}_lib PUBLIC Eigen3::Eigen armando_kdl::armando_kdl)

# ROS 2 node: FollowJointTrajectory action server + torque commands
add_executable(armando_controller_node src/armando_controller_node.cpp)
target_link_libraries(armando_controller_node ${PROJECT_NAME}_lib)
ament_target_dependencies(armando_controller_node
  rclcpp
  rclcpp_action
  control_msgs
  sensor_msgs
  std_msgs
  trajectory_msgs
)

install(TARGETS ${PROJECT_NAME}_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS armando_controller_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
