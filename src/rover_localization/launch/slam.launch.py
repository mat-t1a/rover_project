# Online SLAM of the rover with slam_toolbox (sync_slam_toolbox_node, as in the
# Robotics Lab class reference). Only mapping and localization: no Nav2
# and no velocity command here.
#   publishes   /map (nav_msgs/OccupancyGrid) and TF map -> odom (the only publisher)
#   requires    the simulation (rover_bringup sim.launch.py): /fra2mo/scan and TF
#               odom -> fra2mo_base_footprint from fra2mo_base_controller
#
# Drive the rover by hand while mapping (in another terminal; do not run it while Nav2 drives):
#   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/fra2mo/cmd_vel
# Avoid more than about one full turn in place without moving forward: rotations in place are not
# mapped (slam_toolbox needs a translation) and the angular odometry drifts about 5 %.
# Save the map (nav2_map_server):
#   ros2 run nav2_map_server map_saver_cli -f <path>/<map_name> --free 0.196 \
#     --ros-args -p use_sim_time:=true
# --free 0.196: map_saver_cli writes unknown cells as 205, which map_server (Humble) reads back as
# FREE with the default free_thresh 0.25; with 0.196 they stay unknown (frontiers for AMCL mode).
#
# Examples
#   ros2 launch rover_localization slam.launch.py
#   ros2 launch rover_localization slam.launch.py rviz:=true
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Package path
    pkg_share = get_package_share_directory('rover_localization')

    # slam_toolbox parameters and RViz configuration file paths
    slam_params_path = os.path.join(pkg_share, 'config', 'slam_toolbox_params.yaml')
    rviz_config_path = os.path.join(pkg_share, 'rviz', 'rover_localization.rviz')

    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=slam_params_path,
            description='slam_toolbox parameters',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use the Gazebo /clock'))
    declared_arguments.append(
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Start RViz2 with the map / scan view'))

    # Initialize Arguments
    slam_params_file = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')

    # SLAM Toolbox node
    slam_node = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params_file, {'use_sim_time': use_sim_time}],
    )

    # RViz2 node (fixed frame map)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_localization',
        output='screen',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    nodes = [
        slam_node,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
