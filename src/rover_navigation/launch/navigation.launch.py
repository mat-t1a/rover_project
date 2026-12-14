# Nav2 of the rover, as in the Robotics Lab class reference.
# Only navigation: the map and the map -> odom TF come from rover_localization, started before
# and separately, so map_server / AMCL / slam_toolbox are never duplicated:
#   SLAM (live map)          ros2 launch rover_localization slam.launch.py
#   AMCL (saved map)         ros2 launch rover_localization amcl.launch.py
# Nav2 does not depend on which one is running (both publish /map and map -> odom).
#
# Nodes
#   nav2_bringup navigation_launch.py   controller_server, smoother_server, planner_server,
#                                       behavior_server, bt_navigator, waypoint_follower,
#                                       velocity_smoother + lifecycle_manager_navigation
#   collision_monitor (nav2_collision_monitor) + lifecycle_manager_collision_monitor
# Velocity chain (one publisher on the base command topic):
#   controller_server -> cmd_vel_nav -> velocity_smoother -> /cmd_vel -> collision_monitor
#   -> /fra2mo/cmd_vel (fra2mo_base_controller)
# Interface: action /navigate_to_pose (nav2_msgs/action/NavigateToPose), also used by
# explore_lite (rover_exploration).
#
# Examples
#   ros2 launch rover_navigation navigation.launch.py
#   ros2 launch rover_navigation navigation.launch.py rviz:=true
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # nav2_bringup and rover_navigation package paths
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    pkg_share = get_package_share_directory('rover_navigation')

    # Nav2 parameters and RViz configuration file paths
    nav2_params_path = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    rviz_config_path = os.path.join(pkg_share, 'rviz', 'rover_navigation.rviz')

    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            'params_file',
            default_value=nav2_params_path,
            description='Nav2 parameters (navigation servers + collision_monitor)',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use the Gazebo /clock'))
    declared_arguments.append(
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Activate the Nav2 lifecycle nodes at start-up'))
    declared_arguments.append(
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Start RViz2 with the Nav2 view (map, costmaps, '
                                          'plans, goal tool)'))

    # Initialize Arguments
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    rviz = LaunchConfiguration('rviz')

    # Navigation servers (nav2_bringup)
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': params_file,
        }.items()
    )

    # Collision monitor: /cmd_vel (velocity_smoother) -> /fra2mo/cmd_vel
    collision_monitor_node = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    # Lifecycle manager of the collision monitor (navigation_launch.py manages only its nodes)
    lifecycle_manager_collision_monitor_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_collision_monitor',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time},
                    {'autostart': autostart},
                    {'node_names': ['collision_monitor']}],
    )

    # RViz2 node (fixed frame map)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_navigation',
        output='screen',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    nodes = [
        navigation_launch,
        collision_monitor_node,
        lifecycle_manager_collision_monitor_node,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
