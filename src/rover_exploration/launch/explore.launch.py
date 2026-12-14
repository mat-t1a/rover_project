# Autonomous frontier exploration of the rover with explore_lite (src/m-explore-ros2, vendor
# package), which sends its goals to the NavigateToPose action of Nav2, as in the
# Robotics Lab class reference.
# This launch starts ONLY explore_lite: SLAM and Nav2 must already run, started once by
#   ros2 launch rover_localization slam.launch.py
#   ros2 launch rover_navigation navigation.launch.py
# Exploration runs ONLY with SLAM: explore_lite searches the frontiers on the live /map of
# slam_toolbox (map / map_updates, config/explore_params.yaml), which grows while the rover moves.
# AMCL is for navigating a map that is already complete (saved with map_saver_cli).
# initial_motion.py first waits for Nav2 active, then spins the rover and drives it 0.3 m (a
# second SLAM scan from another pose); explore_lite starts when it ends.
#
# Exploration can be paused/resumed at runtime (e.g. while the arm picks a sample):
#   ros2 topic pub --once /explore/resume std_msgs/msg/Bool "{data: false}"   # true = resume
#
# Example
#   ros2 launch rover_exploration explore.launch.py
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Package path
    pkg_share = get_package_share_directory('rover_exploration')

    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'explore_params.yaml'),
            description='explore_lite parameters',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use the Gazebo /clock'))

    # Initialize Arguments
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Wait for Nav2, initial spin and drive (Nav2 behaviors)
    initial_motion_node = Node(
        package='rover_exploration',
        executable='initial_motion.py',
        name='initial_motion',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # explore_lite node
    explore_node = Node(
        package='explore_lite',
        executable='explore',
        name='explore_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {'use_sim_time': use_sim_time}],
    )

    # Start explore_lite after the initial motion
    delay_explore_after_initial_motion = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=initial_motion_node,
            on_exit=[explore_node],
        )
    )

    nodes = [
        initial_motion_node,
        delay_explore_after_initial_motion,
    ]

    return LaunchDescription(declared_arguments + nodes)
