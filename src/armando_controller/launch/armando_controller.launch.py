# Effort control of Armando (armando_controller_node): FollowJointTrajectory action server and
# joint-space feedback linearization on the KDL model of armando_kdl.
# Included by rover_bringup/launch/sim.launch.py once armando_effort_controller
# (JointGroupEffortController) is active; standalone, on a running simulation:
#   ros2 launch armando_controller armando_controller.launch.py
# Trajectories: action /armando_controller/follow_joint_trajectory (MoveIt: rover_manipulation).
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Package path
    pkg_share = get_package_share_directory('armando_controller')

    # Parameters file path
    params_file = os.path.join(pkg_share, 'config', 'armando_controller.yaml')

    # Declare arguments
    # Not 'params_file': included launch files share the launch configurations, and the
    # 'params_file' of Nav2 / explore_lite (rover_navigation, rover_exploration, launched with the
    # simulation) would replace this file (arm held at the default home 0, 0, 0, 0).
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            'controller_params_file',
            default_value=params_file,
            description='Parameters of armando_controller_node (gains, home, goal tolerances)',
        )
    )
    declared_arguments.append(DeclareLaunchArgument('use_sim_time', default_value='true'))

    # Initialize Arguments
    params_file = LaunchConfiguration('controller_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Armando controller node
    armando_controller_node = Node(
        package='armando_controller',
        executable='armando_controller_node',
        name='armando_controller',
        output='screen',
        parameters=[
            params_file,
            {'use_sim_time': use_sim_time}
        ]
    )

    nodes = [
        armando_controller_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
