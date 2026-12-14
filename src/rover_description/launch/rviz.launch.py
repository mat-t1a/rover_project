# Static visualisation of the rover in RViz2:
# xacro -> robot_description -> robot_state_publisher + joint_state_publisher_gui + RViz2.
#   ros2 launch rover_description rviz.launch.py                  # joint sliders
# There is no odometry here: the fixed frame is the root of the robot (fra2mo_base_footprint).
#
# rover_bringup/launch/sim.launch.py includes this file for the Gazebo simulation, with its own
# description (description_package/description_file: this robot + the simulation plugins),
# use_sim_time:=true, use_jsp:=false (joint states from ros2_control) and fixed_frame:=odom.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            'description_package',
            default_value='rover_description',
            description='Package with the robot URDF/xacro file',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'description_file',
            default_value='urdf/robot.urdf.xacro',
            description='URDF/xacro file, relative to description_package',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the simulation clock (/clock)',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'use_jsp',
            default_value='true',
            description='joint_state_publisher_gui as source of /joint_states (false: the '
                        'joint states come from another node, e.g. ros2_control)',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'))
    declared_arguments.append(
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution(
                [FindPackageShare('rover_description'), 'config', 'rviz', 'rover.rviz']),
            description='RViz2 configuration file',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'fixed_frame',
            default_value='fra2mo_base_footprint',
            description='RViz2 fixed frame',
        )
    )

    # Initialize Arguments
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Robot description from xacro
    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([
            FindPackageShare(LaunchConfiguration('description_package')),
            LaunchConfiguration('description_file')])]),
        value_type=str
    )

    # Robot State Publisher node
    # (gz_ros2_control reads robot_description from the node named robot_state_publisher)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time
        }]
    )

    # Joint State Publisher GUI node: movable joints need a /joint_states source, otherwise
    # robot_state_publisher cannot publish their TF and the robot is shown incomplete
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_jsp'))
    )

    # RViz2 node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config'),
                   '-f', LaunchConfiguration('fixed_frame')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    nodes = [
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
