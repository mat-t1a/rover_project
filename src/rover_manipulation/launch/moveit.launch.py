# MoveIt 2 move_group of the rover (planning groups armando_arm_position_first and
# armando_arm_orientation_first, the same arm chain), with collision avoidance between
# Armando, the rest of the rover (fra2mo, tow hitch, container) and the planning scene objects.
# Trajectories are executed through the FollowJointTrajectory action of armando_controller.
#   ros2 launch rover_manipulation moveit.launch.py   (usually included by manipulation.launch.py)
#
# Robot model: rover_description/urdf/robot.urdf.xacro (same kinematics as the simulation) and
# rover_description/srdf/rover.srdf.xacro.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            'start_rviz',
            default_value='false',
            description='Start RViz2 with the MotionPlanning plugin',
        )
    )
    declared_arguments.append(DeclareLaunchArgument('use_sim_time', default_value='true'))

    # Initialize Arguments
    start_rviz = LaunchConfiguration('start_rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution(
                [FindPackageShare('rover_description'), 'urdf', 'robot.urdf.xacro']
            ),
        ]
    )
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    # Get SRDF via xacro
    robot_description_semantic_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution(
                [FindPackageShare('rover_description'), 'srdf', 'rover.srdf.xacro']
            ),
        ]
    )
    robot_description_semantic = {
        'robot_description_semantic': ParameterValue(
            robot_description_semantic_content, value_type=str)
    }

    # Get planning parameters
    robot_description_kinematics = PathJoinSubstitution(
        [FindPackageShare('rover_manipulation'), 'config', 'kinematics.yaml']
    )

    robot_description_planning_joint_limits = PathJoinSubstitution(
        [FindPackageShare('rover_manipulation'), 'config', 'joint_limits.yaml']
    )

    planning_pipelines_config = PathJoinSubstitution(
        [FindPackageShare('rover_manipulation'), 'config', 'planning_pipelines_config.yaml']
    )

    ompl_planning_config = PathJoinSubstitution(
        [FindPackageShare('rover_manipulation'), 'config', 'ompl_planning.yaml']
    )

    moveit_controllers = PathJoinSubstitution(
        [FindPackageShare('rover_manipulation'), 'config', 'moveit_controllers.yaml']
    )

    # The goal margin is larger than goal.time_tolerance of armando_controller: the controller
    # reports the result (success or GOAL_TOLERANCE_VIOLATED) before MoveIt times out
    trajectory_execution = {
        'moveit_manage_controllers': False,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 2.0,
        'trajectory_execution.allowed_start_tolerance': 0.01,
    }

    planning_scene_monitor_parameters = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning_joint_limits,
            planning_pipelines_config,
            ompl_planning_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
            {'use_sim_time': use_sim_time},
        ],
    )

    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare('rover_manipulation'), 'rviz', 'moveit.rviz']
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_moveit',
        output='log',
        arguments=['-d', rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_planning_joint_limits,
            robot_description_kinematics,
            planning_pipelines_config,
            ompl_planning_config,
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(start_rviz),
    )

    nodes = [
        move_group_node,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
