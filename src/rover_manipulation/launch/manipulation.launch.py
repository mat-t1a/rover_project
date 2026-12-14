# TCP pose goals of Armando with task priority on the running simulation.
#   terminal 1: ros2 launch rover_bringup sim.launch.py      (starts armando_controller)
#   terminal 2: ros2 launch rover_manipulation manipulation.launch.py
#   goal:       ros2 param set /arm_goal task_priority ORIENTATION_FIRST   (default POSITION_FIRST)
#               ros2 topic pub --once /arm_goal/target_pose geometry_msgs/msg/PoseStamped \
#                 "{header: {frame_id: fra2mo_base_footprint},
#                   pose: {position: {x: -0.41, y: 0.04, z: 0.20},
#                          orientation: {x: 0.5019, y: 0.8649, z: 0.0, w: 0.0}}}"
#   result:     ros2 topic echo /arm_goal/goal_reached
#
# Pipeline
#   1. arm_goal: TCP pose + priority -> approximate IK with the LMA plugin of MoveIt in the
#      planning group of the priority (orientation_vs_position of kinematics.yaml), collision-free
#   2. move_group (moveit.launch.py): collision-free joint-space planning to that configuration,
#      time parameterization (q, qd, qdd)
#   3. armando_controller (rover_bringup/sim.launch.py): FollowJointTrajectory action server,
#      joint-space feedback linearization in effort on the KDL model
# Gripper: position commands on /armando_gripper_controller/commands; gripper (gripper_node)
# attaches the sample touched while closing (contact sensor) and detaches it when opening.
# Named joint goals (SRDF group states, e.g. home): /arm_goal/named_target (std_msgs/String).
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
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

    # MoveIt move_group
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('rover_manipulation'), 'launch', 'moveit.launch.py']
            )
        ),
        launch_arguments={
            'start_rviz': start_rviz,
            'use_sim_time': use_sim_time,
        }.items()
    )

    # Robot model for MoveGroupInterface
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

    robot_description_kinematics = PathJoinSubstitution(
        [FindPackageShare('rover_manipulation'), 'config', 'kinematics.yaml']
    )

    robot_description_planning_joint_limits = PathJoinSubstitution(
        [FindPackageShare('rover_manipulation'), 'config', 'joint_limits.yaml']
    )

    arm_goal_params = PathJoinSubstitution(
        [FindPackageShare('rover_manipulation'), 'config', 'arm_goal.yaml']
    )

    # Pose goal node
    arm_goal_node = Node(
        package='rover_manipulation',
        executable='arm_goal_node',
        name='arm_goal',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning_joint_limits,
            arm_goal_params,
            {'use_sim_time': use_sim_time},
        ],
    )

    # Attach / detach of the samples from the gripper contact sensor
    gripper_node = Node(
        package='rover_manipulation',
        executable='gripper_node',
        name='gripper',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    nodes = [
        moveit,
        arm_goal_node,
        gripper_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
