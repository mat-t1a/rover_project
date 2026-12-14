# Gazebo Harmonic simulation of the rover (ROS 2 Humble + ros_gz + gz_ros2_control).
#
# Sequence
#   1. Gazebo Harmonic with the world mars_full (rover_bringup/worlds/mars_full.sdf)
#   2. rover_description/launch/rviz.launch.py with the simulation description
#      (urdf/rover_gazebo_samples.urdf.xacro of this package): robot_state_publisher (sim time)
#      + RViz2
#   3. spawn of the robot from /robot_description
#   4. ros_gz_bridge (clock, sensors, DetachableJoint topics of the graspable samples)
#      + detach of the graspable samples right after the spawn
#      + D435 point cloud /fra2mo/camera/points (depth_image_proc point_cloud_xyz_node, from the
#        bridged depth image and camera_info; Nav2 voxel layer and RViz)
#   5. joint_state_broadcaster and the motion controllers, in this order
#   6. armando_controller_node (joint-space feedback linearization) once the controllers are
#      active: it moves the arm to HOME and executes the FollowJointTrajectory goals (MoveIt)
#
# Examples
#   ros2 launch rover_bringup sim.launch.py
#   ros2 launch rover_bringup sim.launch.py gui:=false rviz:=false     # headless
import os
import yaml
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Package paths
    pkg_share = get_package_share_directory('rover_bringup')
    pkg_description = get_package_share_directory('rover_description')
    pkg_realsense = get_package_share_directory('realsense2_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_armando_controller = get_package_share_directory('armando_controller')

    # World and ros_gz_bridge configuration paths
    worlds_dir = os.path.join(pkg_share, 'worlds')
    world_file = os.path.join(worlds_dir, 'mars_full.sdf')
    bridge_config_file = os.path.join(pkg_share, 'config', 'bridges', 'rover_bridge.yaml')

    # Graspable samples (single source: config/graspable_samples.yaml)
    with open(os.path.join(pkg_share, 'config', 'graspable_samples.yaml')) as f:
        sample_topics = ['/armando/gripper/' + model for model in yaml.safe_load(f)['models']]

    # Robot meshes (package:// URIs) and ArUco textures (rover_description), RealSense mesh,
    # environment models and worlds (rover_bringup)
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=':'.join([os.path.dirname(pkg_description), os.path.join(pkg_description, 'models'),
                        os.path.dirname(pkg_realsense), os.path.join(pkg_share, 'models'),
                        worlds_dir])
    )

    # Declare arguments (rviz, rviz_config: declared by rover_description/launch/rviz.launch.py)
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI'))

    # Gazebo Harmonic (server only with gui:=false)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': [PythonExpression(["'' if '", LaunchConfiguration('gui'),
                                          "' == 'true' else '-s '"]), '-r -v 3 ', world_file],
            'on_exit_shutdown': 'true'
        }.items()
    )

    # Robot description, robot_state_publisher and RViz2 (rover_description)
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_description, 'launch', 'rviz.launch.py')
        ),
        launch_arguments={
            'description_package': 'rover_bringup',
            'description_file': 'urdf/rover_gazebo_samples.urdf.xacro',
            'use_sim_time': 'true',
            'use_jsp': 'false',
            'fixed_frame': 'odom',
        }.items()
    )

    # Spawn robot in Gazebo Harmonic
    spawn_entity_node = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_rover',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'rover', '-z', '0.02']
    )

    # Bridge for Gazebo Harmonic <-> ROS 2 topics
    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='rover_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config_file,
            'use_sim_time': True
        }]
    )

    # Bridge of the DetachableJoint topics of the graspable samples
    bridge_samples_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='samples_bridge',
        output='screen',
        arguments=sum([[t + '/attach@std_msgs/msg/Empty]gz.msgs.Empty',
                        t + '/detach@std_msgs/msg/Empty]gz.msgs.Empty',
                        t + '/state@std_msgs/msg/String[gz.msgs.StringMsg']
                       for t in sample_topics], []),
        parameters=[{'use_sim_time': True}]
    )

    # D435 point cloud from the depth image (32FC1, metres) and camera_info, both stamped with
    # fra2mo_camera_depth_optical_frame (the gz point cloud of the rgbd_camera is not bridged)
    fra2mo_point_cloud_node = Node(
        package='depth_image_proc',
        executable='point_cloud_xyz_node',
        name='fra2mo_point_cloud_xyz',
        output='screen',
        remappings=[
            ('image_rect', '/fra2mo/camera/depth/image_raw'),
            ('camera_info', '/fra2mo/camera/camera_info'),
            ('points', '/fra2mo/camera/points'),
        ],
        parameters=[{'use_sim_time': True}]
    )

    # Detach of the graspable samples.
    # gz-sim 8 DetachableJoint creates the joint ATTACHED as soon as the child model is found
    # (no option to start detached). Published 3 times (1 Hz) in case the first message is lost
    # while the bridge subscription is being matched.
    detach_samples_processes = [
        ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '--times', '3', '--rate', '1',
                 t + '/detach', 'std_msgs/msg/Empty', '{}'],
            output='screen'
        )
        for t in sample_topics
    ]

    # joint_state_broadcaster, then the motion controllers (one spawner, in this order).
    # The controller switch runs in the update loop of the controller manager, driven by the
    # Gazebo physics steps: with software rendering and cameras Gazebo can stall for tens of
    # seconds while the sensors render their first frames, so the Humble timeouts (switch 5 s,
    # service call 10 s) are raised.
    controllers_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', 'fra2mo_base_controller',
                   'armando_gripper_controller', 'armando_effort_controller',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120', '--switch-timeout', '120',
                   '--service-call-timeout', '130'],
        output='screen'
    )

    # Joint-space feedback linearization of Armando: FollowJointTrajectory action server, HOME
    # pose at start-up
    armando_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_armando_controller, 'launch', 'armando_controller.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # Detach of the samples and controllers after spawn_entity
    delay_after_spawn_entity = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity_node,
            on_exit=detach_samples_processes + [controllers_spawner],
        )
    )

    # armando_controller after the activation of armando_effort_controller
    delay_armando_controller_after_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=controllers_spawner,
            on_exit=[armando_controller],
        )
    )

    nodes = [
        gazebo,
        description,
        spawn_entity_node,
        bridge_node,
        bridge_samples_node,
        fra2mo_point_cloud_node,
        delay_after_spawn_entity,
        delay_armando_controller_after_spawner,
    ]

    return LaunchDescription([gz_resource_path] + declared_arguments + nodes)
