# Whole project in one launch: sample mission of the rover on Mars.
#   ros2 launch rover_mission mission.launch.py
#   ros2 launch rover_mission mission.launch.py localization:=amcl   # saved map of mars_full
#   ros2 launch rover_mission mission.launch.py localization:=amcl map:=/path/my_map.yaml \
#     mission_params_file:=/path/my_mission.yaml     # its patrol.waypoints for that map
#   1. rover_bringup sim.launch.py: Gazebo (world mars_full), robot, controllers, RViz (mission
#      view), armando_controller (HOME at start-up)
#   2. localization:=slam: rover_localization slam.launch.py, slam_toolbox (live map,
#      map -> odom); localization:=amcl: rover_localization amcl.launch.py, map_server (map) +
#      AMCL (map -> odom, initial pose = spawn pose = origin of the map)
#   3. rover_navigation navigation.launch.py: Nav2 + collision_monitor
#   4. only with slam: rover_exploration explore.launch.py, readiness check, initial spin and
#      drive, explore_lite (with amcl the exploration is the patrol of fra2mo_mission)
#   5. rover_perception samples.launch.py (one per camera) and aruco.launch.py
#   6. rover_manipulation manipulation.launch.py: move_group, arm_goal, gripper (attach/detach)
#   7. rover_mission: sample_registry, armando_pick_place (action server), fra2mo_mission
#      (Behavior Tree), parameters in config/mission.yaml
# Every package keeps its own launch files. The included launch files share the launch
# configurations: the parameters files of AMCL, Nav2 and explore_lite are given explicitly
# (mission_params_file: not params_file, set by these includes), RViz only
# from sim.launch.py, each sample detector in its own scoped group (sim.launch.py is not scoped:
# its delayed event handlers read its launch configurations after the include).
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def include(package, launch_file, arguments=None, condition=None):
    """IncludeLaunchDescription of a launch file of a package."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), 'launch', launch_file)),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def generate_launch_description():
    # Package paths
    pkg_share = get_package_share_directory('rover_mission')
    pkg_navigation = get_package_share_directory('rover_navigation')
    pkg_exploration = get_package_share_directory('rover_exploration')
    pkg_localization = get_package_share_directory('rover_localization')

    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument('localization', default_value='slam', choices=['slam', 'amcl'],
                              description='slam: live map + explore_lite; amcl: saved map + '
                                          'patrol of its waypoints'))
    declared_arguments.append(
        DeclareLaunchArgument('map',
                              default_value=os.path.join(pkg_localization, 'maps',
                                                         'mars_full.yaml'),
                              description='Saved map (yaml) of localization:=amcl'))
    declared_arguments.append(
        DeclareLaunchArgument('mission_params_file',
                              default_value=os.path.join(pkg_share, 'config', 'mission.yaml'),
                              description='Mission parameters (patrol.waypoints of the map)'))

    # Initialize Arguments
    localization_mode = LaunchConfiguration('localization')
    mission_params = LaunchConfiguration('mission_params_file')

    # 1-6: simulation, localization, navigation, exploration, perception, manipulation
    simulation = include('rover_bringup', 'sim.launch.py', {
        'rviz_config': os.path.join(pkg_share, 'rviz', 'mission.rviz'),
    })
    slam = include('rover_localization', 'slam.launch.py', {'rviz': 'false'},
                   LaunchConfigurationEquals('localization', 'slam'))
    amcl = include('rover_localization', 'amcl.launch.py',
                   {'map': LaunchConfiguration('map'),
                    'params_file': os.path.join(pkg_localization, 'config', 'amcl_params.yaml'),
                    'rviz': 'false'},
                   LaunchConfigurationEquals('localization', 'amcl'))
    navigation = include('rover_navigation', 'navigation.launch.py', {
        'params_file': os.path.join(pkg_navigation, 'config', 'nav2_params.yaml'),
        'rviz': 'false',
    })
    exploration = include('rover_exploration', 'explore.launch.py', {
        'params_file': os.path.join(pkg_exploration, 'config', 'explore_params.yaml'),
    }, LaunchConfigurationEquals('localization', 'slam'))
    sample_detectors = [
        GroupAction([include('rover_perception', 'samples.launch.py', {'camera': camera})])
        for camera in ('armando', 'fra2mo')
    ]
    aruco = include('rover_perception', 'aruco.launch.py')
    manipulation = include('rover_manipulation', 'manipulation.launch.py')

    # SRDF for the HOME of Armando (ArmAtHome)
    robot_description_semantic = {'robot_description_semantic': ParameterValue(Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([FindPackageShare('rover_description'), 'srdf', 'rover.srdf.xacro']),
    ]), value_type=str)}

    # 7: mission
    sample_registry_node = Node(
        package='rover_mission',
        executable='sample_registry_node',
        name='sample_registry',
        output='screen',
        parameters=[mission_params, {'use_sim_time': True}],
    )
    armando_pick_place_node = Node(
        package='rover_mission',
        executable='armando_pick_place_server',
        name='armando_pick_place',
        output='screen',
        parameters=[robot_description_semantic, mission_params,
                    {'use_sim_time': True}],
    )
    fra2mo_mission_node = Node(
        package='rover_mission',
        executable='fra2mo_mission_node',
        name='fra2mo_mission',
        output='screen',
        parameters=[mission_params, {'localization': localization_mode, 'use_sim_time': True}],
    )

    nodes = [
        simulation,
        slam,
        amcl,
        navigation,
        exploration,
        *sample_detectors,
        aruco,
        manipulation,
        sample_registry_node,
        armando_pick_place_node,
        fra2mo_mission_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
