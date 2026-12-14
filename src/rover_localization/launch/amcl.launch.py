# AMCL localization of the rover on a saved map, as in the Robotics Lab class reference:
# nav2_bringup localization_launch.py = map_server + amcl +
# lifecycle_manager_localization. Only localization: Nav2 is started by rover_navigation, so
# map_server and AMCL are never duplicated.
#   publishes   /map (map_server) and TF map -> odom (amcl, the only publisher)
#   requires    the simulation (rover_bringup sim.launch.py): /fra2mo/scan and TF
#               odom -> fra2mo_base_footprint from fra2mo_base_controller
# Initial pose: config/amcl_params.yaml (spawn pose = map origin of maps saved after
# slam.launch.py); otherwise RViz "2D Pose Estimate".
#
# Examples
#   ros2 launch rover_localization amcl.launch.py      # default map maps/mars_full.yaml
#   ros2 launch rover_localization amcl.launch.py map:=/path/to/my_map.yaml rviz:=true
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # nav2_bringup and rover_localization package paths
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    pkg_share = get_package_share_directory('rover_localization')

    # Map, AMCL parameters and RViz configuration file paths
    map_path = os.path.join(pkg_share, 'maps', 'mars_full.yaml')
    amcl_params_path = os.path.join(pkg_share, 'config', 'amcl_params.yaml')
    rviz_config_path = os.path.join(pkg_share, 'rviz', 'rover_localization.rviz')

    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            'map',
            default_value=map_path,
            description='Full path of the saved map (yaml)',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            'params_file',
            default_value=amcl_params_path,
            description='map_server + amcl parameters',
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use the Gazebo /clock'))
    declared_arguments.append(
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Start RViz2 with the map / particles view'))

    # Initialize Arguments
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')

    # AMCL Localization (map_server + amcl + lifecycle_manager_localization)
    amcl_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'localization_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': map_file,
            'params_file': params_file,
        }.items()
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
        amcl_launch,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
