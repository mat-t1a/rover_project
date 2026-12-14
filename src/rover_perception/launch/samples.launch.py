# Coloured samples seen by one camera of the rover (rover_perception sample_detector_node), with
# the simulation running:
#   ros2 launch rover_perception samples.launch.py                  # eye-in-hand camera of Armando
#   ros2 launch rover_perception samples.launch.py camera:=fra2mo   # D435 of Fra2mo (RGB-D)
# Output: /<camera>_sample_detector/sample (vision_msgs/Detection3D, one message per sample,
# class_id = colour) and /<camera>_sample_detector/debug_image.
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Package paths
    pkg_share = get_package_share_directory('rover_perception')
    params_file = os.path.join(pkg_share, 'config', 'sample_detector.yaml')

    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            'camera',
            default_value='armando',
            choices=['armando', 'fra2mo'],
            description='armando: eye-in-hand camera (RGB); fra2mo: D435 (RGB-D)',
        )
    )
    declared_arguments.append(DeclareLaunchArgument('use_sim_time', default_value='true'))

    # Initialize Arguments
    camera = LaunchConfiguration('camera')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Sample detector of the camera (parameters: section <camera>_sample_detector)
    sample_detector_node = Node(
        package='rover_perception',
        executable='sample_detector_node',
        name=[camera, '_sample_detector'],
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[
            ('image_raw', ['/', camera, '/camera/image_raw']),
            ('camera_info', ['/', camera, '/camera/camera_info']),
            ('depth/image_raw', ['/', camera, '/camera/depth/image_raw']),
        ],
    )

    nodes = [
        sample_detector_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
