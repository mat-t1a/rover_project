# ArUco markers 23-26 of the container seen by the eye-in-hand camera of Armando (aruco_ros
# marker_publisher, as in the Robotics Lab class reference), with the
# simulation running:
#   ros2 launch rover_perception aruco.launch.py
# Output: /aruco_marker_publisher/markers (aruco_msgs/MarkerArray, poses in the optical frame of
# the camera) and /aruco_marker_publisher/result (image with the markers drawn).
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            'marker_size',
            default_value='0.028',
            description='Side of the black square of the container markers [m] '
                        '(rover_description container.urdf.xacro)',
        )
    )
    declared_arguments.append(DeclareLaunchArgument('use_sim_time', default_value='true'))

    # Initialize Arguments
    marker_size = LaunchConfiguration('marker_size')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # ArUco detector (aruco_ros)
    aruco_marker_publisher_node = Node(
        package='aruco_ros',
        executable='marker_publisher',
        name='aruco_marker_publisher',
        output='screen',
        parameters=[{
            'marker_size': marker_size,
            # poses in the camera frame: the consumers transform them with TF2 at the image stamp
            'camera_frame': 'armando_camera_optical_frame',
            'reference_frame': 'armando_camera_optical_frame',
            'image_is_rectified': True,
            'use_sim_time': use_sim_time,
        }],
        remappings=[
            ('/camera_info', '/armando/camera/camera_info'),
            ('/image', '/armando/camera/image_raw'),
        ],
    )

    nodes = [
        aruco_marker_publisher_node,
    ]

    return LaunchDescription(declared_arguments + nodes)
