from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('camera_index', default_value='0'),
        DeclareLaunchArgument('calibration_file', default_value=''),
        DeclareLaunchArgument('marker_length', default_value='0.10'),
        DeclareLaunchArgument('topic', default_value='/g05/arucos'),
    ]

    nodo = Node(
        package='g05_prii3_vision',
        executable='aruco_publisher',
        name='aruco_publisher',
        output='screen',
        parameters=[{
            'camera_index': LaunchConfiguration('camera_index'),
            'calibration_file': LaunchConfiguration('calibration_file'),
            'marker_length': LaunchConfiguration('marker_length'),
            'topic': LaunchConfiguration('topic'),
        }],
    )

    return LaunchDescription(args + [nodo])
