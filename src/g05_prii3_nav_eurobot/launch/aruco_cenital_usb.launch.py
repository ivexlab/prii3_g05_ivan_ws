"""PBI 4.1: ArUcos de la cámara cenital conectada por USB al portátil (un único launch).

aruco_cenital lee la cámara USB, detecta los ArUco DICT_4X4_100 y publica uno por topic:
/overhead_camera/aruco_<ID> (std_msgs/String, JSON con id, x, y, yaw, u, v). Si un ArUco deja
de verse 1 s, su topic desaparece. Imagen de depuración: /overhead_camera/aruco_debug.

    ros2 launch g05_prii3_nav_eurobot aruco_cenital_usb.launch.py camera_index:=0

Comprobar (otra terminal, mismo ROS_DOMAIN_ID):
    ros2 topic list | grep overhead_camera
    ros2 topic echo /overhead_camera/aruco_20

IMPORTANTE: en el I3L7 la torre ya publica /overhead_camera/* en ROS_DOMAIN_ID=28. Si la torre
está en marcha, usar otro dominio (p. ej. export ROS_DOMAIN_ID=5) para no mezclarse.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('camera_index', default_value='0',
                              description='Cámara USB (/dev/videoN)'),
        DeclareLaunchArgument('robot_height', default_value='0.19',
                              description='Altura del ArUco de los robots (m)'),
        Node(package='g05_prii3_nav_eurobot', executable='aruco_cenital',
             name='aruco_cenital', output='screen',
             parameters=[{'source': 'usb',
                          'camera_index': arg('camera_index'),
                          'robot_height': arg('robot_height')}]),
    ])
