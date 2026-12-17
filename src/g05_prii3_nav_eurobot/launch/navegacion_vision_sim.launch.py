"""PBI 4.3 en simulación: navegación con Nav2 guiada por la cámara cenital (un único launch).

  - Mundo Eurobot con el ArUco del grupo (52) sobre el robot.
  - aruco_cenital: un topic por ArUco (/overhead_camera/aruco_<ID>), mismo formato que
    la cámara del laboratorio I3L7.
  - Nav2 de eurobot_gazebo con localization:=false: la TF map -> odom no es fija,
    la publica localizacion_camara a partir de la pose del ArUco del robot.
  - navegar_arucos_vision: ruta 22 -> 20 -> 21 -> 23 -> centro con las posiciones de
    los ArUco que da la cámara.

    ros2 launch g05_prii3_nav_eurobot navegacion_vision_sim.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    aruco = LaunchConfiguration('aruco')
    eurobot = get_package_share_directory('eurobot_gazebo')
    sim = {'use_sim_time': True}

    return LaunchDescription([
        # Solo se comunica con este ordenador: en la WiFi del laboratorio, otras simulaciones
        # en el mismo ROS_DOMAIN_ID mezclaban su /clock, /tf y la imagen de la cámara con la
        # nuestra (Nav2 rechazaba los objetivos y la cámara dejaba de llegar a ratos).
        # Las terminales de este mismo ordenador siguen viendo los topics.
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        DeclareLaunchArgument('aruco', default_value='52',
                              description='ArUco del robot (grupo 05: 52)'),
        DeclareLaunchArgument('rviz', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(eurobot, 'launch', 'eurobot_world.launch.py')),
            launch_arguments={'aruco': aruco}.items()),

        Node(package='g05_prii3_nav_eurobot', executable='aruco_cenital',
             name='aruco_cenital', output='screen',
             parameters=[{'source': 'topic',
                          'image_topic': '/overhead_camera/image_raw'}]),

        Node(package='g05_prii3_nav_eurobot', executable='localizacion_camara',
             name='localizacion_camara', output='screen',
             parameters=[sim, {'robot_id': aruco}]),

        # Nav2 cuando Gazebo ya está en marcha
        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(eurobot, 'launch', 'navigation.launch.py')),
                launch_arguments={'localization': 'false',
                                  'rviz': LaunchConfiguration('rviz')}.items()),
        ]),

        TimerAction(period=20.0, actions=[
            Node(package='g05_prii3_nav_eurobot', executable='navegar_arucos_vision',
                 name='navegar_arucos', output='screen', parameters=[sim]),
        ]),
    ])
