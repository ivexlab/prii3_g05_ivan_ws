"""PBI 4.2 en simulación: navegación guiada por odometría (un único launch).

Mundo Eurobot (robot en el centro, mirando a x = 0) + Nav2 del tablero sin AMCL
(eurobot_gazebo navigation.launch.py: mapa, TF fija map -> odom, RViz) + navegar_arucos
(ruta 22 -> 20 -> 21 -> 23 -> centro enviada a /navigate_to_pose).

    ros2 launch g05_prii3_nav_eurobot odometria_sim.launch.py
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
    eurobot = os.path.join(get_package_share_directory('eurobot_gazebo'), 'launch')

    return LaunchDescription([
        # Solo se comunica con este ordenador: en la WiFi del laboratorio, otras simulaciones
        # en el mismo ROS_DOMAIN_ID mezclaban su /clock, /tf y la imagen de la cámara con la
        # nuestra (Nav2 rechazaba los objetivos y la cámara dejaba de llegar a ratos).
        # Las terminales de este mismo ordenador siguen viendo los topics.
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        DeclareLaunchArgument('aruco', default_value='52'),
        DeclareLaunchArgument('rviz', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(eurobot, 'eurobot_world.launch.py')),
            launch_arguments={'aruco': LaunchConfiguration('aruco')}.items()),

        # Nav2 cuando Gazebo ya está en marcha
        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(eurobot, 'navigation.launch.py')),
                launch_arguments={'rviz': LaunchConfiguration('rviz')}.items()),
        ]),

        # Ruta cuando Nav2 está activo (el nodo espera además al servidor de la acción)
        TimerAction(period=20.0, actions=[
            Node(package='g05_prii3_nav_eurobot', executable='navegar_arucos',
                 name='navegar_arucos', output='screen',
                 parameters=[{'use_sim_time': True}]),
        ]),
    ])
