"""PBI 4.2 en el JetBot real: navegación guiada por odometría (un único launch).

Incluye el launch del Ej1 (g05_prii3_nav_jetbot eurobot_nav.launch.py: driver del JetBot,
mapa del tablero, TF fija map -> odom = pose inicial y Nav2) y lanza navegar_arucos
(ruta 22 -> 20 -> 21 -> 23 -> centro enviada a /navigate_to_pose).

Antes de lanzar: encender la placa con el robot quieto (el giróscopo se calibra al
arrancar) y colocar el robot en el centro del tablero mirando hacia x = 0 (hacia los ArUco
20 y 22). La odometría empieza en (0, 0, 0) al arrancar el driver.

    ros2 launch g05_prii3_nav_eurobot odometria_jetbot.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_jetbot = os.path.join(get_package_share_directory('g05_prii3_nav_jetbot'),
                              'launch', 'eurobot_nav.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='1.5', description='x inicial (m)'),
        DeclareLaunchArgument('y', default_value='1.0', description='y inicial (m)'),
        DeclareLaunchArgument('yaw', default_value='3.14159', description='yaw inicial (rad)'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav_jetbot),
            launch_arguments={'x': LaunchConfiguration('x'),
                              'y': LaunchConfiguration('y'),
                              'yaw': LaunchConfiguration('yaw')}.items()),

        # La Jetson tarda en activar Nav2; el nodo espera además al servidor de la acción
        TimerAction(period=20.0, actions=[
            Node(package='g05_prii3_nav_eurobot', executable='navegar_arucos',
                 name='navegar_arucos', output='screen'),
        ]),
    ])
