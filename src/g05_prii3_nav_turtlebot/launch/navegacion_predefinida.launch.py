"""
PBI 3.3 - Navegación predefinida por el laboratorio F1L3 (simulación).

Un único comando arranca Gazebo con el F1L3, Nav2 + RViz y el nodo
predefined_navigation, que lleva al robot del pasillo al laboratorio.

Uso:
  ros2 launch g05_prii3_nav_turtlebot navegacion_predefinida.launch.py
  ros2 launch g05_prii3_nav_turtlebot navegacion_predefinida.launch.py gui:=false
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'g05_prii3_nav_turtlebot'


def generate_launch_description():
    os.environ.setdefault('TURTLEBOT3_MODEL', 'burger')

    pkg = get_package_share_directory(PKG)
    pkg_nav = get_package_share_directory('turtlebot3_navigation2')
    mapa = os.path.join(pkg, 'maps', 'mapa_f1l3_gazebo.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg, 'launch', 'simulacion_f1l3.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items()),

        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_nav, 'launch', 'navigation2.launch.py')),
                launch_arguments={'use_sim_time': 'true',
                                  'map': mapa}.items()),
        ]),

        # Arranca un poco después para que RViz ya esté abierto
        TimerAction(period=12.0, actions=[
            Node(
                package=PKG,
                executable='predefined_navigation',
                name='predefined_navigation',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'inicio_x': -2.0, 'inicio_y': -5.6, 'inicio_yaw': 0.0,
                    'destino_x': -2.0, 'destino_y': 1.5,
                    'destino_yaw': math.pi / 2,
                }],
            ),
        ]),
    ])
