"""
PBI 3.2 - Navegación guiada desde RViz por el laboratorio F1L3 (simulación).

Un único comando arranca:
  - Gazebo con el mundo F1L3 y el TurtleBot3.
  - Nav2 (map_server + AMCL + planificador + controlador) con el mapa F1L3.
  - RViz con la configuración de navegación de TurtleBot3.
  - Nodo initial_pose: fija la pose inicial automáticamente.

Uso:
  ros2 launch g05_prii3_nav_turtlebot navegacion_guiada.launch.py
  ros2 launch g05_prii3_nav_turtlebot navegacion_guiada.launch.py gui:=false

Después, en RViz: botón "2D Goal Pose" y clic + arrastrar en el destino.
"""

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
    default_map = os.path.join(pkg, 'maps', 'mapa_f1l3_gazebo.yaml')

    gui = LaunchConfiguration('gui')
    mapa = LaunchConfiguration('map')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('map', default_value=default_map),

        # 1) Simulación
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg, 'launch', 'simulacion_f1l3.launch.py')),
            launch_arguments={'gui': gui}.items()),

        # 2) Nav2 + RViz (espera a que Gazebo y el robot estén listos)
        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_nav, 'launch', 'navigation2.launch.py')),
                launch_arguments={'use_sim_time': 'true',
                                  'map': mapa}.items()),
        ]),

        # 3) Pose inicial automática (punto de salida del robot)
        Node(
            package=PKG,
            executable='initial_pose',
            name='initial_pose',
            output='screen',
            parameters=[{'use_sim_time': True,
                         'x': -2.0, 'y': -5.6, 'yaw': 0.0}],
        ),
    ])
