"""
PBI 3.4 - Navegación autónoma con ArUco por el laboratorio F1L3 (simulación).

Un único comando arranca:
  - Gazebo con el F1L3 y un TurtleBot3 waffle_pi (con cámara).
  - El ArUco elegido colocado en la puerta del laboratorio.
  - Nav2 + RViz.
  - El nodo autonomous_navigation.

Uso (un ArUco distinto = un destino distinto):
  ros2 launch g05_prii3_nav_turtlebot navegacion_autonoma.launch.py aruco_id:=5
  ros2 launch g05_prii3_nav_turtlebot navegacion_autonoma.launch.py aruco_id:=6
  ros2 launch g05_prii3_nav_turtlebot navegacion_autonoma.launch.py aruco_id:=17
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'g05_prii3_nav_turtlebot'
# Posición del ArUco de la puerta (la del aruco_5 en el mundo original)
ARUCO_PUERTA = ('1.21', '-3.26', '0.1', '-1.5708')


def colocar_aruco(context):
    aruco_id = LaunchConfiguration('aruco_id').perform(context)
    sdf = os.path.join(get_package_share_directory(PKG), 'models',
                       f'aruco_{aruco_id}', 'model.sdf')
    if not os.path.isfile(sdf):
        raise RuntimeError(f'No existe el modelo aruco_{aruco_id}. '
                           'Usa aruco_id:=5, 6 o 17.')
    x, y, z, yaw = ARUCO_PUERTA
    return [Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', 'default', '-name', 'aruco_puerta',
                   '-file', sdf, '-x', x, '-y', y, '-z', z, '-Y', yaw])]


def generate_launch_description():
    # Este PBI necesita cámara: se fuerza el modelo waffle_pi
    os.environ['TURTLEBOT3_MODEL'] = 'waffle_pi'

    pkg = get_package_share_directory(PKG)
    pkg_nav = get_package_share_directory('turtlebot3_navigation2')
    mapa = os.path.join(pkg, 'maps', 'mapa_f1l3_gazebo.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('aruco_id', default_value='5',
                              description='ArUco en la puerta: 5, 6 o 17'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg, 'launch', 'simulacion_f1l3.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items()),

        TimerAction(period=5.0, actions=[OpaqueFunction(function=colocar_aruco)]),

        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_nav, 'launch', 'navigation2.launch.py')),
                launch_arguments={'use_sim_time': 'true',
                                  'map': mapa}.items()),
        ]),

        TimerAction(period=12.0, actions=[
            Node(
                package=PKG,
                executable='autonomous_navigation',
                name='autonomous_navigation',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'inicio': [-2.0, -5.6, 0.0],
                    'puerta': [1.21, -4.8, math.pi / 2],
                    'ids': [5, 6, 17],
                    'destinos_x': [-2.0, -2.5, 1.5],
                    'destinos_y': [1.5, 4.35, 7.5],
                    'destinos_yaw': [math.pi / 2, math.pi, 0.0],
                }],
            ),
        ]),
    ])
