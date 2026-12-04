"""Nav2 en el tablero Eurobot: mapa + navegación + RViz (sin AMCL). Versión ROS 2 Jazzy.

Lanzar con el mundo abierto (eurobot_world.launch.py):

    ros2 launch eurobot_gazebo navigation.launch.py
    ros2 launch eurobot_gazebo navigation.launch.py rviz:=false

Después se envían objetivos a la acción /navigate_to_pose (nav2_msgs/action/NavigateToPose),
con "Nav2 Goal" en RViz o desde un nodo, en el frame 'map' = coordenadas del reglamento
Eurobot (tablero de 0-3 x 0-2 m). No hace falta fijar la pose inicial.

Por qué no turtlebot3_navigation2: su configuración localiza con AMCL y el lidar, pero el
haz del lidar (~13 cm) pasa por encima de la valla (7 cm). Sin nada que ver, AMCL se pierde
en pocos movimientos. Aquí la TF map -> odom es fija (identidad): en Gazebo la odometría da
la pose en el frame del mundo, que coincide con 'map'. En un robot real la odometría deriva
y haría falta un localizador (p. ej., con la cámara cenital) que publique map -> odom.

Cambio respecto a Humble: en vez de incluir navigation_launch.py de nav2_bringup (en Jazzy
también arranca collision_monitor y docking_server, que necesitan configuración propia), se
lanzan aquí solo los servidores que usa NavigateToPose: planner, controller, behaviors y
bt_navigator. El controlador publica /cmd_vel directamente (sin velocity_smoother).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV2_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']


def generate_launch_description():
    pkg = get_package_share_directory('eurobot_gazebo')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    common_params = [params_file, {'use_sim_time': use_sim_time}]

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'eurobot.yaml'),
                              description='Mapa del tablero'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'nav2_params.yaml'),
                              description='Parámetros de Nav2'),
        DeclareLaunchArgument('localization', default_value='true',
                              description='Publicar map->odom fija. Ponlo a false si otro '
                                          'nodo publica map->odom'),
        DeclareLaunchArgument('rviz', default_value='true'),

        # Mapa del tablero (/map)
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            output='screen',
            parameters=[{'yaml_filename': LaunchConfiguration('map'),
                         'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_map', output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                         'node_names': ['map_server']}],
        ),

        # map -> odom fija (en vez de AMCL)
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='map_to_odom', output='screen',
            arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('localization')),
        ),

        # Servidores de Nav2
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=common_params),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=common_params),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=common_params),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=common_params),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                         'node_names': NAV2_NODES}],
        ),

        Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', os.path.join(nav2_bringup, 'rviz', 'nav2_default_view.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
