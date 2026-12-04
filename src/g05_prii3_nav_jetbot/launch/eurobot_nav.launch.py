"""Sprint 4: Jetbot real en el tablero Eurobot con Nav2 (ROS 2 Humble).

Arranca el driver del Jetbot (jetbot_pro_ros2/launch/jetbot.py: motores, EKF con ruedas +
giróscopo, LIDAR, cámara y TF), el mapa del tablero, la TF map -> odom y Nav2.
Mapa y parámetros: los de eurobot_gazebo, con tolerancias y velocidad mínima ajustadas al
robot real (config/nav2_params_eurobot.yaml).

    ros2 launch g05_prii3_nav_jetbot eurobot_nav.launch.py

Antes de lanzar:
 - El giróscopo se calibra al encender la placa: encender el robot quieto. Comprobar con
   el robot parado que `ros2 topic echo /imu/data --field angular_velocity.z` da ~0;
   si no (p. ej. 0.36), apagar y encender la placa sin tocar el robot.
 - Colocar el robot en la pose inicial (por defecto el centro del tablero, mirando hacia
   el lado x = 0). La odometría del robot real empieza en (0, 0, 0) donde se lanza el
   driver, así que map -> odom es esa pose inicial, no la identidad como en Gazebo.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('g05_prii3_nav_jetbot')
    jetbot_driver = os.path.join(
        get_package_share_directory('jetbot_pro_ros2'), 'launch', 'jetbot.py')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    params_file = os.path.join(pkg, 'config', 'nav2_params_eurobot.yaml')
    map_file = os.path.join(pkg, 'maps', 'eurobot.yaml')

    return LaunchDescription([
        # Pose inicial del robot en el tablero (frame map)
        DeclareLaunchArgument('x', default_value='1.5', description='x inicial (m)'),
        DeclareLaunchArgument('y', default_value='1.0', description='y inicial (m)'),
        DeclareLaunchArgument('yaw', default_value='3.14159', description='yaw inicial (rad)'),

        # Driver del Jetbot: motores, EKF (odom -> base_footprint), LIDAR, cámara y TF
        IncludeLaunchDescription(PythonLaunchDescriptionSource(jetbot_driver)),

        # map -> odom = pose donde arranca el robot
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='map_to_odom', output='screen',
            arguments=['--x', LaunchConfiguration('x'),
                       '--y', LaunchConfiguration('y'),
                       '--yaw', LaunchConfiguration('yaw'),
                       '--frame-id', 'map', '--child-frame-id', 'odom'],
        ),

        # Mapa del tablero (/map)
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            output='screen',
            parameters=[{'yaml_filename': map_file, 'use_sim_time': False}],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_map', output='screen',
            parameters=[{'use_sim_time': False, 'autostart': True,
                         'node_names': ['map_server']}],
        ),

        # Servidores de Nav2 (planner, controller, behaviors, bt_navigator...)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
            launch_arguments={
                'use_sim_time': 'false',
                'params_file': params_file,
                'autostart': 'true',
            }.items(),
        ),
    ])
