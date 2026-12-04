"""Sprint 4: Jetbot real en el tablero Eurobot con Nav2 (ROS 2 Humble).

Arranca el driver del Jetbot, el EKF, el mapa del tablero, la TF map -> odom y Nav2.
Mapa y parámetros: los de eurobot_gazebo (navigation.launch.py del profesor).

    ros2 launch g05_prii3_nav_jetbot eurobot_nav.launch.py

Colocar antes el robot en la pose inicial (por defecto el centro del tablero, mirando
hacia el lado x = 0). La odometría del robot real empieza en (0, 0, 0) donde se lanza el
driver, así que map -> odom es esa pose inicial, no la identidad como en Gazebo.

Por qué no se incluye jetbot_pro_ros2/launch/jetbot.py: su EKF fusiona el giróscopo de la
IMU, y con el robot parado el giróscopo marca un giro continuo (deriva de ~20 grados/s en
el yaw de /odom). Aquí se lanzan los mismos nodos, pero el EKF usa solo la odometría de las
ruedas. Tampoco se lanzan el LIDAR ni la cámara: Nav2 no los usa en este ejercicio.
El driver compartido (~/ros2_ws) no se modifica.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def robot_calibration():
    """Misma calibración que jetbot.py: config/robots/$JETBOT_ROBOT.yaml o default.yaml."""
    robots = os.path.join(get_package_share_directory('jetbot_pro_ros2'), 'config', 'robots')
    path = os.path.join(robots, f"{os.environ.get('JETBOT_ROBOT') or 'default'}.yaml")
    if not os.path.isfile(path):
        path = os.path.join(robots, 'default.yaml')
    print(f'[eurobot_nav] Calibración: {path}')
    return path


def generate_launch_description():
    pkg = get_package_share_directory('g05_prii3_nav_jetbot')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    params_file = os.path.join(pkg, 'config', 'nav2_params_eurobot.yaml')
    map_file = os.path.join(pkg, 'maps', 'eurobot.yaml')

    return LaunchDescription([
        # Pose inicial del robot en el tablero (frame map)
        DeclareLaunchArgument('x', default_value='1.5', description='x inicial (m)'),
        DeclareLaunchArgument('y', default_value='1.0', description='y inicial (m)'),
        DeclareLaunchArgument('yaw', default_value='3.14159', description='yaw inicial (rad)'),

        # Driver del Jetbot (mismos parámetros que jetbot.py): motores y /wheel/odometry
        Node(
            package='jetbot_pro_ros2', executable='jetbot', name='jetbot', output='screen',
            parameters=[
                {'serial_port': '/dev/ttyACM0'},
                {'odom_from_encoders': True},
                {'cmd_vel_timeout': 0.5},
                {'publish_odom_transform': False},
                {'gyro_z_covariance': 1e-4},
                robot_calibration(),
            ],
        ),

        # EKF: /odom y TF odom -> base_footprint SOLO con la odometría de las ruedas
        Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            output='screen',
            remappings=[('/odometry/filtered', '/odom')],
            parameters=[{
                'frequency': 30.0,
                'sensor_timeout': 0.1,
                'two_d_mode': True,
                'transform_time_offset': 0.0,
                'transform_timeout': 0.1,
                'map_frame': 'map',
                'odom_frame': 'odom',
                'base_link_frame': 'base_footprint',
                'world_frame': 'odom',
                'publish_tf': True,
                'odom0': '/wheel/odometry',
                'odom0_config': [False, False, False,
                                 False, False, False,
                                 True, True, False,     # vx, vy
                                 False, False, True,    # vyaw
                                 False, False, False],
                'odom0_queue_size': 10,
                'odom0_nodelay': True,
                'odom0_differential': False,
                'odom0_relative': False,
            }],
        ),

        # TF fijas del robot (iguales que en jetbot.py)
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='base_footprint_broadcaster',
            arguments=['--z', '0.07', '--frame-id', 'base_footprint',
                       '--child-frame-id', 'base_link'],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='base_link_to_laser',
            arguments=['--z', '0.15', '--yaw', '3.14', '--frame-id', 'base_link',
                       '--child-frame-id', 'laser_frame'],
        ),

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
