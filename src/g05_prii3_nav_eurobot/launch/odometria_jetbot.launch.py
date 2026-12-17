"""PBI 4.2 en el JetBot real: navegación guiada por odometría (un único launch).

Lo mismo que g05_prii3_nav_jetbot/eurobot_nav.launch.py (Ej1) + navegar_arucos, con una
diferencia: el giróscopo se corrige al arrancar (nodo corregir_giro), para no depender de
que la placa se haya encendido con el robot quieto.

  - Driver del JetBot (los nodos de jetbot_pro_ros2/launch/jetbot.py con sus mismos
    parámetros): motores + odometría de encoders (/wheel/odometry), giróscopo remapeado a
    /imu/data_raw, EKF (ruedas + giróscopo corregido) -> /odom y TF odom -> base_footprint.
    Sin LIDAR ni cámara CSI: los costmaps del tablero solo usan el mapa.
  - corregir_giro: mide el sesgo del giróscopo los primeros 3 s (robot QUIETO) y publica
    /imu/data sin sesgo.
  - Mapa del tablero, TF fija map -> odom = pose inicial y Nav2 con los parámetros del Ej1
    (g05_prii3_nav_jetbot/config/nav2_params_eurobot.yaml, sin modificarlos).
  - navegar_arucos a los 20 s: ruta 22 -> 20 -> 21 -> 23 -> centro (/navigate_to_pose).

Colocar el robot en el centro del tablero mirando hacia x = 0 (hacia los ArUco 20 y 22)
ANTES de lanzar y no tocarlo durante los primeros segundos.

    export ROS_DOMAIN_ID=5
    ros2 launch g05_prii3_nav_eurobot odometria_jetbot.launch.py
    ros2 launch g05_prii3_nav_eurobot odometria_jetbot.launch.py ruta:=false   # sin moverse
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def calibracion_jetbot():
    """Igual que jetbot.py: config/robots/$JETBOT_ROBOT.yaml o default.yaml."""
    robots = os.path.join(get_package_share_directory('jetbot_pro_ros2'), 'config', 'robots')
    ruta = os.path.join(robots, (os.environ.get('JETBOT_ROBOT') or 'default') + '.yaml')
    return ruta if os.path.isfile(ruta) else os.path.join(robots, 'default.yaml')


def tf_estatica(nombre, padre, hijo, z):
    return Node(package='tf2_ros', executable='static_transform_publisher', name=nombre,
                arguments=['--z', z, '--frame-id', padre, '--child-frame-id', hijo])


def generate_launch_description():
    nav_jetbot = get_package_share_directory('g05_prii3_nav_jetbot')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    params_nav2 = os.path.join(nav_jetbot, 'config', 'nav2_params_eurobot.yaml')
    mapa = os.path.join(nav_jetbot, 'maps', 'eurobot.yaml')
    arg = LaunchConfiguration

    driver = [
        # Motores y odometría de encoders. El giróscopo sale en bruto a /imu/data_raw
        Node(package='jetbot_pro_ros2', executable='jetbot', name='jetbot', output='screen',
             parameters=[{'serial_port': '/dev/ttyACM0',
                          'odom_from_encoders': True,
                          'cmd_vel_timeout': 0.5,
                          'publish_odom_transform': False,
                          'gyro_z_covariance': 1e-4},
                         calibracion_jetbot()],
             remappings=[('/imu/data', '/imu/data_raw')]),

        Node(package='g05_prii3_nav_eurobot', executable='corregir_giro',
             name='corregir_giro', output='screen',
             parameters=[{'tiempo_calibracion': 3.0, 'sesgo_z': arg('sesgo_z')}],
             remappings=[('imu/data_raw', '/imu/data_raw'), ('imu/data', '/imu/data')]),

        # EKF con los mismos parámetros que jetbot.py
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen',
             remappings=[('/odometry/filtered', '/odom')],
             parameters=[{
                 'frequency': 30.0, 'sensor_timeout': 0.1, 'two_d_mode': True,
                 'transform_time_offset': 0.0, 'transform_timeout': 0.1,
                 'print_diagnostics': True, 'debug': False,
                 'map_frame': 'map', 'odom_frame': 'odom',
                 'base_link_frame': 'base_footprint', 'world_frame': 'odom',
                 'publish_tf': True, 'use_control': False,
                 'odom0': '/wheel/odometry',
                 'odom0_config': [False, False, False, False, False, False,
                                  True, True, False, False, False, True,
                                  False, False, False],
                 'odom0_queue_size': 10, 'odom0_nodelay': True,
                 'odom0_differential': False, 'odom0_relative': False,
                 'imu0': '/imu/data',
                 'imu0_config': [False, False, False, False, False, False,
                                 False, False, False, False, False, True,
                                 False, False, False],
                 'imu0_nodelay': False, 'imu0_differential': False, 'imu0_relative': True,
                 'imu0_queue_size': 10, 'imu0_remove_gravitational_acceleration': True,
             }]),

        tf_estatica('base_footprint_broadcaster', 'base_footprint', 'base_link', '0.07'),
        tf_estatica('base_link_to_imu', 'base_link', 'base_imu_link', '0.07'),
    ]

    navegacion = [
        # map -> odom fija = pose inicial (la odometría real empieza en (0, 0, 0))
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='map_to_odom', output='screen',
             arguments=['--x', arg('x'), '--y', arg('y'), '--yaw', arg('yaw'),
                        '--frame-id', 'map', '--child-frame-id', 'odom']),

        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[{'yaml_filename': mapa, 'use_sim_time': False}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map', output='screen',
             parameters=[{'use_sim_time': False, 'autostart': True,
                          'node_names': ['map_server']}]),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
            launch_arguments={'use_sim_time': 'false', 'params_file': params_nav2,
                              'autostart': 'true'}.items()),
    ]

    # La Jetson tarda en activar Nav2; el nodo espera además al servidor de la acción
    ruta = TimerAction(period=20.0, condition=IfCondition(arg('ruta')), actions=[
        Node(package='g05_prii3_nav_eurobot', executable='navegar_arucos',
             name='navegar_arucos', output='screen'),
    ])

    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='1.5', description='x inicial (m)'),
        DeclareLaunchArgument('y', default_value='1.0', description='y inicial (m)'),
        DeclareLaunchArgument('yaw', default_value='3.14159', description='yaw inicial (rad)'),
        DeclareLaunchArgument('ruta', default_value='true',
                              description='false: driver + Nav2 sin enviar la ruta'),
        DeclareLaunchArgument('sesgo_z', default_value='999.0',
                              description='Sesgo fijo del giróscopo (rad/s); 999 = medirlo'),
    ] + driver + navegacion + [ruta])
