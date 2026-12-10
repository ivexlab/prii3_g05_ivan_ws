"""PBI 4.3 en el Jetbot real (laboratorio I3L7): Nav2 localizado con la cámara cenital.

La cámara cenital del laboratorio publica /overhead_camera/aruco_<ID> en ROS_DOMAIN_ID=28.
Para no mezclarse con los robots de otros grupos, TODO lo nuestro va en el namespace
/robot5 (robotID = número de grupo), también las TF: /robot5/tf, /robot5/odom,
/robot5/cmd_vel...

  - Driver del Jetbot (jetbot_pro_ros2): los mismos nodos que su launch jetbot.py
    (motores + EKF + TF estáticas), repetidos aquí porque ese launch usa nombres
    absolutos (/imu/data, /wheel/odometry, /tf) que el namespace no cambia. Sin cámara
    CSI ni LIDAR: los costmaps del tablero no usan /scan.
  - Mapa del tablero y Nav2 con los parámetros del Jetbot del Ej1
    (g05_prii3_nav_jetbot/config/nav2_params_eurobot.yaml, sin modificarlos).
  - localizacion_camara: map -> odom con la pose del ArUco 52.
  - navegar_arucos_vision: ruta 22 -> 20 -> 21 -> 23 -> centro (si ruta:=true).

En el Jetbot:
    export ROS_DOMAIN_ID=28
    ros2 launch g05_prii3_nav_eurobot navegacion_vision_jetbot.launch.py \\
        front_offset:=<rad> marker_x:=<m> altura_aruco:=<m>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

NS = 'robot5'
TF = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def calibracion_jetbot():
    """Igual que jetbot.py: config/robots/$JETBOT_ROBOT.yaml o default.yaml."""
    robots = os.path.join(get_package_share_directory('jetbot_pro_ros2'), 'config', 'robots')
    ruta = os.path.join(robots, (os.environ.get('JETBOT_ROBOT') or 'default') + '.yaml')
    return ruta if os.path.isfile(ruta) else os.path.join(robots, 'default.yaml')


def tf_estatica(nombre, padre, hijo, z, yaw='0'):
    return Node(package='tf2_ros', executable='static_transform_publisher', name=nombre,
                arguments=['--z', z, '--yaw', yaw, '--frame-id', padre,
                           '--child-frame-id', hijo],
                remappings=TF)


def generate_launch_description():
    nav_jetbot = get_package_share_directory('g05_prii3_nav_jetbot')
    nav2_bringup = get_package_share_directory('nav2_bringup')
    params_nav2 = os.path.join(nav_jetbot, 'config', 'nav2_params_eurobot.yaml')
    mapa = os.path.join(nav_jetbot, 'maps', 'eurobot.yaml')

    driver = [
        Node(package='jetbot_pro_ros2', executable='jetbot', name='jetbot', output='screen',
             parameters=[{'serial_port': '/dev/ttyACM0',
                          'odom_from_encoders': True,
                          'cmd_vel_timeout': 0.5,
                          'publish_odom_transform': False,
                          'gyro_z_covariance': 1e-4},
                         calibracion_jetbot()],
             # cmd_vel ya es relativo -> /robot5/cmd_vel
             remappings=TF + [('/imu/data', 'imu/data'),
                              ('/wheel/odometry', 'wheel/odometry')]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen',
             remappings=TF + [('odometry/filtered', 'odom')],
             parameters=[{
                 'frequency': 30.0, 'sensor_timeout': 0.1, 'two_d_mode': True,
                 'transform_time_offset': 0.0, 'transform_timeout': 0.1,
                 'map_frame': 'map', 'odom_frame': 'odom',
                 'base_link_frame': 'base_footprint', 'world_frame': 'odom',
                 'publish_tf': True, 'use_control': False,
                 'odom0': 'wheel/odometry',
                 'odom0_config': [False, False, False, False, False, False,
                                  True, True, False, False, False, True,
                                  False, False, False],
                 'odom0_queue_size': 10, 'odom0_nodelay': True,
                 'odom0_differential': False, 'odom0_relative': False,
                 'imu0': 'imu/data',
                 'imu0_config': [False, False, False, False, False, False,
                                 False, False, False, False, False, True,
                                 False, False, False],
                 'imu0_nodelay': False, 'imu0_differential': False, 'imu0_relative': True,
                 'imu0_queue_size': 10, 'imu0_remove_gravitational_acceleration': True,
             }]),
        tf_estatica('base_footprint_broadcaster', 'base_footprint', 'base_link', '0.07'),
        tf_estatica('base_link_to_imu', 'base_link', 'base_imu_link', '0.07'),
    ]

    mapa_nodos = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[{'yaml_filename': mapa, 'use_sim_time': False}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map', output='screen',
             parameters=[{'use_sim_time': False, 'autostart': True,
                          'node_names': ['map_server']}]),
    ]

    # navigation_launch.py (Humble) no empuja el namespace a sus nodos, pero sí lo usa
    # para los parámetros (root_key) y remapea /tf -> tf. odom_topic es /odom absoluto
    # en los parámetros del Ej1: se redirige con SetRemap.
    nav2 = GroupAction([
        SetRemap(src='/odom', dst=f'/{NS}/odom'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
            launch_arguments={'namespace': NS, 'use_sim_time': 'false',
                              'params_file': params_nav2, 'autostart': 'true'}.items()),
    ])

    localizacion = Node(
        package='g05_prii3_nav_eurobot', executable='localizacion_camara',
        name='localizacion_camara', output='screen', remappings=TF,
        parameters=[{'robot_id': 52,
                     'front_offset': LaunchConfiguration('front_offset'),
                     'marker_offset': [LaunchConfiguration('marker_x'), 0.0],
                     'altura_real': LaunchConfiguration('altura_aruco'),
                     'base_frame': 'base_link'}])

    ruta = TimerAction(period=15.0, condition=IfCondition(LaunchConfiguration('ruta')),
                       actions=[Node(
                           package='g05_prii3_nav_eurobot',
                           executable='navegar_arucos_vision',
                           name='navegar_arucos', output='screen',
                           remappings=TF + [('/navigate_to_pose', 'navigate_to_pose')])])

    return LaunchDescription([
        DeclareLaunchArgument('front_offset', default_value='0.0',
                              description='Frente del robot respecto al yaw del ArUco (rad)'),
        DeclareLaunchArgument('marker_x', default_value='0.0',
                              description='Posición x del ArUco en el robot (m, + delante)'),
        DeclareLaunchArgument('altura_aruco', default_value='-1.0',
                              description='Altura real del ArUco (m); <0: la de la cámara'),
        DeclareLaunchArgument('ruta', default_value='true',
                              description='false: solo localización + Nav2, sin mover'),

        SetEnvironmentVariable('ROS_DOMAIN_ID', '28'),

        GroupAction([PushRosNamespace(NS)] + driver + mapa_nodos
                    + [nav2, localizacion, ruta]),
    ])
