"""Mundo Eurobot en Gazebo Harmonic (ROS 2 Jazzy) con el TurtleBot3 Waffle y su ArUco.

    ros2 launch eurobot_gazebo eurobot_world.launch.py
    ros2 launch eurobot_gazebo eurobot_world.launch.py aruco:=53 x:=0.3 y:=0.3 yaw:=0.0

Cambios respecto a la versión de Humble (Gazebo Classic):
 - gazebo_ros (gzserver/gzclient + spawn_entity.py) -> ros_gz_sim (gz_sim.launch.py + create).
 - GAZEBO_MODEL_PATH -> GZ_SIM_RESOURCE_PATH.
 - Los topics de Gazebo se pasan a ROS con ros_gz_bridge (config/ros_gz_bridge.yaml).
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# IDs de ArUco disponibles para el robot (modelos worlds/models/aruco_<ID>)
ROBOT_ARUCO_IDS = [str(i) for i in range(51, 60)]
# La plantilla del robot lleva este ArUco; el launch lo sustituye por el elegido
TEMPLATE_ARUCO = 'aruco_51'

# Equivalente a "export TURTLEBOT3_MODEL=waffle". Si ya está definida en la
# terminal, se respeta ese valor.
os.environ.setdefault('TURTLEBOT3_MODEL', 'waffle')


def spawn_robot(context, models_dir):
    """Crea una copia del robot con el ArUco elegido y la añade a Gazebo."""
    aruco = 'aruco_' + LaunchConfiguration('aruco').perform(context)
    with open(os.path.join(models_dir, 'turtlebot3_waffle_aruco', 'model.sdf')) as f:
        sdf = f.read().replace(TEMPLATE_ARUCO, aruco)
    sdf_file = os.path.join(tempfile.gettempdir(), f'turtlebot3_waffle_{aruco}.sdf')
    with open(sdf_file, 'w') as f:
        f.write(sdf)

    return [Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=[
            # El nombre del modelo aparece en los topics internos de Gazebo
            # (/model/turtlebot3_waffle_aruco/...): no cambiarlo.
            '-name', 'turtlebot3_waffle_aruco',
            '-file', sdf_file,
            # z=0.02: las ruedas quedan por encima del suelo Eurobot (superficie en z=0.005)
            '-x', LaunchConfiguration('x').perform(context),
            '-y', LaunchConfiguration('y').perform(context),
            '-z', '0.02',
            '-Y', LaunchConfiguration('yaw').perform(context),
        ],
    )]


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # Ruta al world eurobot dentro del paquete
    pkg_eurobot = get_package_share_directory('eurobot_gazebo')
    world = os.path.join(pkg_eurobot, 'worlds', 'eurobot.world')
    bridge_config = os.path.join(pkg_eurobot, 'config', 'ros_gz_bridge.yaml')

    # Modelos propios del paquete (valla, aruco_*, eurobot_ground, turtlebot3_waffle_aruco...)
    models_dir = os.path.join(pkg_eurobot, 'worlds', 'models')

    # Mallas del TurtleBot3 (model://turtlebot3_common/meshes/...)
    pkg_tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    tb3_models_dir = os.path.join(pkg_tb3_gazebo, 'models')

    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    return LaunchDescription([
        DeclareLaunchArgument(
            'aruco', default_value='51', choices=ROBOT_ARUCO_IDS,
            description='ID del ArUco (DICT_4X4_100) que lleva el robot encima'),
        # Coordenadas del reglamento Eurobot: origen en la esquina, tablero de 3 x 2 m.
        # Por defecto, el centro del tablero mirando hacia el lado amarillo (x = 0).
        DeclareLaunchArgument('x', default_value='1.5', description='Posición inicial x (m, 0-3)'),
        DeclareLaunchArgument('y', default_value='1.0', description='Posición inicial y (m, 0-2)'),
        DeclareLaunchArgument('yaw', default_value='3.14159',
                              description='Orientación inicial (rad)'),

        # Rutas de modelos para model://... (los del paquete primero)
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', tb3_models_dir),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models_dir, prepend=True),

        # Gazebo (servidor + interfaz gráfica). -r: arranca la simulación ya en marcha
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': ['-r -v 2 ', world],
                              'on_exit_shutdown': 'true'}.items(),
        ),

        # Puente de topics Gazebo <-> ROS (/clock, /cmd_vel, /odom, /tf, /scan, cámaras...)
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge',
            output='screen',
            parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        ),

        # Lanzar el robot_state_publisher
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_tb3_gazebo, 'launch', 'robot_state_publisher.launch.py')
            ),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),

        # Añadir el robot con el ArUco elegido
        OpaqueFunction(function=spawn_robot, args=[models_dir]),
    ])
