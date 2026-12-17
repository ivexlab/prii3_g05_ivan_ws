"""PBI 4.3 en el JetBot real (laboratorio I3L7): navegación guiada por la cámara cenital.

Igual que la demo `vision` de jgarrod3/G05_Proyectos3 (probada en este mismo JetBot):
driver del JetBot + vision_tour, todo en el namespace /g05 y con ROS_DOMAIN_ID=28. La cámara
cenital es la de la torre del laboratorio: ya publica /overhead_camera/aruco_<ID> y este
launch no la arranca ni la toca.

En el JetBot (Humble):
    cd ~/prii3_ivan_ws && git pull
    colcon build --packages-select g05_prii3_nav_eurobot && source install/setup.bash
    ros2 launch g05_prii3_nav_eurobot vision_jetbot.launch.py

Antes de lanzarlo: robot en el centro del tablero, con ~40 cm libres alrededor (la
autocalibración avanza 15 cm, vuelve y da una vuelta). Con calibrar:=false no se mueve para
calibrar y usa robot_yaw_offset, marker_offset y marker_offset_y (el log de la
autocalibración dice qué valores pasar).

Namespace: /tf y /tf_static se remapean a /g05/tf y /g05/tf_static para no mezclar nuestras
TF con las de los otros robots. El driver publica cmd_vel relativo -> /g05/cmd_vel, que es
donde publica vision_tour. Mover a mano:
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/g05/cmd_vel
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetRemap


def metros(nombre):
    """Altura en m: acepta 0.19 o 19 (cm, si es > 2)."""
    v = LaunchConfiguration(nombre)
    return PythonExpression(['str(float(', v, ') / (100.0 if float(', v, ') > 2 else 1.0))'])


def generate_launch_description():
    arg = LaunchConfiguration

    robot = [
        PushRosNamespace(arg('namespace')),
        SetRemap('/tf', 'tf'),
        SetRemap('/tf_static', 'tf_static'),

        # Lee /overhead_camera/aruco_<ID> (sin namespace) y publica en /g05/cmd_vel
        Node(package='g05_prii3_nav_eurobot', executable='vision_tour', output='screen',
             parameters=[{
                 'robot_id': arg('aruco'),
                 'auto_calibrate': arg('calibrar'),
                 'cal_speed': arg('min_linear'),
                 'robot_yaw_offset': arg('robot_yaw_offset'),
                 'marker_offset': arg('marker_offset'),
                 'marker_offset_y': arg('marker_offset_y'),
                 'min_linear': arg('min_linear'),
                 'max_linear': arg('max_linear'),
                 'min_angular': arg('min_angular'),
                 'goal_tolerance': arg('tolerancia'),
                 'final_tolerance': PythonExpression([arg('tolerancia'), ' + 0.01']),
                 # La torre sitúa el ArUco del robot a altura_camara; está a robot_marker_height
                 'marker_height': metros('robot_marker_height'),
                 'camera_marker_height': metros('altura_camara'),
             }],
             condition=IfCondition(arg('tour'))),
    ]

    # El driver solo existe en el JetBot
    try:
        jetbot = get_package_share_directory('jetbot_pro_ros2')
        robot.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(jetbot, 'launch', 'jetbot.py')),
            condition=IfCondition(arg('use_driver'))))
    except Exception:
        print('[vision_jetbot] jetbot_pro_ros2 no encontrado: se lanza sin driver')

    return LaunchDescription([
        DeclareLaunchArgument('domain_id', default_value='28',
                              description='ROS_DOMAIN_ID del laboratorio'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', arg('domain_id')),
        DeclareLaunchArgument('namespace', default_value='g05'),
        DeclareLaunchArgument('use_driver', default_value='true'),
        DeclareLaunchArgument('tour', default_value='true',
                              description='false: solo el driver, sin recorrido'),
        DeclareLaunchArgument('aruco', default_value='52', description='ArUco del JetBot'),
        DeclareLaunchArgument('calibrar', default_value='true',
                              description='Avanzar, volver y dar una vuelta para medir cómo '
                                          'está pegado el ArUco'),
        DeclareLaunchArgument('robot_marker_height', default_value='0.19',
                              description='Altura del ArUco del JetBot (m; medida: 0.19)'),
        DeclareLaunchArgument('altura_camara', default_value='0.45',
                              description='Altura del ArUco de robot que supone la torre'),
        DeclareLaunchArgument('robot_yaw_offset', default_value='0.0',
                              description='Orientación del robot = yaw del ArUco + esto (rad)'),
        DeclareLaunchArgument('marker_offset', default_value='0.0',
                              description='ArUco respecto al centro de giro, + delante (m)'),
        DeclareLaunchArgument('marker_offset_y', default_value='0.0',
                              description='ArUco respecto al centro de giro, + izquierda (m)'),
        DeclareLaunchArgument('min_linear', default_value='0.08',
                              description='Velocidad mínima de avance (zona muerta, m/s)'),
        DeclareLaunchArgument('max_linear', default_value='0.18'),
        DeclareLaunchArgument('min_angular', default_value='0.0',
                              description='Subirla si se queda atascado girando (rad/s)'),
        DeclareLaunchArgument('tolerancia', default_value='0.02',
                              description='Distancia (m) a la que para en cada objetivo'),

        GroupAction(robot),
    ])
