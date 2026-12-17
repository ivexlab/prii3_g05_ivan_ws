"""PBI 4.3 en simulación (Jazzy, Gazebo Harmonic): navegación guiada por la cámara cenital.

Un único launch: mundo Eurobot con el ArUco 52 sobre el robot + aruco_cenital (PBI 4.1, hace
de cámara cenital con el mismo formato que la torre del I3L7) + vision_tour (el mismo nodo
que en el JetBot).

    ros2 launch g05_prii3_nav_eurobot vision_sim.launch.py
    ros2 launch g05_prii3_nav_eurobot vision_sim.launch.py calibrar:=true    # como en el JetBot

En el TurtleBot3 simulado el eje x del ArUco apunta hacia atrás (robot_yaw_offset = pi) y el
ArUco está 5 cm detrás del centro de giro (marker_offset = -0.05). Con calibrar:=true se
miden solos, como en el robot real.

Imagen de depuración: ros2 run rqt_image_view rqt_image_view /overhead_camera/aruco_debug
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arg = LaunchConfiguration
    mundo = os.path.join(get_package_share_directory('eurobot_gazebo'),
                         'launch', 'eurobot_world.launch.py')

    return LaunchDescription([
        # Solo se comunica con este ordenador: en la WiFi del laboratorio, otras simulaciones
        # en el mismo ROS_DOMAIN_ID mezclaban su /clock, /tf y la imagen de la cámara con la
        # nuestra (Nav2 rechazaba los objetivos y la cámara dejaba de llegar a ratos).
        # Las terminales de este mismo ordenador siguen viendo los topics.
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        DeclareLaunchArgument('aruco', default_value='52'),
        DeclareLaunchArgument('calibrar', default_value='false'),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(mundo),
                                 launch_arguments={'aruco': arg('aruco')}.items()),

        Node(package='g05_prii3_nav_eurobot', executable='aruco_cenital',
             name='aruco_cenital', output='screen',
             parameters=[{'source': 'topic', 'image_topic': '/overhead_camera/image_raw'}]),

        # Se espera a que Gazebo haya arrancado y el robot esté en el tablero
        TimerAction(period=15.0, actions=[
            Node(package='g05_prii3_nav_eurobot', executable='vision_tour',
                 name='vision_tour', output='screen',
                 parameters=[{'robot_id': arg('aruco'),
                              'auto_calibrate': arg('calibrar'),
                              'robot_yaw_offset': math.pi,
                              'marker_offset': -0.05}]),
        ]),
    ])
