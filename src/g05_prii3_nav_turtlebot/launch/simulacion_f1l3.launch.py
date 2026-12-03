"""
Mundo F1L3 con TurtleBot3 en Gazebo Harmonic (ROS 2 Jazzy).

Lo incluyen los demás launch del paquete. También se puede lanzar solo:
  ros2 launch g05_prii3_nav_turtlebot simulacion_f1l3.launch.py
  ros2 launch g05_prii3_nav_turtlebot simulacion_f1l3.launch.py gui:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PKG = 'g05_prii3_nav_turtlebot'


def generate_launch_description():
    os.environ.setdefault('TURTLEBOT3_MODEL', 'burger')

    pkg = get_package_share_directory(PKG)
    pkg_tb3 = get_package_share_directory('turtlebot3_gazebo')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    tb3_launch = os.path.join(pkg_tb3, 'launch')
    gz_sim = os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
    world = os.path.join(pkg, 'worlds', 'f1l3.world')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-5.6'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Abrir la ventana de Gazebo'),

        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  os.path.join(pkg, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  os.path.join(pkg_tb3, 'models')),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_sim),
            launch_arguments={'gz_args': ['-r -s -v2 ', world],
                              'on_exit_shutdown': 'true'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_sim),
            launch_arguments={'gz_args': '-g -v2 ',
                              'on_exit_shutdown': 'true'}.items(),
            condition=IfCondition(LaunchConfiguration('gui'))),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(tb3_launch, 'robot_state_publisher.launch.py')),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(tb3_launch, 'spawn_turtlebot3.launch.py')),
            launch_arguments={
                'x_pose': LaunchConfiguration('x_pose'),
                'y_pose': LaunchConfiguration('y_pose')}.items()),
    ])
