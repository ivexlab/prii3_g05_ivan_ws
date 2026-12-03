"""
PBI 3.3 - Navegación predefinida por el laboratorio F1L3 (simulación).

Lleva al robot de forma autónoma desde un punto inicial predefinido en el
pasillo hasta un punto final predefinido dentro del laboratorio, usando
Nav2 a través de nav2_simple_commander.

Secuencia:
  1. Fija la pose inicial en AMCL (sustituye a "2D Pose Estimate").
  2. Espera a que Nav2 esté activo.
  3. Envía el objetivo y muestra la distancia restante.
  4. Informa del resultado.

Coordenadas en el marco 'map' (= coordenadas de Gazebo del mundo F1L3).
Se pueden cambiar con parámetros: inicio_x, inicio_y, inicio_yaw,
destino_x, destino_y, destino_yaw.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def crear_pose(nav, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main(args=None):
    rclpy.init(args=args)
    nav = BasicNavigator(node_name='predefined_navigation')

    # Punto inicial: pasillo (donde aparece el robot en Gazebo)
    nav.declare_parameter('inicio_x', -2.0)
    nav.declare_parameter('inicio_y', -5.6)
    nav.declare_parameter('inicio_yaw', 0.0)
    # Punto final: dentro del laboratorio
    nav.declare_parameter('destino_x', -2.0)
    nav.declare_parameter('destino_y', 1.5)
    nav.declare_parameter('destino_yaw', math.pi / 2)

    p = {n: nav.get_parameter(n).value for n in (
        'inicio_x', 'inicio_y', 'inicio_yaw',
        'destino_x', 'destino_y', 'destino_yaw')}

    # 1) Pose inicial
    nav.setInitialPose(crear_pose(nav, p['inicio_x'], p['inicio_y'],
                                  p['inicio_yaw']))

    # 2) Esperar a Nav2 (AMCL + planificador + controlador)
    nav.get_logger().info('Esperando a que Nav2 esté activo...')
    nav.waitUntilNav2Active(localizer='amcl')

    # 3) Ir al destino
    destino = crear_pose(nav, p['destino_x'], p['destino_y'],
                         p['destino_yaw'])
    nav.get_logger().info(
        f"Navegando del pasillo ({p['inicio_x']:.2f}, {p['inicio_y']:.2f}) "
        f"al laboratorio ({p['destino_x']:.2f}, {p['destino_y']:.2f})")
    nav.goToPose(destino)

    i = 0
    while not nav.isTaskComplete():
        i += 1
        fb = nav.getFeedback()
        if fb and i % 20 == 0:
            nav.get_logger().info(
                f'Distancia restante: {fb.distance_remaining:.2f} m')

    # 4) Resultado
    resultado = nav.getResult()
    if resultado == TaskResult.SUCCEEDED:
        nav.get_logger().info('Destino alcanzado dentro del laboratorio.')
    elif resultado == TaskResult.CANCELED:
        nav.get_logger().warn('Navegación cancelada.')
    else:
        nav.get_logger().error('No se ha podido alcanzar el destino.')

    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
