"""
Sprint 4, Ej3 - Fases 1 y 2: calibrar el frente del robot y el sentido de giro.

Usa solo la cámara cenital (/overhead_camera/aruco_<robot_id>):

  1. Avanza en línea recta (v = 0.05 m/s durante 3 s) y compara la dirección
     del desplazamiento con el yaw del ArUco:
         front_offset = ángulo(desplazamiento) - yaw
  2. Gira con angular.z = +0.5 durante 2 s y mira cómo cambia el yaw:
         factor_giro = +1 si el yaw aumenta, -1 si disminuye.

Los dos valores se pasan después a servo_visual. ¡Deja ~40 cm libres
delante del robot!
"""

import json
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


def normalizar(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class CalibrarFrente(Node):
    def __init__(self):
        super().__init__('calibrar_frente')
        self.declare_parameter('robot_id', 52)
        self.declare_parameter('topic_prefix', '/overhead_camera')
        rid = int(self.get_parameter('robot_id').value)
        prefijo = self.get_parameter('topic_prefix').value.rstrip('/')

        self.pose = None
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(
            String, f'{prefijo}/aruco_{rid}', self.recibir, 10)

    def recibir(self, msg):
        d = json.loads(msg.data)
        if None not in (d.get('x'), d.get('y'), d.get('yaw')):
            self.pose = (d['x'], d['y'], d['yaw'])

    def esperar(self, segundos):
        fin = self.get_clock().now().nanoseconds * 1e-9 + segundos
        while self.get_clock().now().nanoseconds * 1e-9 < fin:
            rclpy.spin_once(self, timeout_sec=0.05)

    def mover(self, v, w, segundos):
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        fin = self.get_clock().now().nanoseconds * 1e-9 + segundos
        while self.get_clock().now().nanoseconds * 1e-9 < fin:
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.pub.publish(Twist())
        self.esperar(1.5)   # dejar que llegue una pose nueva de la cámara

    def ejecutar(self):
        self.get_logger().info('Esperando la pose del robot...')
        while self.pose is None:
            rclpy.spin_once(self, timeout_sec=0.1)

        # Fase 1: frente
        x0, y0, yaw0 = self.pose
        self.mover(0.05, 0.0, 3.0)
        x1, y1, yaw1 = self.pose
        avance = math.hypot(x1 - x0, y1 - y0)
        offset = normalizar(math.atan2(y1 - y0, x1 - x0) - yaw0)
        self.get_logger().info(
            f'Fase 1: avance {avance * 100:.1f} cm -> '
            f'front_offset = {offset:.2f} rad ({math.degrees(offset):.0f}°)')
        if avance < 0.05:
            self.get_logger().warn('Avance muy corto: resultado poco fiable')

        # Fase 2: sentido de giro
        self.mover(0.0, 0.5, 2.0)
        giro = normalizar(self.pose[2] - yaw1)
        factor = 1.0 if giro > 0 else -1.0
        self.get_logger().info(
            f'Fase 2: angular.z = +0.5 -> Δyaw = {math.degrees(giro):.0f}° '
            f'-> factor_giro = {factor:+.0f}')


def main(args=None):
    rclpy.init(args=args)
    nodo = CalibrarFrente()
    try:
        nodo.ejecutar()
    except KeyboardInterrupt:
        pass
    finally:
        nodo.pub.publish(Twist())
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
