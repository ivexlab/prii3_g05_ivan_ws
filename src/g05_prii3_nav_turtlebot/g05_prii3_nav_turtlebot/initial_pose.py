"""
Publica la pose inicial del robot en /initialpose de forma automática.

Sustituye al botón "2D Pose Estimate" de RViz: espera a que AMCL esté
escuchando, publica la pose y repite hasta que AMCL confirma que se ha
localizado (mensaje en /amcl_pose). Después el nodo termina solo.

Parámetros: x, y, yaw (rad), frame_id.
Por defecto: punto de salida del robot en el mundo F1L3 (-2.0, -5.6, 0).
"""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


class InitialPose(Node):
    def __init__(self):
        super().__init__('initial_pose')
        self.declare_parameter('x', -2.0)
        self.declare_parameter('y', -5.6)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('max_intentos', 30)

        self.pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_ok, 10)

        self.intentos = 0
        self.localizado = False
        self.timer = self.create_timer(1.0, self.publicar)
        self.get_logger().info('Esperando a AMCL para fijar la pose inicial...')

    def publicar(self):
        if self.localizado:
            return
        # AMCL todavía no está activo o el reloj de simulación no ha llegado
        if (self.pub.get_subscription_count() == 0
                or self.get_clock().now().nanoseconds == 0):
            return

        x = self.get_parameter('x').value
        y = self.get_parameter('y').value
        yaw = self.get_parameter('yaw').value

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.get_parameter('frame_id').value
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        # Mismas covarianzas que usa RViz con "2D Pose Estimate"
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685
        self.pub.publish(msg)

        self.intentos += 1
        self.get_logger().info(
            f'Pose inicial enviada ({x:.2f}, {y:.2f}, {yaw:.2f} rad) '
            f'[intento {self.intentos}]')
        if self.intentos >= self.get_parameter('max_intentos').value:
            self.get_logger().warn('AMCL no ha confirmado la pose. '
                                   'Usa "2D Pose Estimate" en RViz.')
            self.localizado = True

    def amcl_ok(self, _msg):
        if self.intentos > 0 and not self.localizado:
            self.localizado = True
            self.get_logger().info('AMCL localizado. Ya puedes usar '
                                   '"2D Goal Pose" en RViz.')


def main(args=None):
    rclpy.init(args=args)
    nodo = InitialPose()
    try:
        while rclpy.ok() and not nodo.localizado:
            rclpy.spin_once(nodo, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
