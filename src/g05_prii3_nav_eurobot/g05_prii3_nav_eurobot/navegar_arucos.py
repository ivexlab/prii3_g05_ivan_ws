import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


class NavegarArucos(Node):
    def __init__(self):
        super().__init__('navegar_arucos')

        self.cliente = ActionClient(
            self, NavigateToPose, '/navigate_to_pose'
        )

        # Posicion inicial del robot (centro del tablero, eurobot_world.launch.py)
        self.inicio = (1.50, 1.00)

        # (nombre, x [m], y [m]) en el frame 'map'
        # Origen: esquina inferior izquierda del tablero (3 x 2 m).
        # Posiciones de los ArUco segun worlds/eurobot.world
        self.objetivos = [
            ('ArUco 22 (inferior izquierdo)', 0.60, 0.60),
            ('ArUco 20 (superior izquierdo)', 0.60, 1.40),
            ('ArUco 21 (superior derecho)', 2.40, 1.40),
            ('ArUco 23 (inferior derecho)', 2.40, 0.60),
            ('Centro', 1.50, 1.00),
        ]

    def crear_objetivo(self, x, y, yaw):
        objetivo = NavigateToPose.Goal()
        objetivo.pose.header.frame_id = 'map'
        # Sin stamp (0): Nav2 usa la transformada mas reciente

        objetivo.pose.pose.position.x = x
        objetivo.pose.pose.position.y = y
        objetivo.pose.pose.position.z = 0.0

        objetivo.pose.pose.orientation.z = math.sin(yaw / 2.0)
        objetivo.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return objetivo

    def navegar(self, nombre, x, y, yaw):
        self.get_logger().info(
            f'Enviando objetivo: {nombre} ({x:.2f}, {y:.2f})'
        )

        futuro_envio = self.cliente.send_goal_async(
            self.crear_objetivo(x, y, yaw)
        )
        rclpy.spin_until_future_complete(self, futuro_envio)
        gestor = futuro_envio.result()

        if gestor is None or not gestor.accepted:
            self.get_logger().error(f'{nombre}: objetivo RECHAZADO')
            return False

        futuro_resultado = gestor.get_result_async()
        rclpy.spin_until_future_complete(self, futuro_resultado)
        estado = futuro_resultado.result().status

        if estado == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'{nombre}: ALCANZADO')
            return True

        self.get_logger().error(f'{nombre}: FALLADO (estado {estado})')
        return False

    def ejecutar(self):
        self.get_logger().info('Esperando al servidor /navigate_to_pose...')
        self.cliente.wait_for_server()

        x_ant, y_ant = self.inicio
        for nombre, x, y in self.objetivos:
            # Orientacion final = direccion del trayecto desde el punto anterior:
            # el robot llega ya orientado y no tiene que girar sobre el objetivo
            yaw = math.atan2(y - y_ant, x - x_ant)
            self.navegar(nombre, x, y, yaw)
            x_ant, y_ant = x, y

        self.get_logger().info('Recorrido terminado')


def main(args=None):
    rclpy.init(args=args)
    nodo = NavegarArucos()

    try:
        nodo.ejecutar()
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
