"""
PBI 4.3 - Navegación guiada por visión con Nav2 (Sprint 4).

Igual que navegar_arucos (PBI 4.2), pero las posiciones de los ArUco del
tablero se leen de la cámara cenital (/overhead_camera/aruco_<ID>) en lugar de
estar escritas en el código. La pose del robot la corrige localizacion_camara
(map -> odom), así que Nav2 navega con la cámara y no solo con la odometría.

Ruta: centro -> 22 -> 20 -> 21 -> 23 -> centro (punto medio de los cuatro).
"""

import json
import time

import rclpy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from g05_prii3_nav_eurobot.navegar_arucos import NavegarArucos

ORDEN = [22, 20, 21, 23]


class NavegarArucosVision(NavegarArucos):
    def __init__(self):
        super().__init__()
        self.declare_parameter('topic_prefix', '/overhead_camera')
        self.declare_parameter('espera_arucos', 10.0)   # s
        prefijo = self.get_parameter('topic_prefix').value.rstrip('/')

        self.vistos = {}
        for i in ORDEN:
            self.create_subscription(
                String, f'{prefijo}/aruco_{i}',
                lambda msg, i=i: self.recibir(i, msg), 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def recibir(self, i, msg):
        d = json.loads(msg.data)
        if d.get('x') is not None and d.get('y') is not None:
            self.vistos[i] = (d['x'], d['y'])

    def esperar(self, condicion, segundos=None):
        # Reloj del sistema: con use_sim_time el reloj de ROS salta al llegar /clock
        inicio = time.monotonic()
        while not condicion():
            rclpy.spin_once(self, timeout_sec=0.1)
            if segundos is not None and time.monotonic() - inicio > segundos:
                return False
        return True

    def preparar_ruta(self):
        self.get_logger().info('Esperando los ArUco del tablero en la cámara...')
        self.esperar(lambda: len(self.vistos) == len(ORDEN),
                     self.get_parameter('espera_arucos').value)

        nominal = {nombre.split()[1]: (x, y) for nombre, x, y in self.objetivos
                   if nombre.startswith('ArUco')}
        ruta = []
        for i in ORDEN:
            if i in self.vistos:
                x, y = self.vistos[i]
                origen = 'cámara'
            else:
                x, y = nominal[str(i)]
                origen = 'NO VISTO, posición nominal'
            self.get_logger().info(f'ArUco {i}: ({x:.2f}, {y:.2f}) [{origen}]')
            ruta.append((f'ArUco {i}', x, y))

        cx = sum(p[1] for p in ruta) / len(ruta)
        cy = sum(p[2] for p in ruta) / len(ruta)
        ruta.append(('Centro', cx, cy))
        self.objetivos = ruta

    def ejecutar(self):
        self.preparar_ruta()
        self.get_logger().info('Esperando la localización (map -> base_link)...')
        self.esperar(lambda: self.tf_buffer.can_transform('map', 'base_link', Time()))
        super().ejecutar()


def main(args=None):
    rclpy.init(args=args)
    nodo = NavegarArucosVision()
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
