"""
PBI 4.2 en el JetBot - Corrección del sesgo del giróscopo sin reiniciar la placa.

El giróscopo de la placa del JetBot se calibra al encenderla. Si se enciende o se mueve
mientras arranca, queda con un sesgo constante: con el robot quieto, /imu/data marca, por
ejemplo, angular_velocity.z = +0.158 rad/s (medido el 2026-12-17). El EKF lo integra y cree
que el robot gira solo unos 9 grados por segundo, así que la odometría se tuerce.

Este nodo:
  1. Lee el giróscopo en bruto (/imu/data_raw: el driver se lanza remapeado).
  2. Durante `tiempo_calibracion` segundos, con el robot QUIETO, promedia angular_velocity
     (x, y, z): ese es el sesgo. Mientras tanto no publica nada (el EKF usa solo ruedas).
  3. Después republica cada mensaje en /imu/data restándole el sesgo.

Si `sesgo_z` es un valor real (|sesgo_z| < 100 rad/s), se usa fijo y no se calibra;
el valor por defecto, 999, significa medirlo.
"""

import math
import statistics

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu


class CorregirGiro(Node):
    def __init__(self):
        super().__init__('corregir_giro')
        self.declare_parameter('tiempo_calibracion', 3.0)   # s con el robot quieto
        self.declare_parameter('sesgo_z', 999.0)            # rad/s; 999 = medirlo
        self.declare_parameter('desviacion_maxima', 0.02)   # rad/s: si no, se movía

        self.t_cal = float(self.get_parameter('tiempo_calibracion').value)
        fijo = float(self.get_parameter('sesgo_z').value)
        self.desv_max = float(self.get_parameter('desviacion_maxima').value)

        self.muestras = []
        self.t0 = None
        self.sesgo = None if abs(fijo) >= 100.0 else (0.0, 0.0, fijo)
        if self.sesgo is not None:
            self.get_logger().info(f'Sesgo fijo del giróscopo: z = {fijo:+.4f} rad/s')

        self.pub = self.create_publisher(Imu, 'imu/data', 50)
        self.create_subscription(Imu, 'imu/data_raw', self.recibir, 50)
        if self.sesgo is None:
            self.get_logger().info(
                f'Midiendo el sesgo del giróscopo durante {self.t_cal:.0f} s: '
                'NO mover el robot')

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def recibir(self, msg):
        w = msg.angular_velocity
        if self.sesgo is None:
            if self.t0 is None:
                self.t0 = self.ahora()
            self.muestras.append((w.x, w.y, w.z))
            if self.ahora() - self.t0 >= self.t_cal and len(self.muestras) >= 20:
                self.calibrar()
            return

        bx, by, bz = self.sesgo
        msg.angular_velocity.x = w.x - bx
        msg.angular_velocity.y = w.y - by
        msg.angular_velocity.z = w.z - bz
        self.pub.publish(msg)

    def calibrar(self):
        zs = [m[2] for m in self.muestras]
        desv = statistics.pstdev(zs)
        self.sesgo = tuple(statistics.mean(m[i] for m in self.muestras) for i in range(3))
        self.get_logger().info(
            f'Sesgo del giróscopo: z = {self.sesgo[2]:+.4f} rad/s '
            f'({math.degrees(self.sesgo[2]):+.1f} grados/s), desviación {desv:.4f}, '
            f'{len(zs)} muestras. Publicando /imu/data corregido')
        if desv > self.desv_max:
            self.get_logger().warn(
                'El giróscopo variaba mucho durante la calibración: ¿se movió el robot? '
                'Relanzar con el robot quieto')


def main(args=None):
    rclpy.init(args=args)
    nodo = CorregirGiro()
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
