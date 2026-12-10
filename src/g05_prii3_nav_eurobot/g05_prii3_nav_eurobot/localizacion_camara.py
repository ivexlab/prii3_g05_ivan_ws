"""
PBI 4.3 - Localización con la cámara cenital para Nav2 (Sprint 4).

En el tablero Eurobot AMCL no funciona (el LIDAR pasa por encima de la valla)
y la odometría sola deriva. Este nodo sustituye a la TF fija map -> odom:

  1. Lee la pose del ArUco del robot en el tablero (/overhead_camera/aruco_<ID>,
     la publica la cámara del I3L7 o, en simulación, aruco_cenital).
  2. Calcula la pose de base_link en 'map':
        rumbo = yaw_aruco + front_offset
        base  = aruco - R(rumbo) · marker_offset
  3. Con la odometría (TF odom -> base_link) obtiene
        map -> odom = (map -> base_link) · (odom -> base_link)^-1
     y la publica. Entre dos imágenes de la cámara Nav2 usa la odometría,
     y cada imagen nueva corrige la deriva.

Corrección de altura (opcional, robot real): la cámara del I3L7 corrige el
paralaje suponiendo el ArUco del robot a `altura_publicada` (0.45 m, ver
/overhead_camera/estado). Si `altura_real` >= 0, se deshace esa corrección y
se rehace con la altura real del ArUco, usando la posición de la cámara
`camera_position` (campo "camara" de /overhead_camera/estado).

`alpha` suaviza la corrección (1 = sin filtro). Hasta recibir la primera pose
de la cámara no se publica nada, así que Nav2 no navega sin localización.
"""

import json
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def normalizar(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def componer(a, b):
    """Pose 2D a ∘ b. Cada pose es (x, y, theta)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1],
            a[1] + s * b[0] + c * b[1],
            normalizar(a[2] + b[2]))


def invertir(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


class LocalizacionCamara(Node):
    def __init__(self):
        super().__init__('localizacion_camara')

        self.declare_parameter('robot_id', 52)
        self.declare_parameter('topic_prefix', '/overhead_camera')
        # Frente del robot respecto al yaw del ArUco (simulación: -x -> π)
        self.declare_parameter('front_offset', math.pi)
        # Posición del ArUco en el frame del robot (m). Simulación: (-0.05, 0)
        self.declare_parameter('marker_offset', [-0.05, 0.0])
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('alpha', 0.5)
        self.declare_parameter('altura_real', -1.0)       # < 0: sin corregir
        self.declare_parameter('altura_publicada', 0.45)
        self.declare_parameter('camera_position', [1.686, 2.007, 1.547])
        self.declare_parameter('rate', 20.0)

        p = self.get_parameter
        rid = int(p('robot_id').value)
        prefijo = p('topic_prefix').value.rstrip('/')
        self.offset = float(p('front_offset').value)
        self.marcador = [float(v) for v in p('marker_offset').value]
        self.map_frame = p('map_frame').value
        self.odom_frame = p('odom_frame').value
        self.base_frame = p('base_frame').value
        self.alpha = float(p('alpha').value)
        self.h_real = float(p('altura_real').value)
        self.h_pub = float(p('altura_publicada').value)
        self.camara = [float(v) for v in p('camera_position').value]

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_pub = TransformBroadcaster(self)

        self.map_odom = None
        self.create_subscription(
            String, f'{prefijo}/aruco_{rid}', self.recibir, 10)
        self.create_timer(1.0 / float(p('rate').value), self.publicar)
        self.get_logger().info(
            f'Localizando con {prefijo}/aruco_{rid} -> '
            f'{self.map_frame} -> {self.odom_frame}')

    def odom_base(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, Time())
        except Exception as error:   # TF aún no disponible
            self.get_logger().warn(str(error), throttle_duration_sec=2.0)
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (t.transform.translation.x, t.transform.translation.y, yaw)

    def corregir_altura(self, x, y):
        """Pasa de la altura supuesta por la cámara a la altura real."""
        if self.h_real < 0.0:
            return x, y
        cx, cy, cz = self.camara
        f = (cz - self.h_real) / (cz - self.h_pub)
        return cx + (x - cx) * f, cy + (y - cy) * f

    def recibir(self, msg):
        d = json.loads(msg.data)
        if None in (d.get('x'), d.get('y'), d.get('yaw')):
            return
        odom_base = self.odom_base()
        if odom_base is None:
            return

        ax, ay = self.corregir_altura(d['x'], d['y'])
        rumbo = normalizar(d['yaw'] + self.offset)
        c, s = math.cos(rumbo), math.sin(rumbo)
        mx, my = self.marcador
        map_base = (ax - (c * mx - s * my),
                    ay - (s * mx + c * my),
                    rumbo)
        nuevo = componer(map_base, invertir(odom_base))

        if self.map_odom is None:
            self.map_odom = nuevo
            self.get_logger().info(
                f'Primera pose: base en ({map_base[0]:.2f}, '
                f'{map_base[1]:.2f}, {math.degrees(rumbo):.0f}°)')
            return

        a = self.alpha
        x0, y0, t0 = self.map_odom
        self.map_odom = (x0 + a * (nuevo[0] - x0),
                         y0 + a * (nuevo[1] - y0),
                         normalizar(t0 + a * normalizar(nuevo[2] - t0)))

    def publicar(self):
        if self.map_odom is None:
            return
        x, y, th = self.map_odom
        t = TransformStamped()
        # Fechada un poco hacia el futuro, como hace AMCL
        t.header.stamp = (self.get_clock().now()
                          + Duration(seconds=0.1)).to_msg()
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.rotation.z = math.sin(th / 2.0)
        t.transform.rotation.w = math.cos(th / 2.0)
        self.tf_pub.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    nodo = LocalizacionCamara()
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
