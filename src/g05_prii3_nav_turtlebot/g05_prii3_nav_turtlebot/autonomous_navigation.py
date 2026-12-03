"""
PBI 3.4 - Navegación autónoma por el laboratorio F1L3 (simulación).

Secuencia:
  1. El robot parte del pasillo (pose inicial).
  2. Se aproxima a la puerta del laboratorio (pose intermedia).
  3. Lee con la cámara el código ArUco de la puerta (DICT_4X4_100).
  4. Según el id leído, navega a una de tres poses finales del laboratorio.

    id 5  -> destino 1    id 6  -> destino 2    id 17 -> destino 3

Necesita un TurtleBot3 con cámara (waffle_pi): topic /camera/image_raw.
Coordenadas en el marco 'map' (= coordenadas de Gazebo del mundo F1L3).
"""

import math
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def imagen_a_gris(msg):
    """Convierte sensor_msgs/Image a escala de grises (sin cv_bridge)."""
    canales = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}
    n = canales.get(msg.encoding)
    if n is None:
        return None
    datos = np.frombuffer(msg.data, dtype=np.uint8).reshape(
        msg.height, msg.step)[:, :msg.width * n]
    if n == 1:
        return datos.copy()
    img = datos.reshape(msg.height, msg.width, n)
    codigo = {'rgb8': cv2.COLOR_RGB2GRAY, 'bgr8': cv2.COLOR_BGR2GRAY,
              'rgba8': cv2.COLOR_RGBA2GRAY,
              'bgra8': cv2.COLOR_BGRA2GRAY}[msg.encoding]
    return cv2.cvtColor(img, codigo)


def crear_detector():
    """Detector ArUco compatible con OpenCV 4.6 (Ubuntu) y 4.7+/5.x."""
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        det = cv2.aruco.ArucoDetector(dic, cv2.aruco.DetectorParameters())
        return det.detectMarkers
    params = cv2.aruco.DetectorParameters_create()
    return lambda img: cv2.aruco.detectMarkers(img, dic, parameters=params)


class AutonomousNavigation(BasicNavigator):
    def __init__(self):
        super().__init__(node_name='autonomous_navigation')

        self.declare_parameter('inicio', [-2.0, -5.6, 0.0])
        self.declare_parameter('puerta', [1.21, -4.8, math.pi / 2])
        self.declare_parameter('ids', [5, 6, 17])
        self.declare_parameter('destinos_x', [-2.0, -2.5, 1.5])
        self.declare_parameter('destinos_y', [1.5, 4.35, 7.5])
        self.declare_parameter('destinos_yaw', [math.pi / 2, math.pi, 0.0])
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('tiempo_busqueda', 20.0)
        self.declare_parameter('lecturas_necesarias', 5)
        self.declare_parameter('show_window', False)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.inicio = list(g('inicio'))
        self.puerta = list(g('puerta'))
        self.destinos = {
            int(i): (x, y, yaw) for i, x, y, yaw in zip(
                g('ids'), g('destinos_x'), g('destinos_y'),
                g('destinos_yaw'))}
        self.tiempo_busqueda = g('tiempo_busqueda')
        self.lecturas_necesarias = g('lecturas_necesarias')
        self.mostrar = g('show_window')

        self.detectar = crear_detector()
        self.buscando = False
        self.ultimo_id = None
        self.repeticiones = 0
        self.id_confirmado = None
        self.imagenes = 0

        self.create_subscription(Image, g('camera_topic'), self.imagen_cb,
                                 qos_profile_sensor_data)
        self.pub_debug = self.create_publisher(Image, '/aruco/debug', 1)

    # ------------------------------------------------------------- utilidades
    def pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.orientation.w = math.cos(yaw / 2.0)
        return p

    def navegar(self, nombre, x, y, yaw):
        self.get_logger().info(f'Navegando a {nombre} ({x:.2f}, {y:.2f})')
        self.goToPose(self.pose(x, y, yaw))
        i = 0
        while not self.isTaskComplete():
            i += 1
            fb = self.getFeedback()
            if fb and i % 20 == 0:
                self.get_logger().info(
                    f'  [{nombre}] distancia restante: '
                    f'{fb.distance_remaining:.2f} m')
        ok = self.getResult() == TaskResult.SUCCEEDED
        if ok:
            self.get_logger().info(f'Llegado a {nombre}.')
        else:
            self.get_logger().error(f'No se ha podido llegar a {nombre}.')
        return ok

    # ----------------------------------------------------------------- cámara
    def imagen_cb(self, msg):
        if not self.buscando:
            return
        self.imagenes += 1
        try:
            self.procesar_imagen(msg)
        except Exception as e:  # nunca tirar el nodo por un fallo de imagen
            self.get_logger().error(f'Error procesando imagen: {e}',
                                    throttle_duration_sec=5.0)

    def mostrar_imagen(self, vista):
        # Imagen con la detección: visible en RViz (Add > Image > /aruco/debug)
        out = Image()
        out.header.frame_id = 'camera_rgb_optical_frame'
        out.header.stamp = self.get_clock().now().to_msg()
        out.height, out.width = vista.shape[:2]
        out.encoding = 'bgr8'
        out.step = out.width * 3
        out.data = vista.tobytes()
        self.pub_debug.publish(out)

        if self.mostrar:
            try:
                cv2.imshow('Camara robot - ArUco (g05)', vista)
                cv2.waitKey(1)
            except cv2.error:
                self.mostrar = False
                self.get_logger().warn(
                    'Este OpenCV no puede abrir ventanas. Mira la imagen en '
                    'RViz: Add > By topic > /aruco/debug > Image.')

    def procesar_imagen(self, msg):
        gris = imagen_a_gris(msg)
        if gris is None:
            self.get_logger().warn(f'Codificación no soportada: {msg.encoding}',
                                   throttle_duration_sec=5.0)
            return

        esquinas, ids, _ = self.detectar(gris)
        if ids is None:
            # Por si la textura se ve en espejo desde este lado
            espejo = cv2.flip(gris, 1)
            esquinas, ids, _ = self.detectar(espejo)
            if ids is not None:
                gris = espejo

        validos = []
        if ids is not None:
            validos = [int(i) for i in ids.flatten() if int(i) in self.destinos]

        if validos:
            actual = validos[0]
            if actual == self.ultimo_id:
                self.repeticiones += 1
            else:
                self.ultimo_id, self.repeticiones = actual, 1
            if self.repeticiones >= self.lecturas_necesarias:
                self.id_confirmado = actual

        vista = cv2.cvtColor(gris, cv2.COLOR_GRAY2BGR)
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(vista, esquinas, ids)
        self.mostrar_imagen(vista)

    def leer_aruco(self):
        self.get_logger().info('En la puerta. Buscando código ArUco...')
        self.buscando = True
        self.id_confirmado = None
        self.ultimo_id, self.repeticiones = None, 0
        self.imagenes = 0
        inicio = time.monotonic()
        limite = inicio + self.tiempo_busqueda
        siguiente_aviso = inicio + 2.0
        while (rclpy.ok() and self.id_confirmado is None
               and time.monotonic() < limite):
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() >= siguiente_aviso:
                siguiente_aviso += 2.0
                if self.imagenes == 0:
                    self.get_logger().warn(
                        'No llegan imágenes de la cámara '
                        f'({self.get_parameter("camera_topic").value}).')
                else:
                    self.get_logger().info(
                        f'  buscando... {self.imagenes} imágenes, '
                        f'última lectura: {self.ultimo_id}')
        self.buscando = False
        return self.id_confirmado

    # --------------------------------------------------------------- misión
    def ejecutar(self):
        self.setInitialPose(self.pose(*self.inicio))
        self.get_logger().info('Esperando a que Nav2 esté activo...')
        self.waitUntilNav2Active(localizer='amcl')

        if not self.navegar('la puerta del laboratorio', *self.puerta):
            return

        marca = self.leer_aruco()
        if marca is None:
            self.get_logger().error(
                f'No se ha leído ningún ArUco válido {list(self.destinos)} '
                f'en {self.tiempo_busqueda:.0f} s. Fin de la misión.')
            return

        x, y, yaw = self.destinos[marca]
        self.get_logger().info(f'ArUco id {marca} detectado -> destino '
                               f'({x:.2f}, {y:.2f})')
        if self.navegar(f'destino del ArUco {marca}', x, y, yaw):
            self.get_logger().info('Misión completada.')


def main(args=None):
    rclpy.init(args=args)
    nodo = AutonomousNavigation()
    try:
        nodo.ejecutar()
    except KeyboardInterrupt:
        pass
    finally:
        if nodo.mostrar:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
