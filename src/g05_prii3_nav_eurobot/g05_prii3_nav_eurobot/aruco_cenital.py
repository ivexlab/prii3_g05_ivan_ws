"""
PBI 4.1 - Un topic por ArUco con la cámara cenital (Sprint 4, Ej2).

Detecta marcadores DICT_4X4_100 en la imagen de la cámara cenital y publica
cada uno en su propio topic:

    /overhead_camera/aruco_<ID>    (std_msgs/String, JSON)

con el MISMO formato que la cámara cenital del laboratorio I3L7, para que el
resto de nodos (localización para Nav2, PBI 4.3) funcionen igual en simulación y en
el robot real:

    {"id": 52, "x": 1.51, "y": 0.99, "yaw": 2.61, "u": 640.2, "v": 360.8}

  - u, v : centro del marcador en la imagen (píxeles).
  - x, y : posición en el tablero (m), origen en la esquina inferior izquierda.
  - yaw  : orientación del eje x del marcador en el tablero (rad).

x, y y yaw se calculan con una homografía imagen -> suelo obtenida de los
cuatro ArUco del tablero (20-23), cuyas posiciones se conocen. Para los ArUco
de los robots (51-59), que están a una altura h sobre el suelo, se corrige el
paralaje con la posición de la cámara: el punto real está en el mismo rayo de
la cámara, a una fracción (H - h) / H del camino hasta el suelo.

Fuente de imagen:
  - source:=topic -> un topic sensor_msgs/Image (Gazebo: /overhead_camera/image_raw).
  - source:=usb   -> una cámara USB con OpenCV (demostración del PBI 4.1).

Si un ArUco deja de verse durante `timeout` segundos se destruye su publisher:
el topic deja de actualizarse y desaparece de `ros2 topic list`.

Imagen de depuración en /overhead_camera/aruco_debug: centro de cada marcador
y, para los robots, una flecha hacia el frente del robot.

AVISO: en el laboratorio I3L7 (ROS_DOMAIN_ID=28) la cámara del laboratorio ya
publica en /overhead_camera/*. Ejecuta este nodo con otro ROS_DOMAIN_ID o con
otro `topic_prefix` para no interferir.
"""

import json
import math

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

# Posición (m) del centro de los ArUco del tablero Eurobot
TABLERO = {20: (0.6, 1.4), 21: (2.4, 1.4), 22: (0.6, 0.6), 23: (2.4, 0.6)}


def crear_detector():
    """Detector DICT_4X4_100 compatible con OpenCV 4.6 y 4.7+."""
    diccionario = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        detector = cv2.aruco.ArucoDetector(
            diccionario, cv2.aruco.DetectorParameters())
        return detector.detectMarkers
    parametros = cv2.aruco.DetectorParameters_create()
    return lambda img: cv2.aruco.detectMarkers(
        img, diccionario, parameters=parametros)


def aplicar_h(h, punto):
    """Transforma un punto (u, v) con la homografía h."""
    p = h @ np.array([punto[0], punto[1], 1.0])
    return p[:2] / p[2]


class ArucoCenital(Node):
    def __init__(self):
        super().__init__('aruco_cenital')

        self.declare_parameter('source', 'topic')        # topic | usb
        self.declare_parameter('image_topic', '/overhead_camera/image_raw')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('rate', 10.0)              # solo usb
        self.declare_parameter('topic_prefix', '/overhead_camera')
        self.declare_parameter('robot_ids', list(range(51, 60)))
        self.declare_parameter('robot_height', 0.16)      # m (simulación)
        # Posición de la cámara en el tablero (m). Simulación: eurobot.world
        self.declare_parameter('camera_position', [1.563, 2.014, 1.520])
        # Frente del robot respecto al eje x del marcador (simulación: -x)
        self.declare_parameter('front_offset', math.pi)
        self.declare_parameter('timeout', 1.0)            # s sin verlo

        self.prefijo = self.get_parameter('topic_prefix').value.rstrip('/')
        self.robots = set(self.get_parameter('robot_ids').value)
        self.altura = float(self.get_parameter('robot_height').value)
        self.camara = [float(v) for v in
                       self.get_parameter('camera_position').value]
        self.offset = float(self.get_parameter('front_offset').value)
        self.timeout = float(self.get_parameter('timeout').value)

        self.detectar = crear_detector()
        self.h = None          # homografía imagen -> suelo (m)
        self.h_inv = None
        self.pubs = {}         # id -> publisher
        self.visto = {}        # id -> último instante detectado (s)

        self.pub_debug = self.create_publisher(
            Image, self.prefijo + '/aruco_debug', 1)

        fuente = self.get_parameter('source').value
        if fuente == 'usb':
            indice = self.get_parameter('camera_index').value
            self.cap = cv2.VideoCapture(indice)
            if not self.cap.isOpened():
                raise RuntimeError(f'No se puede abrir la cámara {indice}')
            rate = float(self.get_parameter('rate').value)
            self.create_timer(1.0 / rate, self.leer_usb)
            self.get_logger().info(f'Fuente: cámara USB {indice}')
        else:
            self.cap = None
            topic = self.get_parameter('image_topic').value
            self.create_subscription(Image, topic, self.recibir_imagen, 1)
            self.get_logger().info(f'Fuente: topic {topic}')

        self.create_timer(0.2, self.limpiar)
        self.get_logger().info(
            f'Publicando cada ArUco en {self.prefijo}/aruco_<ID>')

    # ---------- entrada de imagen ----------

    def leer_usb(self):
        ok, frame = self.cap.read()
        if ok:
            self.procesar(frame)

    def recibir_imagen(self, msg):
        datos = np.frombuffer(msg.data, dtype=np.uint8)
        frame = datos.reshape(msg.height, msg.step)[:, :msg.width * 3]
        frame = frame.reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        else:
            frame = frame.copy()
        self.procesar(frame)

    # ---------- detección ----------

    def actualizar_homografia(self, centros):
        """Recalcula la homografía si se ven los cuatro ArUco del tablero."""
        if not all(i in centros for i in TABLERO):
            return
        origen = np.array([centros[i] for i in TABLERO], dtype=np.float32)
        destino = np.array([TABLERO[i] for i in TABLERO], dtype=np.float32)
        h, _ = cv2.findHomography(origen, destino)
        if h is not None:
            if self.h is None:
                self.get_logger().info('Homografía del tablero calculada')
            self.h = h
            self.h_inv = np.linalg.inv(h)

    def corregir_altura(self, punto):
        """Punto del suelo -> punto real a robot_height (mismo rayo)."""
        cx, cy, cz = self.camara
        f = (cz - self.altura) / cz
        return (cx + (punto[0] - cx) * f, cy + (punto[1] - cy) * f)

    def procesar(self, frame):
        gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        esquinas, ids, _ = self.detectar(gris)
        ahora = self.get_clock().now().nanoseconds * 1e-9

        detectados = {}
        if ids is not None:
            for c, i in zip(esquinas, ids.flatten()):
                pts = c.reshape(4, 2)
                detectados[int(i)] = pts
            cv2.aruco.drawDetectedMarkers(frame, esquinas, ids)

        self.actualizar_homografia(
            {i: p.mean(axis=0) for i, p in detectados.items()})

        for i, pts in sorted(detectados.items()):
            u, v = pts.mean(axis=0)
            info = {'id': i, 'x': None, 'y': None, 'yaw': None,
                    'u': round(float(u), 1), 'v': round(float(v), 1)}

            if self.h is not None:
                suelo = aplicar_h(self.h, (u, v))
                # Eje x del marcador: esquina 0 (sup. izq.) -> esquina 1
                p0 = aplicar_h(self.h, pts[0])
                p1 = aplicar_h(self.h, pts[1])
                yaw = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
                x, y = suelo
                if i in self.robots:
                    x, y = self.corregir_altura(suelo)
                    self.dibujar_frente(frame, (u, v), suelo, yaw)
                info.update(x=round(float(x), 3), y=round(float(y), 3),
                            yaw=round(yaw, 3))

            cv2.circle(frame, (int(u), int(v)), 5, (0, 0, 255), -1)
            self.publicar(i, info)
            self.visto[i] = ahora

        self.publicar_debug(frame)

    def dibujar_frente(self, frame, centro_px, suelo, yaw):
        """Flecha desde el centro del ArUco hacia el frente del robot."""
        ang = yaw + self.offset
        punta = (suelo[0] + 0.15 * math.cos(ang),
                 suelo[1] + 0.15 * math.sin(ang))
        pu, pv = aplicar_h(self.h_inv, punta)
        cv2.arrowedLine(frame, (int(centro_px[0]), int(centro_px[1])),
                        (int(pu), int(pv)), (0, 255, 0), 3, tipLength=0.3)

    # ---------- publicación ----------

    def publicar(self, i, info):
        if i not in self.pubs:
            topic = f'{self.prefijo}/aruco_{i}'
            self.pubs[i] = self.create_publisher(String, topic, 10)
            self.get_logger().info(f'ArUco {i} detectado -> {topic}')
        msg = String()
        msg.data = json.dumps(info)
        self.pubs[i].publish(msg)

    def limpiar(self):
        """Elimina el topic de los ArUco que ya no se detectan."""
        ahora = self.get_clock().now().nanoseconds * 1e-9
        for i in list(self.pubs):
            if ahora - self.visto.get(i, 0.0) > self.timeout:
                self.destroy_publisher(self.pubs.pop(i))
                self.get_logger().info(f'ArUco {i} perdido: topic eliminado')

    def publicar_debug(self, frame):
        img = Image()
        img.header.stamp = self.get_clock().now().to_msg()
        img.header.frame_id = 'overhead_camera'
        img.height, img.width = frame.shape[:2]
        img.encoding = 'bgr8'
        img.step = img.width * 3
        img.data = frame.tobytes()
        self.pub_debug.publish(img)

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    nodo = ArucoCenital()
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
