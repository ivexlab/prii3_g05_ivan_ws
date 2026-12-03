"""
PBI 3.1 - Publicación de id y coordenadas de ArUcos con cámara cenital.

Lee la cámara USB con OpenCV, detecta marcadores DICT_4X4_100 y publica
en un topic propio (std_msgs/String, formato JSON) el id y las coordenadas
de TODOS los marcadores detectados en cada fotograma.

- Siempre publica coordenadas en píxeles (centro del marcador).
- Si se indica un fichero de calibración (.yml/.yaml), publica además la
  posición 3D del marcador respecto a la cámara (metros).
- Si no se detecta nada, publica una lista vacía: así se ve con
  `ros2 topic echo` que los ArUcos desaparecen.
- Publica además la imagen con los marcadores dibujados en <topic>/debug
  (verla con: ros2 run rqt_image_view rqt_image_view /g05/arucos/debug).
"""

import json

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


def cargar_calibracion(ruta):
    """Devuelve (camera_matrix, dist_coeffs) desde un .yml de ROS u OpenCV."""
    with open(ruta, 'r') as f:
        texto = f.read()

    if texto.lstrip().startswith('%YAML:1.0'):
        # Formato OpenCV (cv2.FileStorage)
        fs = cv2.FileStorage(ruta, cv2.FILE_STORAGE_READ)
        k = fs.getNode('camera_matrix').mat()
        d = fs.getNode('distortion_coefficients').mat()
        fs.release()
    else:
        # Formato de camera_calibration de ROS
        datos = yaml.safe_load(texto)
        k = np.array(datos['camera_matrix']['data'], dtype=np.float64)
        k = k.reshape(3, 3)
        d = np.array(datos['distortion_coefficients']['data'],
                     dtype=np.float64)

    if k is None or d is None:
        raise ValueError('No se encontraron camera_matrix / '
                         'distortion_coefficients en ' + ruta)
    return k, d.reshape(-1, 1)


class ArucoPublisher(Node):
    def __init__(self):
        super().__init__('aruco_publisher')

        self.declare_parameter('camera_index', 0)
        self.declare_parameter('topic', '/g05/arucos')
        self.declare_parameter('rate', 10.0)
        self.declare_parameter('show_window', False)
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('marker_length', 0.10)  # metros

        indice = self.get_parameter('camera_index').value
        topic = self.get_parameter('topic').value
        rate = self.get_parameter('rate').value
        self.mostrar = self.get_parameter('show_window').value
        calib = self.get_parameter('calibration_file').value
        self.lado = self.get_parameter('marker_length').value

        self.cap = cv2.VideoCapture(indice)
        if not self.cap.isOpened():
            raise RuntimeError(f'No se puede abrir la cámara {indice}')

        # Detector compatible con OpenCV 4.6 (Ubuntu) y 4.7+
        diccionario = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_100)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            detector = cv2.aruco.ArucoDetector(
                diccionario, cv2.aruco.DetectorParameters())
            self.detectar = detector.detectMarkers
        else:
            parametros = cv2.aruco.DetectorParameters_create()
            self.detectar = lambda img: cv2.aruco.detectMarkers(
                img, diccionario, parameters=parametros)

        self.k = None
        self.d = None
        if calib:
            self.k, self.d = cargar_calibracion(calib)
            self.get_logger().info(f'Calibración cargada: {calib}')
        else:
            self.get_logger().warn(
                'Sin calibración: solo se publican coordenadas en píxeles.')

        # Esquinas del marcador en su propio marco (orden de OpenCV)
        m = self.lado / 2.0
        self.puntos_obj = np.array([[-m, m, 0], [m, m, 0],
                                    [m, -m, 0], [-m, -m, 0]],
                                   dtype=np.float32)

        self.pub = self.create_publisher(String, topic, 10)
        self.pub_debug = self.create_publisher(Image, topic + '/debug', 1)
        self.create_timer(1.0 / rate, self.bucle)
        self.get_logger().info(f'Publicando ArUcos DICT_4X4_100 en {topic}')

    def bucle(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('Fotograma no recibido',
                                   throttle_duration_sec=2.0)
            return

        gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        esquinas, ids, _ = self.detectar(gris)

        marcadores = []
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, esquinas, ids)
            for c, i in zip(esquinas, ids.flatten()):
                pts = c.reshape(4, 2)
                cx, cy = pts.mean(axis=0)
                info = {'id': int(i),
                        'px': [round(float(cx), 1), round(float(cy), 1)]}

                if self.k is not None:
                    ok_pnp, rvec, tvec = cv2.solvePnP(
                        self.puntos_obj, pts.astype(np.float32),
                        self.k, self.d, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                    if ok_pnp:
                        info['cam_xyz_m'] = [round(float(v), 3)
                                             for v in tvec.flatten()]
                        cv2.drawFrameAxes(frame, self.k, self.d,
                                          rvec, tvec, self.lado * 0.5)

                marcadores.append(info)

        marcadores.sort(key=lambda x: x['id'])
        msg = String()
        msg.data = json.dumps({
            'stamp': round(self.get_clock().now().nanoseconds * 1e-9, 3),
            'n': len(marcadores),
            'markers': marcadores,
        })
        self.pub.publish(msg)

        img = Image()
        img.header.stamp = self.get_clock().now().to_msg()
        img.header.frame_id = 'camara_cenital'
        img.height, img.width = frame.shape[:2]
        img.encoding = 'bgr8'
        img.step = img.width * 3
        img.data = frame.tobytes()
        self.pub_debug.publish(img)

        # Ventana de OpenCV opcional (puede chocar con el Qt de ROS)
        if self.mostrar:
            cv2.imshow('ArUco cenital (g05)', frame)
            cv2.waitKey(1)

    def destroy_node(self):
        self.cap.release()
        if self.mostrar:
            cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    nodo = ArucoPublisher()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
