# Proyecto PRII 3 — Robots Inteligentes

Workspace personal de ROS 2 para la asignatura Proyecto RII 3,
grupo 05.

Incluye el trabajo de Sprint 1, las actividades preparatorias
con TurtleBot3, Gazebo y LIDAR, los comportamientos de simulación
desarrollados para Sprint 2, la implementación en el Jetbot real
y la parte de simulación del Sprint 3 (ArUco, mapas y navegación).

## Estado actual

- Sprint 1: dibujo del `0` en turtlesim.
- Simulación TurtleBot3: movimiento autónomo, parada ante obstáculos
  y esquiva de la caja de prueba.
- Visión ArUco: detector experimental ejecutado desde el portátil.
- Jetbot: dibujo del `0` implementado y probado en el robot real,
  con ejecución mediante `launch`, servicios de control y parada
  ante obstáculos mediante LIDAR.
- Calibración y demostración de cámara/ArUco del equipo: consultar
  el material preparado por el compañero responsable.
- Sprint 3 (simulación): publicación de ArUcos en un topic, navegación
  guiada, predefinida y autónoma con ArUco por el laboratorio F1L3.
- Sprint 3 (robot real): pendiente.
- Sprint 4: navegación por odometría a los ArUco del tablero Eurobot
  (simulación y Jetbot), un topic por ArUco de la cámara cenital y
  navegación guiada por la cámara cenital (simulación; robot real por
  validar).

## Entorno utilizado

- Ubuntu 24.04 LTS.
- ROS 2 Jazzy Jalisco en el portátil.
- ROS 2 Humble en el Jetbot (Jetson Orin).
- Python 3.
- Shell: zsh en el portátil y bash en el Jetbot.
- Gazebo Sim (Harmonic) para las pruebas de TurtleBot3.

> El enunciado del Sprint 1 indica Ubuntu 22.04 y ROS 2 Humble.
> Este workspace se ha desarrollado y probado en Ubuntu 24.04
> con ROS 2 Jazzy. La parte del Jetbot se ha probado con ROS 2 Humble
> sobre una Jetson Orin.

## Descargar el workspace

```zsh
cd ~/Documents
git clone https://github.com/ivexlab/prii3_g05_ivan_ws.git proy3
cd proy3
```

Si ya tienes una carpeta `proy3`, clona el repositorio con otro nombre
y adapta las rutas siguientes.

## Dependencias

Se requiere una instalación funcional de ROS 2 Jazzy.

```zsh
sudo apt update
sudo apt install \
  git \
  tree \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-opencv \
  ros-jazzy-turtlesim \
  ros-jazzy-turtlebot3 \
  ros-jazzy-turtlebot3-gazebo \
  ros-jazzy-turtlebot3-teleop \
  ros-jazzy-rviz2 \
  ros-jazzy-rqt-publisher \
  ros-jazzy-rqt-reconfigure \
  ros-jazzy-rqt-image-view \
  ros-jazzy-turtlebot3-navigation2 \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander \
  python3-yaml
```

Cargar ROS 2 en cada terminal zsh:

```zsh
source /opt/ros/jazzy/setup.zsh
```

Resolver las dependencias ROS del workspace:

```zsh
cd ~/Documents/proy3
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
```

Si `rosdep` todavía no está inicializado:

```zsh
sudo rosdep init
rosdep update
```

## Compilar el workspace

```zsh
cd ~/Documents/proy3
source /opt/ros/jazzy/setup.zsh
colcon build --symlink-install
source install/setup.zsh
```

En cada terminal nueva desde la que vayas a ejecutar paquetes:

```zsh
source /opt/ros/jazzy/setup.zsh
source ~/Documents/proy3/install/setup.zsh
```

## Organización del código

```text
src/
├── g05_prii3_turtlesim/
│   ├── launch/
│   │   └── dibujar_cero.launch.py
│   └── g05_prii3_turtlesim/
│       └── dibujar_0.py
│
├── g05_prii3_move_turtlebot/
│   ├── launch/
│   │   ├── draw_number.launch.py
│   │   ├── evitar_colision.launch.py
│   │   ├── collision_avoidance.launch.py
│   │   └── obstacle_avoidance.launch.py
│   ├── models/
│   │   └── cubo.sdf
│   └── g05_prii3_move_turtlebot/
│       ├── draw_number.py
│       ├── laser_filter.py
│       ├── evitar_colision.py
│       ├── collision_avoidance.py
│       └── obstacle_avoidance.py
│
├── g05_prii3_move_jetbot/
│   ├── launch/
│   │   └── draw_number.launch.py
│   └── g05_prii3_move_jetbot/
│       └── draw_number.py
│
├── g05_prii3_vision/
│   ├── launch/
│   │   └── aruco_cenital.launch.py
│   └── g05_prii3_vision/
│       ├── detectar_aruco.py
│       └── aruco_publisher.py
│
├── g05_prii3_nav_turtlebot/
│   ├── launch/
│   │   ├── simulacion_f1l3.launch.py
│   │   ├── navegacion_guiada.launch.py
│   │   ├── navegacion_predefinida.launch.py
│   │   └── navegacion_autonoma.launch.py
│   ├── g05_prii3_nav_turtlebot/
│   │   ├── initial_pose.py
│   │   ├── predefined_navigation.py
│   │   └── autonomous_navigation.py
│   ├── worlds/
│   │   └── f1l3.world
│   ├── models/
│   │   └── aruco_5/, aruco_6/, aruco_17/
│   └── maps/
│       └── mapa_f1l3_gazebo.pgm / .yaml
│
└── g05_prii3_nav_jetbot/
    └── (pendiente: parte real del Sprint 3)

docs/
└── sprint3/
    ├── f1l3_planta.png
    └── ejercicios/
```

La estructura muestra los archivos principales; cada paquete incluye
también sus archivos de configuración ROS, como `package.xml`
y `setup.py`. La carpeta `docs/` contiene material de apoyo para la
memoria y la presentación.

Para ver la estructura real:

```zsh
tree src
```

## Sprint 1 — Dibujo del 0 en turtlesim

### Ejecutar

```zsh
ros2 launch g05_prii3_turtlesim dibujar_cero.launch.py
```

El nodo mueve la tortuga mediante una secuencia de avances y giros
controlados por tiempo para dibujar el `0`.

### Servicios

Ejecutar desde otra terminal con el entorno cargado.

Pausar:

```zsh
ros2 service call /pausar_reanudar_cero std_srvs/srv/SetBool "{data: true}"
```

Reanudar:

```zsh
ros2 service call /pausar_reanudar_cero std_srvs/srv/SetBool "{data: false}"
```

Reiniciar:

```zsh
ros2 service call /reiniciar_cero std_srvs/srv/Empty "{}"
```

## Actividades preparatorias — TurtleBot3, Gazebo y LIDAR

Estas actividades sirvieron para familiarizarse con los mundos,
el control por velocidad, RViz y los datos del láser.

No ejecutar dos controladores de movimiento al mismo tiempo:
varios nodos publicando en `/cmd_vel` pueden competir por el control.
Cerrar cada simulación con `Ctrl+C` antes de iniciar otra.

### Movimiento autónomo de prueba

```zsh
ros2 launch g05_prii3_move_turtlebot draw_number.launch.py
```

El robot sigue una trayectoria rectangular que representa el `0`.
La trayectoria se controla por tiempos y es aproximada; no se dibuja
una línea en el suelo.

Servicios de este nodo:

```zsh
# Pausar
ros2 service call /pausar_dibujo std_srvs/srv/SetBool "{data: true}"

# Reanudar
ros2 service call /pausar_dibujo std_srvs/srv/SetBool "{data: false}"

# Reiniciar la secuencia desde la posición actual
ros2 service call /reiniciar_dibujo std_srvs/srv/Empty "{}"
```

### Visualizar el LIDAR y TF en RViz

Iniciar el mundo TurtleBot3:

```zsh
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

En otra terminal:

```zsh
ros2 run rviz2 rviz2 --ros-args -p use_sim_time:=true
```

En RViz, establecer `base_footprint` como `Fixed Frame` y añadir
las visualizaciones `TF` y `LaserScan` sobre `/scan`.

Consultar el tipo y los datos del láser:

```zsh
ros2 topic type /scan
ros2 interface show sensor_msgs/msg/LaserScan
ros2 topic echo /scan --once
```

### Filtrar el LIDAR

Con la simulación iniciada:

```zsh
ros2 run g05_prii3_move_turtlebot laser_filter
```

El nodo se suscribe a `/scan` y publica el resultado en
`/filtered_scan`. En RViz, añade una visualización `LaserScan`
para `/filtered_scan`.

Parámetros disponibles:

- `laser_angle`: apertura angular conservada, en grados, centrada
  en la dirección frontal del sensor.
- `distance`: distancia máxima conservada, en metros.

Ejemplo:

```zsh
ros2 param set /lidar_filter laser_angle 90.0
ros2 param set /lidar_filter distance 2.0
```

Restaurar el sector completo y una distancia de 5 m:

```zsh
ros2 param set /lidar_filter laser_angle 360.0
ros2 param set /lidar_filter distance 5.0
```

La interfaz de parámetros puede abrirse con:

```zsh
ros2 run rqt_reconfigure rqt_reconfigure
```

El filtro solo procesa y publica datos del LIDAR; no controla
el movimiento del robot.

## Sprint 2 — Comportamientos TurtleBot3 en simulación

Las siguientes pruebas se han ejecutado en Gazebo con Waffle.
La esquiva está configurada para el cubo y el mundo de la demostración;
no es un planificador general para cualquier obstáculo.

### `draw_number`: trayectoria autónoma

```zsh
ros2 launch g05_prii3_move_turtlebot draw_number.launch.py
```

Inicia TurtleBot3 en un mundo vacío y ejecuta la trayectoria del `0`.
Usa mensajes `geometry_msgs/msg/TwistStamped` en `/cmd_vel`.

Los servicios de pausa, reanudación y reinicio se muestran en
«Movimiento autónomo de prueba».

### `collision_avoidance`: parar y continuar

```zsh
ros2 launch g05_prii3_move_turtlebot collision_avoidance.launch.py
```

El nodo combina la trayectoria con la lectura del LIDAR. Se detiene
si detecta un obstáculo en el sector frontal y continúa el movimiento
cuando el camino vuelve a estar libre.

El launch añade y retira automáticamente el cubo de prueba. Para repetir
la demostración desde el inicio, cerrar el launch con `Ctrl+C` y
ejecutarlo de nuevo. El servicio de reinicio de la secuencia no vuelve
a lanzar el proceso ni recrea el cubo.

### `obstacle_avoidance`: rodear el cubo

```zsh
ros2 launch g05_prii3_move_turtlebot obstacle_avoidance.launch.py
```

El nodo utiliza `/scan` para detectar el cubo y `/odom` para obtener
la posición estimada del robot. En la demostración se desvía por el
lado izquierdo y recupera el recorrido del `0`.

La maniobra está preparada para la caja y las coordenadas de este
escenario. No debe interpretarse como una solución general para
entornos desconocidos ni como un sistema de seguridad para un robot real.

### Tópicos de TurtleBot3

| Tópico | Tipo | Función |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Comandos de velocidad en esta instalación |
| `/scan` | `sensor_msgs/msg/LaserScan` | Lecturas originales del LIDAR |
| `/filtered_scan` | `sensor_msgs/msg/LaserScan` | Lecturas procesadas por `laser_filter` |
| `/odom` | `nav_msgs/msg/Odometry` | Posición y velocidad estimadas |

## Sprint 2 — Dibujo del 0 en Jetbot real

Esta implementación se ha desarrollado y probado en el Jetbot real
con ROS 2 Humble. El robot dibuja un `0` mediante una secuencia de
avances y giros controlados por velocidad y tiempo.

### Ejecución en el Jetbot

Conectarse al Jetbot por SSH y ejecutar:

```bash
cd ~/prii3_ivan_ws

source /opt/ros/humble/setup.bash
source /home/jetbot/jetbot_ws/install/setup.bash
source ~/prii3_ivan_ws/install/local_setup.bash

ros2 launch g05_prii3_move_jetbot draw_number.launch.py
```

El launch inicia:

- El controlador del Jetbot.
- El filtro EKF.
- El LIDAR RPLIDAR.
- Las transformaciones necesarias.
- El nodo `draw_number_jetbot`.

El robot comienza pausado y no se mueve hasta recibir la orden
de reanudación mediante el servicio correspondiente.

### Servicios

En otra terminal del Jetbot:

```bash
source /opt/ros/humble/setup.bash
source /home/jetbot/jetbot_ws/install/setup.bash
source ~/prii3_ivan_ws/install/local_setup.bash
```

Reiniciar la secuencia:

```bash
ros2 service call /jetbot/reiniciar_dibujo std_srvs/srv/Empty "{}"
```

Reanudar:

```bash
ros2 service call /jetbot/pausar_dibujo std_srvs/srv/SetBool "{data: false}"
```

Pausar:

```bash
ros2 service call /jetbot/pausar_dibujo std_srvs/srv/SetBool "{data: true}"
```

El reinicio vuelve al primer movimiento desde la posición y orientación
actuales; no devuelve físicamente el robot al punto de partida.

### Comportamiento

- Velocidad lineal de avance: `0.15 m/s`.
- Velocidad angular en los giros: `0.8 rad/s`.
- Los giros están calibrados para realizar aproximadamente 90 grados.
- El robot se detiene automáticamente si detecta un obstáculo frontal
  a menos de `0.35 m` mediante el LIDAR.
- Cuando el obstáculo desaparece, continúa el movimiento desde el paso
  en el que se encontraba.
- Al finalizar el recorrido, se detiene y queda pausado.

### Prueba realizada

Se ha comprobado que el robot:

1. Arranca pausado mediante el launch.
2. Avanza y gira para realizar el recorrido del `0`.
3. Se detiene ante un obstáculo situado delante.
4. Continúa la secuencia al retirar el obstáculo.
5. Se detiene automáticamente al terminar el dibujo.

### Tópicos y servicios del Jetbot

| Elemento | Tipo | Función |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Comandos de velocidad del Jetbot |
| `/scan` | `sensor_msgs/msg/LaserScan` | Lecturas del LIDAR |
| `/jetbot/pausar_dibujo` | `std_srvs/srv/SetBool` | Pausa o reanuda el dibujo |
| `/jetbot/reiniciar_dibujo` | `std_srvs/srv/Empty` | Reinicia la secuencia desde la posición actual |

## Visión — prueba personal de detección ArUco

> El nodo ROS de detección de ArUcos del Sprint 3 (`aruco_publisher`)
> se describe en «Sprint 3 — PBI 3.1».

El script experimental detecta marcadores del diccionario
`DICT_4X4_50` y muestra su ID. También dibuja ejes 3D usando
un modelo de cámara aproximado, ya que esta prueba se ejecuta
con la cámara del portátil sin calibrar.

Por tanto, los ejes y la pose no son una medición calibrada
y no sustituyen la demostración del equipo con la cámara del robot.

### Ejecutar el script

Si se utiliza el entorno virtual de visión creado localmente:

```zsh
source ~/Documents/proy3/.venv-vision/bin/activate

python ~/Documents/proy3/src/g05_prii3_vision/g05_prii3_vision/detectar_aruco.py
```

Pulsar `q` en la ventana para salir.

El entorno virtual `.venv-vision` no se incluye en Git. Su configuración
depende del equipo donde se ejecute.

## Sprint 3 — Visión, mapas y navegación (simulación)

Objetivo: el robot identifica marcadores ArUco, utiliza un mapa del
laboratorio F1L3, estima su posición y navega hasta poses dentro del mapa.

Esta sección cubre la **parte de simulación** (TurtleBot3 en Gazebo).
La parte del robot real (Jetbot) está pendiente y se documentará junto al
paquete `g05_prii3_nav_jetbot`.

### Entorno del Sprint 3

| | |
|---|---|
| Sistema | Ubuntu 24.04 |
| ROS 2 | Jazzy |
| Simulador | Gazebo Harmonic |
| Robot | TurtleBot3 `burger` (PBI 3.2 y 3.3) y `waffle_pi` con cámara (PBI 3.4) |

Las dependencias están incluidas en «Dependencias» y la compilación
es la general del workspace.

### Paquetes del Sprint 3

#### `g05_prii3_nav_turtlebot` (simulación)

```text
g05_prii3_nav_turtlebot/
├── launch/
│   ├── simulacion_f1l3.launch.py         Gazebo + mundo F1L3 + TurtleBot3
│   ├── navegacion_guiada.launch.py       PBI 3.2
│   ├── navegacion_predefinida.launch.py  PBI 3.3
│   └── navegacion_autonoma.launch.py     PBI 3.4
├── g05_prii3_nav_turtlebot/
│   ├── initial_pose.py                   Fija la pose inicial en AMCL
│   ├── predefined_navigation.py          Nodo del PBI 3.3
│   └── autonomous_navigation.py          Nodo del PBI 3.4
├── worlds/f1l3.world                     Mundo F1L3 adaptado a Gazebo Harmonic
├── models/aruco_5, aruco_6, aruco_17     ArUcos DICT_4X4 para Gazebo
└── maps/mapa_f1l3_gazebo.{pgm,yaml}      Mapa del F1L3
```

#### `g05_prii3_nav_jetbot` (robot real)

Paquete creado para el Jetbot. Pendiente de la parte real del sprint.

#### `g05_prii3_vision`

Contiene el nodo `aruco_publisher` del PBI 3.1.

### Mundo y mapa

- El mundo `f1l3.world` proporcionado (Gazebo Classic) se ha adaptado a
  Gazebo Harmonic: plugins de sistema, materiales y spawn del robot desde
  el launch.
- Los ArUcos originales eran `DICT_5X5_100`; se han regenerado en
  `DICT_4X4` (ids 5, 6 y 17), compatibles con `DICT_4X4_50` y
  `DICT_4X4_100`.
- El mapa `mapa_f1l3_gazebo` se ha generado a partir de la geometría de las
  paredes del mundo (resolución 0,05 m). Las coordenadas del mapa coinciden
  con las de Gazebo. El SLAM en simulación (Cartographer y slam_toolbox) no
  produjo un mapa utilizable: el LIDAR del TurtleBot3 tiene un alcance de
  3,5 m y el F1L3 tiene pasillos largos y salas grandes sin referencias.
- Punto de salida del robot (pasillo): `(-2.0, -5.6)`, orientación 0.
- Vista cenital con coordenadas: `docs/sprint3/f1l3_planta.png`.

### PBI 3.1 — ArUcos de la cámara cenital en un topic

Detecta en tiempo real los ArUcos `DICT_4X4_100` con una cámara USB y
publica en `/g05/arucos` (`std_msgs/String`, JSON) el id y las coordenadas
de todos los marcadores detectados.

```zsh
ros2 launch g05_prii3_vision aruco_cenital.launch.py camera_index:=0
```

Comprobación:

```zsh
ros2 topic echo /g05/arucos
ros2 run rqt_image_view rqt_image_view /g05/arucos/debug
```

Formato del mensaje:

```json
{"stamp": 12.3, "n": 2, "markers": [{"id": 5, "px": [149.5, 199.5]}, {"id": 42, "px": [449.5, 299.5]}]}
```

- `px`: centro del marcador en píxeles.
- Con `calibration_file:=<ruta.yml>` y `marker_length:=<lado en m>` se
  publica también `cam_xyz_m`, la posición 3D respecto a la cámara.
- Si un marcador deja de verse, desaparece de la lista (`"n": 0` si no
  hay ninguno).

### PBI 3.2 — Navegación guiada con RViz

```zsh
ros2 launch g05_prii3_nav_turtlebot navegacion_guiada.launch.py
```

Arranca Gazebo, Nav2 con el mapa F1L3, RViz y el nodo `initial_pose`, que
fija la pose inicial automáticamente. Cuando la terminal muestra
`AMCL localizado`, se usa **2D Goal Pose** en RViz para indicar el destino.

### PBI 3.3 — Navegación predefinida

```zsh
ros2 launch g05_prii3_nav_turtlebot navegacion_predefinida.launch.py
```

El nodo `predefined_navigation` (Nav2 Simple Commander) fija la pose
inicial en el pasillo y lleva el robot de forma autónoma hasta un punto
dentro del laboratorio.

| | x | y | yaw |
|---|---|---|---|
| Inicio (pasillo) | -2.0 | -5.6 | 0 |
| Destino (laboratorio) | -2.0 | 1.5 | π/2 |

### PBI 3.4 — Navegación autónoma con ArUco

```zsh
ros2 launch g05_prii3_nav_turtlebot navegacion_autonoma.launch.py aruco_id:=5
ros2 launch g05_prii3_nav_turtlebot navegacion_autonoma.launch.py aruco_id:=6
ros2 launch g05_prii3_nav_turtlebot navegacion_autonoma.launch.py aruco_id:=17
```

El launch usa un TurtleBot3 `waffle_pi` (con cámara) y coloca en la puerta
del laboratorio el ArUco indicado. El nodo `autonomous_navigation`:

1. Parte del pasillo.
2. Navega hasta la puerta del laboratorio `(1.21, -4.8)`, mirando al ArUco.
3. Lee el ArUco con la cámara (`/camera/image_raw`, `DICT_4X4_100`). Lo da
   por válido tras 5 lecturas seguidas del mismo id.
4. Navega al destino asociado:

| ArUco | Destino (x, y) | Zona |
|---|---|---|
| 5 | (-2.0, 1.5) | Zona delantera del laboratorio |
| 6 | (-2.5, 4.35) | Entre la 1.ª y la 2.ª fila de mesas |
| 17 | (1.5, 7.5) | Fondo a la derecha |

La imagen de la cámara con la detección se publica en `/aruco/debug`
(RViz: *Add → By topic → /aruco/debug → Image*).

### Notas

- No se abren ventanas de OpenCV (`cv2.imshow`): en este entorno chocan con
  el Qt de RViz/Gazebo y cierran el proceso. Las imágenes de depuración se
  publican como topics.
- Antes de cada lanzamiento conviene cerrar simulaciones anteriores
  (`pkill -f "gz sim"`, `pkill -f rviz2`) para evitar nodos duplicados.

## Sprint 4 — Tablero Eurobot: odometría y visión

Todo el código de este sprint está en `eurobot_gazebo` (mundo del profesor
portado a Jazzy) y en `g05_prii3_nav_eurobot`; los paquetes de sprints
anteriores no se modifican.

Tablero de 3 × 2 m con origen en la esquina inferior izquierda. ArUco del
tablero: 20 (0.6, 1.4), 21 (2.4, 1.4), 22 (0.6, 0.6), 23 (2.4, 0.6).
ArUco del robot del grupo 05: **52**.

### Demos: un launch por demo

| Demo | Dónde | Comando |
|---|---|---|
| PBI 4.1 — ArUcos de la cámara cenital por USB | Portátil | `ros2 launch g05_prii3_nav_eurobot aruco_cenital_usb.launch.py camera_index:=0` |
| PBI 4.2 — odometría + Nav2 (simulación) | Portátil | `ros2 launch g05_prii3_nav_eurobot odometria_sim.launch.py` |
| PBI 4.3 — cámara cenital (simulación) | Portátil | `ros2 launch g05_prii3_nav_eurobot vision_sim.launch.py` |
| PBI 4.2 — odometría + Nav2 (JetBot) | JetBot | `export ROS_DOMAIN_ID=5` y `ros2 launch g05_prii3_nav_eurobot odometria_jetbot.launch.py` |
| PBI 4.3 — cámara cenital (JetBot) | JetBot | `ros2 launch g05_prii3_nav_eurobot vision_jetbot.launch.py` (fija `ROS_DOMAIN_ID=28`) |

- Simulaciones: los launch fijan `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` para que
  otras simulaciones de la WiFi del laboratorio (mismo `ROS_DOMAIN_ID`) no mezclen su
  `/clock`, `/tf` ni la imagen de la cámara con la nuestra. Las terminales del mismo
  ordenador siguen viendo los topics.
- PBI 4.1: si la torre del I3L7 está publicando, usar otro dominio
  (`export ROS_DOMAIN_ID=5`) para no mezclar los topics.
- PBI 4.2 JetBot: robot en el centro mirando a x = 0 y quieto los primeros 3 s
  (`corregir_giro` mide el sesgo del giróscopo). La ruta empieza a los 20 s.
- PBI 4.3 JetBot: robot en el centro con ~40 cm libres (autocalibración). Sin
  calibrar: `calibrar:=false robot_yaw_offset:=-0.063 marker_offset:=0.008 marker_offset_y:=-0.009`.

En el JetBot, antes de la primera ejecución:

```bash
cd ~/prii3_ivan_ws && git pull
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
colcon build --packages-select eurobot_gazebo g05_prii3_nav_jetbot g05_prii3_nav_eurobot
source install/setup.bash
```

| Fichero (`g05_prii3_nav_eurobot`) | Uso |
|---|---|
| `aruco_cenital.py` | PBI 4.1: un topic por ArUco |
| `navegar_arucos.py` | PBI 4.2: ruta por los ArUco con Nav2 y odometría |
| `vision_tour.py` | PBI 4.3: ruta por los ArUco guiada solo por la cámara cenital |
| `corregir_giro.py` | Resta el sesgo del giróscopo del JetBot (medido al arrancar) |
| `launch/aruco_cenital_usb.launch.py` | PBI 4.1 con la cámara por USB |
| `launch/odometria_sim.launch.py`, `launch/odometria_jetbot.launch.py` | PBI 4.2 en un único launch |
| `launch/vision_sim.launch.py` | PBI 4.3 en simulación (un único launch) |
| `launch/vision_jetbot.launch.py` | PBI 4.3 en el JetBot (driver + `vision_tour` en `/g05`) |
| `localizacion_camara.py`, `navegar_arucos_vision.py` | Alternativa del PBI 4.3 con Nav2 (simulación) |

### Formato de los topics de la cámara cenital

Igual que la cámara del laboratorio I3L7: `/overhead_camera/aruco_<ID>`,
`std_msgs/String` con JSON:

```json
{"id": 52, "x": 1.552, "y": 1.001, "yaw": 0.0, "u": 643.2, "v": 341.0}
```

`u, v` son píxeles; `x, y` (m) y `yaw` (rad) son posiciones en el tablero.
Los nodos de navegación solo leen estos topics, así que funcionan igual en
simulación (los publica `aruco_cenital`) y en el laboratorio (los publica la
cámara del I3L7).

### PBI 4.1 — Un topic por ArUco (`aruco_cenital`)

- Detecta `DICT_4X4_100` y crea `/overhead_camera/aruco_<ID>` al detectar
  cada marcador.
- `x, y, yaw` salen de una homografía imagen → suelo calculada con los cuatro
  ArUco del tablero. A los ArUco de robot (51-59) se les corrige el paralaje
  con la altura del marcador y la posición de la cámara.
- Si un ArUco deja de verse durante 1 s, su topic se elimina (desaparece de
  `ros2 topic list`).
- Imagen de depuración: `/overhead_camera/aruco_debug` (centros y flecha del
  frente del robot).

Con la cámara cenital por USB (demostración del PBI 4.1). **No usar
`ROS_DOMAIN_ID=28` en el I3L7**: ahí la cámara del laboratorio ya publica
esos topics.

```zsh
ros2 run g05_prii3_nav_eurobot aruco_cenital --ros-args -p source:=usb -p camera_index:=0
ros2 topic list | grep overhead_camera
ros2 topic echo /overhead_camera/aruco_20
```

En simulación (imagen de Gazebo):

```zsh
ros2 launch eurobot_gazebo eurobot_world.launch.py aruco:=52
ros2 run g05_prii3_nav_eurobot aruco_cenital
ros2 run rqt_image_view rqt_image_view /overhead_camera/aruco_debug
```

### PBI 4.2 — Navegación guiada por odometría

Nodo `navegar_arucos`: envía objetivos a `/navigate_to_pose` (frame `map`)
en orden 22 → 20 → 21 → 23 → centro y espera el resultado de cada uno. Sin
AMCL: el LIDAR pasa por encima de la valla, así que `map → odom` es fija.

Simulación:

```zsh
ros2 launch eurobot_gazebo eurobot_world.launch.py aruco:=52
ros2 launch eurobot_gazebo navigation.launch.py
ros2 run g05_prii3_nav_eurobot navegar_arucos
```

Jetbot (robot en el centro, mirando a x = 0; encender la placa con el robot
quieto para calibrar el giróscopo):

```bash
ros2 launch g05_prii3_nav_jetbot eurobot_nav.launch.py
ros2 run g05_prii3_nav_eurobot navegar_arucos
```

### PBI 4.3 — Navegación guiada por visión (`vision_tour`)

Nodo portado del repositorio del grupo
([jgarrod3/G05_Proyectos3](https://github.com/jgarrod3/G05_Proyectos3)), donde
funciona en este mismo JetBot. El nodo es el mismo en Jazzy (simulación) y en
Humble (JetBot). Usa **solo** lo que publica la cámara cenital, sin odometría,
mapa ni Nav2:

- Pose del robot: `/overhead_camera/aruco_52`. Objetivos:
  `/overhead_camera/aruco_20..23`. Como son fijos, guarda la media de sus 10
  primeras lecturas y deja de escucharlos (no importa que el robot los tape).
  El centro es el punto medio de los cuatro.
- Control: gira hacia el objetivo y avanza corrigiendo el rumbo, con una
  velocidad mínima de 0,08 m/s (zona muerta de los motores del JetBot). Los
  últimos 10 cm los hace despacio; para a 2 cm o al pasar por el punto más
  cercano, promedia varias lecturas con el robot quieto y corrige si el error
  supera 3 cm (hasta dos veces). Si se pasa, retrocede.
- Si la cámara deja de ver el robot, lo para.
- **Corrección de altura:** la torre sitúa el ArUco del robot como si estuviera
  a 0,45 m; el del JetBot está a **0,19 m**. Sin corregir, la posición sale
  desplazada unos 20 cm. El nodo calcula con los píxeles de los ArUco del
  tablero dónde toca el suelo el rayo y lo corta a la altura real.
- **Autocalibración** (`calibrar:=true`, por defecto): avanza 15 cm, vuelve y
  da una vuelta para medir el giro y el desplazamiento del ArUco respecto al
  centro del robot. Al terminar, el log dice los valores para no repetirla.

Simulación, un único launch (Gazebo + `aruco_cenital` + `vision_tour`):

```zsh
ros2 launch g05_prii3_nav_eurobot vision_sim.launch.py
ros2 launch g05_prii3_nav_eurobot vision_sim.launch.py calibrar:=true   # como en el JetBot
```

Resultado en simulación: 5/5, error medio 1,7 cm. El launch del JetBot
también se ha probado contra Gazebo (`use_driver:=false domain_id:=77`) con la
cámara suponiendo 0,45 m, zona muerta simulada y autocalibración desde 0:
5/5, error medio 1,0 cm.

**JetBot en el I3L7.** La cámara es la de la torre del laboratorio (no se
toca). Todo lo del robot va en el namespace `/g05` (`/g05/cmd_vel`, `/g05/tf`…)
y con `ROS_DOMAIN_ID=28`; el launch los fija solo. Colocar el robot en el
centro del tablero con ~40 cm libres alrededor (autocalibración):

```bash
cd ~/prii3_ivan_ws && git pull
colcon build --packages-select g05_prii3_nav_eurobot
source install/setup.bash
ros2 launch g05_prii3_nav_eurobot vision_jetbot.launch.py
```

Argumentos útiles:

- `calibrar:=false robot_yaw_offset:=<rad> marker_offset:=<m> marker_offset_y:=<m>`:
  sin autocalibración, con los valores que dio el log.
- `robot_marker_height:=0.19`: altura del ArUco del JetBot (m, o cm si es > 2).
- `altura_camara:=0.45`: altura que supone la torre.
- `min_linear`, `max_linear`, `min_angular`, `tolerancia`.
- `tour:=false`: solo el driver. Mover a mano:
  `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/g05/cmd_vel`.

Comprobaciones desde otra terminal (`export ROS_DOMAIN_ID=28`):
`ros2 topic echo /overhead_camera/aruco_52` y `ros2 topic info /g05/cmd_vel`.

#### Alternativa con Nav2 (solo simulación)

`localizacion_camara` publica `map → odom` a partir de la pose del ArUco del
robot (en lugar de la TF fija) y `navegar_arucos_vision` envía la ruta a Nav2
con las posiciones de los ArUco que da la cámara:

```zsh
ros2 launch g05_prii3_nav_eurobot navegacion_vision_sim.launch.py
```

## Comprobaciones ROS útiles

```zsh
ros2 node list
ros2 topic list -t
ros2 service list
ros2 topic info /cmd_vel -v
```

## Git

La rama de entrega es `main`. No se deben versionar las carpetas
generadas por la compilación (`build/`, `install/`, `log/`) ni el
entorno virtual local `.venv-vision/`.

```zsh
git status
git log --oneline
```

## Autor

Ivan — Grupo 05
