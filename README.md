# Robot PZ: simulación en Gazebo

Simulación de un robot diferencial de dos ruedas motrices con LiDAR, cámara e IMU. Incluye SLAM, navegación con Nav2, exploración autónoma y tres casas amuebladas y etiquetadas para probar navegación semántica.

**ROS 2 Humble · Gazebo Fortress · Ubuntu 22.04**

![Robot PZ en Gazebo, visto de frente y por atrás](docs/robot.png)

![Vista aérea de las tres casas](docs/casas.png)

## Contenido

- [Instalación](#instalación)
- [Inicio rápido](#inicio-rápido)
- [Parámetros del launch](#parámetros-del-launch)
- [Mundos](#mundos)
- [Etiquetas semánticas](#etiquetas-semánticas)
- [Tópicos y frames](#tópicos-y-frames)
- [Problemas comunes](#problemas-comunes)
- [Configuración](#configuración)
- [Datos del robot](#datos-del-robot)
- [Límites de la simulación](#límites-de-la-simulación)
- [Licencias de terceros](#licencias-de-terceros)

## Instalación

Necesitas Ubuntu 22.04 con [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). No funciona con Gazebo Classic.

**1. Dependencias**

```bash
sudo apt update
sudo apt install git python3-colcon-common-extensions python3-rosdep \
  ros-humble-desktop ros-humble-xacro ros-humble-joint-state-publisher-gui \
  ros-humble-ros-gz ros-humble-ign-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-robot-localization \
  ros-humble-teleop-twist-keyboard
```

**2. Clonar y compilar**

```bash
git clone <URL-DEL-REPO> robot_pz_ws
cd robot_pz_ws
source /opt/ros/humble/setup.bash

sudo rosdep init      # solo la primera vez en tu computadora
rosdep update
rosdep install --from-paths src -yi --rosdistro humble

colcon build
source install/setup.bash
```

En cada terminal nueva, desde `robot_pz_ws`:

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
```

## Inicio rápido

```bash
# Explorar una casa y mapearla sin intervención
ros2 launch robot_pz_gazebo gazebo.launch.py mundo:=departamento explorar:=true

# Navegar con el mapa ya incluido
ros2 launch robot_pz_gazebo gazebo.launch.py mundo:=loft slam:=false
```

Espera en la terminal el mensaje `LiDAR bien: ... Arrancan SLAM y Nav2`. Para mandar una meta, usa el botón **Nav2 Goal** de RViz.

### Qué puedes hacer

| Quiero... | Comando |
|---|---|
| Mapear mandando metas a mano | `ros2 launch robot_pz_gazebo gazebo.launch.py mundo:=loft` |
| Que explore y mapee solo | `... mundo:=loft explorar:=true` |
| Navegar con el mapa incluido | `... mundo:=loft slam:=false` |
| Navegar con mi mapa | `... mundo:=loft slam:=false mapa:=$HOME/mapa_pz.yaml` |
| Solo robot y sensores, sin navegación | `... mundo:=loft nav:=false` |
| Que vaya más rápido, sin ventana de Gazebo | `... mundo:=loft gui:=false` |
| Ver solo el modelo del robot | `ros2 launch robot_pz_description ver_modelo.launch.py` |

`...` significa `ros2 launch robot_pz_gazebo gazebo.launch.py`.

**Manejar con teclado:** lanza la simulación con `nav:=false` y, en otra terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**Guardar un mapa hecho a mano:**

```bash
ros2 run nav2_map_server map_saver_cli -f ~/mi_mapa
```

Al terminar, el explorador regresa al punto de partida y guarda el mapa en `~/mapa_pz.yaml`. Si ya existe, lo sobrescribe.

## Parámetros del launch

Se escriben como `nombre:=valor` y se pueden combinar.

| Parámetro | Por defecto | Valores | Qué hace |
|---|---|---|---|
| `mundo` | `casa` | `casa`, `departamento`, `casa_familiar`, `loft`, `vacio` | Escenario que se carga |
| `slam` | `true` | `true`, `false` | `true` construye el mapa; `false` usa uno guardado y se localiza con AMCL |
| `explorar` | `false` | `true`, `false` | Recorre el mapa solo, regresa y lo guarda. Úsalo con `slam:=true` |
| `nav` | `true` | `true`, `false` | `false` no lanza SLAM, AMCL, Nav2 ni el explorador |
| `mapa` | el incluido para ese mundo | ruta a un `.yaml` | Mapa que se usa con `slam:=false` |
| `guardar` | `~/mapa_pz` | ruta sin extensión | Dónde guarda el mapa el explorador |
| `x`, `y`, `yaw` | `0.0` | metros y radianes | Dónde aparece el robot |
| `inclinacion_camara` | `0` | grados | Inclina la cámara; positivo es hacia arriba |
| `masa` | `2.5` | kg | Masa total del robot |
| `render` | `software` | `software`, `auto`, `nvidia`, `ogre` | Quién dibuja los sensores; ver abajo |
| `gui` | `true` | `true`, `false` | Ventana de Gazebo |
| `rviz` | `true` | `true`, `false` | Ventana de RViz |

**Sobre `x`, `y`, `yaw`:** con SLAM, el frame `map` nace donde aparece el robot. Si lo mueves del origen, las etiquetas semánticas ya no coinciden con el mapa. Con `slam:=false` puedes aparecer en cualquier punto libre.

**Sobre `render`:** Gazebo dibuja el LiDAR y la cámara con la gráfica, y con algunos drivers el LiDAR sale vacío.

| Valor | Cuándo usarlo |
|---|---|
| `software` | Usa la CPU. Es más lento, pero no depende de los drivers |
| `auto` | Usa la GPU que elija el sistema. Pruébalo si tus drivers están bien instalados |
| `nvidia` | Laptops con dos gráficas, si `nvidia-smi` responde. No se ha probado |
| `ogre` | Motor de render anterior, si `auto` falla |

## Mundos

| Mundo | Tamaño | Espacios | Objetos | Qué pone a prueba |
|---|---|---|---|---|
| `departamento` | 8.4 × 6.6 m | sala, comedor, cocina, recámara, baño | 32 | Espacios abiertos entre sí y cuartos con puerta |
| `casa_familiar` | 13 × 9 m | sala, comedor, cocina, pasillo, 2 recámaras, baño, estudio | 56 | Objetos repetidos: 3 camas, 7 sillas, 3 libreros |
| `loft` | 11 × 8 m | cocina, comedor, sala, dormitorio, área de ejercicio, baño | 42 | Casi sin muros: el espacio se deduce por los muebles |
| `casa` | 8 × 6 m | cuartos con cajas simples | sin etiquetas | Pruebas rápidas de navegación |
| `vacio` | | piso sin obstáculos | | Probar movimiento; úsalo con `nav:=false` |

Todos, menos `vacio`, incluyen un mapa ya hecho.

**Para cambiar una casa,** edita los bloques `<include>` de `src/robot_pz_gazebo/worlds/<mundo>.sdf`. Los muebles están en `src/robot_pz_gazebo/models/` y su frente mira hacia +x. Después actualiza el YAML de etiquetas y vuelve a mapear con `explorar:=true`.

## Etiquetas semánticas

`departamento`, `casa_familiar` y `loft` traen su verdad de terreno en `src/robot_pz_gazebo/semantica/<mundo>.yaml`, en el frame `map`. Junto a cada YAML hay un plano (`plano_<mundo>.png`) con los nombres.

**`cuartos`:** nombre en español e inglés, polígono, un punto de llegada (`meta`) y la lista de sus objetos.

**`objetos`:**

| Campo | Contenido |
|---|---|
| `id`, `clase`, `cuarto` | Identificador, nombre en español y cuarto donde está |
| `coco` | Etiqueta más cercana de COCO; `null` si no existe |
| `centro`, `yaw`, `tamano` | Posición, orientación y medidas |
| `meta` | Pose alcanzable a unos 60 cm del objeto, mirándolo |
| `observar` | Pose desde donde se ve mejor con la cámara; puede quedar en otro cuarto |
| `sobre` | Mueble que lo sostiene, si aplica |
| `parte_baja_invisible_al_lidar` | Tiene una base que el LiDAR no detecta |

Algunos objetos no tienen `meta` u `observar`; revísalo antes de usarlas.

```python
import yaml

with open('src/robot_pz_gazebo/semantica/casa_familiar.yaml') as f:
    casa = yaml.safe_load(f)

for o in casa['objetos']:
    if o['clase'] == 'cama':
        print(o['id'], o['cuarto'], o.get('meta'))
```

Úsalas para evaluar resultados, no como entrada del detector.

**La cámara está muy baja**, a 10.7 cm del piso, y de cerca solo ve la base de los muebles. Como referencia, YOLO11m sin reentrenar, con una imagen por objeto desde `observar`, reconoció:

| Cámara | Objetos reconocidos |
|---|---|
| Horizontal | 17 de 78 |
| `inclinacion_camara:=15` | 28 de 78 |

## Tópicos y frames

| Tópico | Tipo | Frecuencia | Frame |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | entrada | |
| `/scan` | `sensor_msgs/LaserScan`, 500 rayos | 10 Hz | `lidar_link` |
| `/camera/image_raw` | `sensor_msgs/Image`, 640 × 480 | 15 Hz | `camera_optical_frame` |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | 15 Hz | `camera_optical_frame` |
| `/imu/data_raw` | `sensor_msgs/Imu` | 100 Hz | `imu_link` |
| `/odom/ruedas` | `nav_msgs/Odometry`, solo encoders | 50 Hz | `odom` |
| `/odom` | `nav_msgs/Odometry`, EKF de encoders e IMU | 50 Hz | `odom` |
| `/map` | `nav_msgs/OccupancyGrid` | al actualizarse | `map` |

Las frecuencias son en tiempo simulado. Nav2 recibe metas por la acción `/navigate_to_pose`. Los nodos propios deben usar `use_sim_time:=true`.

```
map → odom → base_footprint → base_link ─┬─ rueda_izquierda, rueda_derecha, rueda_loca
                                         ├─ lidar_link
                                         ├─ camera_link → camera_optical_frame
                                         └─ imu_link
```

## Problemas comunes

**`El LiDAR no ve NADA... SLAM y Nav2 no arrancan`**
El LiDAR no recibe rebotes. Con `mundo:=vacio` es normal. En los demás mundos es la gráfica: usa `render:=software`.

**`Received map message is malformed. Rejecting.`**
El SLAM hizo un mapa vacío por la misma causa. Cierra todo, usa `render:=software` y vuelve a lanzar.

**La simulación va lenta**
Usa `gui:=false`. Si tus drivers funcionan, prueba `render:=auto` o `render:=nvidia`.

**Gazebo se queda trabado al abrir o aparecen dos robots**
Quedó abierta una simulación anterior. Ciérrala y relanza:

```bash
pkill -f "ign gazebo"
```

**Mensajes que puedes ignorar al arrancar:** `Message Filter dropping message` de RViz, `QML Connections`, `Ogre2Camera::SetVisibilityMask`, `IMU sensor 'imu' not found in hardware_info` y `plugin got renamed`.

## Configuración

| Para cambiar | Archivo |
|---|---|
| Par y rpm de los motores, masas, posición de los sensores | `src/robot_pz_description/urdf/robot_pz.urdf.xacro` |
| Ruido, resolución y frecuencia de los sensores | `src/robot_pz_description/urdf/gazebo.xacro` |
| Límites de velocidad y calibración de odometría | `src/robot_pz_gazebo/config/controladores.yaml` |
| Velocidad de navegación (0.4 m/s), costmaps y tolerancias | `src/robot_pz_navigation/config/nav2.yaml` |
| SLAM | `src/robot_pz_navigation/config/slam.yaml` |
| Fusión de encoders e IMU | `src/robot_pz_navigation/config/ekf.yaml` |

Vuelve a compilar con `colcon build` después de editar.

```
src/
├── robot_pz_description/   URDF, mallas y soporte de cámara
├── robot_pz_gazebo/        mundos, muebles, etiquetas y launch principal
└── robot_pz_navigation/    EKF, SLAM, Nav2, mapas y explorador
```

## Datos del robot

| Dato | Valor | Origen |
|---|---|---|
| Radio de rueda | 56.3 mm | CAD |
| Separación de ruedas | 180.4 mm | CAD |
| Velocidad máxima | 330 rpm (1.94 m/s sin carga) | motor |
| Par máximo por motor | 0.30 N·m | **supuesto** |
| Masa total | 2.5 kg | estimada |
| LiDAR | LDROBOT STL-19P, a 17 cm del piso | CAD |
| Cámara | Raspberry Pi Camera Module v2, a 10.7 cm del piso | añadida al CAD |
| IMU | 6 ejes, sobre el eje de las ruedas | añadida al CAD |
| Batería | 3S de 5200 mAh | supuesta |

El soporte de la cámara está en `src/robot_pz_description/cad/`, en STEP y STL. No se ha impreso ni probado.

## Límites de la simulación

- El LiDAR mira a 17 cm del piso, así que Nav2 no ve objetos más bajos. La cámara no se usa para navegar.
- Los muebles no se mueven y las puertas son solo huecos.
- La rueda loca se modela como una esfera casi sin fricción.
- Los motores siguen la velocidad pedida con un tope de par. No se simulan su curva par-velocidad ni la descarga de la batería.

## Licencias de terceros

Parte de los muebles viene de [aws-robomaker-small-house-world](https://github.com/aws-robotics/aws-robomaker-small-house-world), de Amazon. Algunos se recolorearon o escalaron. Su licencia está en [`LICENSE_AWS`](src/robot_pz_gazebo/models/LICENSE_AWS) y debe conservarse al redistribuirlos.
