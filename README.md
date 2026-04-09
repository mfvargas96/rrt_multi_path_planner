# 🚁 Drone RRT Navigation System

Sistema de navegación autónoma para drones usando **Intent-Aware RRT (Rapidly-exploring Random Tree)** con detección de obstáculos en tiempo real mediante LIDAR Velodyne y sesgo de intención por joystick Xbox.

## 📋 Descripción

Este paquete ROS2 implementa planificación de trayectorias en tiempo real para un drone SJTU en simulación Gazebo. El sistema:

- Detecta obstáculos usando LIDAR Velodyne 3D
- Calcula rutas libres de colisión cada 50ms (20 Hz)
- Sesga el muestreo del RRT hacia la dirección de **desplazamiento lineal** del joystick (Intent-Aware RRT)
- El yaw (rotación) está **excluido** — solo traslación lineal afecta la intención
- Compensa la inclinación del drone (pitch/roll > 5°) para evitar falsos positivos LIDAR
- Visualiza path, obstáculos y vector de intención en RViz2
- Diagnóstico en terminal cada 2s mostrando ejes crudos, v_user y bias efectivo

### Distribución de muestreo

Cuando el joystick está activo (stick desplazado), el RRT usa una distribución tripartita modulada por la **magnitud del stick**:

| Deflexión stick | Goal | Intención | Uniforme | σ lateral |
|-----------------|------|-----------|----------|-----------|
| 0% (centrado)   | 10%  | 0%        | 90%      | —         |
| 25%             | 10%  | 19%       | 71%      | 0.33m     |
| 50%             | 10%  | 38%       | 52%      | 0.26m     |
| 75%             | 10%  | 56%       | 34%      | 0.19m     |
| 100% (full)     | 10%  | 75%       | 15%      | 0.12m     |

A mayor deflexión del stick:
- **Mayor probabilidad** de muestrear en esa dirección
- **Menor dispersión lateral** (cono más estrecho → caminos más dirigidos)

Sin intención (joystick centrado): 10% goal / 90% uniforme → comportamiento RRT clásico.

**Ref:** Chicaiza et al. (2022), *Journal of Intelligent & Robotic Systems* 105:34

### Mapeo de ejes del joystick Xbox

El nodo RRT lee los **mismos ejes** que `generadorTopicoDesdeXbox.py` para que la intención coincida con el movimiento real del dron:

| Eje del Joy | Stick             | Función en generadorTopico | Función en RRT (intención) |
|-------------|-------------------|----------------------------|----------------------------|
| `axes[4]`   | Right Stick Vert  | X (adelante/atrás)         | `fwd` (adelante/atrás)     |
| `axes[3]`   | Right Stick Horz  | Y (izquierda/derecha)      | `lat` (lateral)            |
| `axes[1]`   | Left Stick Vert   | Z (arriba/abajo)           | `vert` (vertical)          |
| `axes[0]`   | Left Stick Horz   | —                          | **No usado**               |
| `axes[2]`   | Left Trigger      | —                          | **No usado**               |
| `axes[5]`   | Right Trigger     | —                          | **No usado**               |

El yaw (rotación) **NO** contribuye al vector de intención — solo desplazamiento lineal.

## 🛠️ Requisitos

- ROS2 (Humble/Iron)
- Gazebo
- SJTU Drone + Velodyne LIDAR
- Joystick Xbox (compatible con `sensor_msgs/Joy`)
- Paquete `joy` de ROS2 (`ros2 run joy joy_node`)

## 🔧 Deploy

Tras cada cambio en el código:

```bash
cp rrt_realtime_node.py ~/rrt_mvb/src/drone_rrt_controller/drone_rrt_controller/rrt_realtime_node.py
cp rrt_planner.py ~/rrt_mvb/src/drone_rrt_controller/drone_rrt_controller/rrt_planner.py
cd ~/rrt_mvb
colcon build --packages-select drone_rrt_controller && source install/setup.bash
```

## 🚀 Ejecución

### Terminal 1 - Simulación + Controlador
```bash
ros2 launch bring_up_drone bring_up_drone.launch.py
```

### Terminal 2 - Rate Position
```bash
ros2 launch rate_position launchRatePos.launch.py
```

### Terminal 3 - Generador Xbox (convierte joy → pose del dron)
```bash
python3 src/rate_position/scripts/generadorTopicoDesdeXbox.py
```

### Terminal 4 - Joy Node (publica /joy desde el Xbox)
```bash
ros2 run joy joy_node
```

### Terminal 5 - Spawn Obstáculo
```bash
python3 ~/rrt_mvb/src/drone_rrt_controller/drone_rrt_controller/spawn_cube.py --x 5.0 --y 0.0 --z 1.5 --size 2.0
```

### Terminal 6 - RRT Navigation
```bash
ros2 launch drone_rrt_controller rrt_joystick.launch.py \
    goal_x:=10.0 \
    goal_y:=0.0 \
    goal_z:=1.5
```

## 📊 Visualización en RViz2

**Fixed Frame:** `world`

| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/rrt/path` | Path | Trayectoria calculada (verde) |
| `/rrt/obstacles` | MarkerArray | Obstáculos detectados (rojo) |
| `/rrt/goal` | Marker | Punto objetivo (esfera roja) |
| `/rrt/intention` | Marker | Flecha de intención del joystick (cyan) |

La flecha cyan muestra la dirección y magnitud de la intención del operador. Su largo es proporcional a la deflexión del stick.

## 🔍 Diagnóstico en Terminal

Cada 2 segundos el nodo imprime el estado del joystick:

**Joystick activo (stick desplazado):**
```
🎮 JOY [40 msgs] fwd(ax4)=0.00 lat(ax3)=-0.92 vert(ax1)=0.00 | v_user=[0.00,-0.92,0.00] mag=0.92 bias_eff=69%
```

**Joystick centrado:**
```
🎮 JOY [40 msgs] axes=[0.00, 0.00, 1.00, 0.00, 0.00, 1.00, 0.00, 0.00] → CENTRADO
```

**Sin joy_node corriendo:**
```
⚠️  NO hay mensajes de /joy — verifica joy_node
```

Si la flecha cyan en RViz apunta en dirección opuesta al stick, agregar inversión en el launch:
```bash
ros2 launch drone_rrt_controller rrt_joystick.launch.py \
    goal_x:=10.0 goal_y:=0.0 goal_z:=1.5 \
    joy_invert_lat:=true
```

## ⚙️ Parámetros

### RRT

| Parámetro | Default | Descripción |
|-----------|---------|-------------|
| `goal_x` | 10.0 | Coordenada X del objetivo |
| `goal_y` | 0.0 | Coordenada Y del objetivo |
| `goal_z` | 1.5 | Coordenada Z del objetivo |
| `safety_margin` | 0.5 | Margen de seguridad a obstáculos (m) |
| `rrt_rate_ms` | 50 | Período de cálculo RRT (ms) → 20 Hz |
| `max_iterations` | 500 | Iteraciones máximas por ciclo RRT |
| `step_size` | 0.4 | Tamaño de paso de expansión del árbol (m) |
| `goal_bias` | 0.10 | Probabilidad de muestrear directo al goal |

### Intención del operador

| Parámetro | Default | Descripción |
|-----------|---------|-------------|
| `intention_bias` | 0.75 | Fracción máxima de muestras en cono de intención (a stick=1.0) |
| `intention_horizon` | 5.0 | Alcance del muestreo de intención (m) |
| `intention_spread` | 0.4 | σ nominal de ruido lateral gaussiano (m) |
| `spread_compression` | 0.7 | Factor de compresión del σ con magnitud (0-1) |
| `intention_lim_expand` | 4.0 | Expansión del espacio de búsqueda en dirección de intención (m) |
| `joy_deadband` | 0.10 | Zona muerta del joystick (coincide con generadorTopicoDesdeXbox) |

### Mapeo de ejes del joystick

| Parámetro | Default | Descripción |
|-----------|---------|-------------|
| `joy_axis_fwd` | 4 | Índice del eje adelante/atrás (Right Stick Vertical) |
| `joy_axis_lat` | 3 | Índice del eje lateral (Right Stick Horizontal) |
| `joy_axis_vert` | 1 | Índice del eje vertical (Left Stick Vertical) |
| `joy_invert_fwd` | False | Invertir eje adelante/atrás |
| `joy_invert_lat` | False | Invertir eje lateral |
| `joy_invert_vert` | False | Invertir eje vertical |

### Filtrado LIDAR

| Parámetro | Default | Descripción |
|-----------|---------|-------------|
| `min_distance_xy` | 0.8 | Distancia mínima XY para eliminar cuerpo propio (m) |
| `max_distance_xy` | 12.0 | Alcance máximo de detección (m) |
| `min_height_global` | 0.3 | Altura mínima global para filtro de suelo (m) |
| `min_cluster_points` | 8 | Puntos mínimos para formar un obstáculo |
| `min_cluster_height` | 0.2 | Altura mínima de cluster (m) |
| `voxel_size` | 0.3 | Tamaño de voxel para clustering (m) |
| `max_tilt_deg` | 5.0 | Inclinación máxima para aceptar frame LIDAR (°) |

## 🔧 Características del Nodo RRT (V8)

- **Intent-Aware RRT:** El muestreo del árbol se sesga hacia la dirección del joystick. A mayor deflexión del stick, mayor sesgo y cono más estrecho
- **Solo traslación lineal:** El yaw (rotación) no afecta la intención. Solo los ejes de desplazamiento (fwd, lat, vert) contribuyen al vector `v_user`
- **Mapeo consistente con generadorTopicoDesdeXbox:** Los ejes del joy que lee el RRT son idénticos a los que controlan el dron (axes[4], axes[3], axes[1])
- **Espacio de búsqueda dinámico:** Los límites del RRT se expanden 4m extra en la dirección de intención para que las muestras no se corten por el bounding box
- **Magnitud modula todo:** La deflexión del stick controla simultáneamente la probabilidad de muestreo en la dirección y la apertura del cono
- **Compensación de inclinación:** Ignora lecturas LIDAR cuando pitch o roll > 5°
- **Filtro de suelo:** Elimina puntos con altura global < 0.3m
- **Filtro de cuerpo propio:** `min_distance_xy = 0.8m` elimina retornos del propio drone
- **Clustering de voxels:** Agrupa puntos LIDAR en obstáculos mediante BFS en grid 3D
- **Recálculo en tiempo real:** Nueva trayectoria cada 50ms (20 Hz)
- **Diagnóstico en terminal:** Cada 2s imprime ejes crudos, v_user, magnitud y bias efectivo

### Espacio confinado de búsqueda

Base (sin intención):
```
X: [min(start_x, goal_x) - 3,  max(start_x, goal_x) + 3]
Y: [min(start_y, goal_y) - 3,  max(start_y, goal_y) + 3]
Z: [max(0.3, min(start_z, goal_z) - 1),  max(start_z, goal_z) + 2]
```

Con intención activa: se expande hasta 4m extra en la dirección de `v_user`.

## 📁 Estructura

```
drone_rrt_controller/
├── drone_rrt_controller/
│   ├── rrt_realtime_node.py   # Nodo principal V8 (Intent-Aware, Xbox mapping)
│   ├── rrt_planner.py         # Algoritmo RRT con muestreo tripartito modulado
│   └── spawn_cube.py          # Spawn obstáculos en Gazebo
├── launch/
│   └── rrt_joystick.launch.py
└── package.xml
```

### Archivos relacionados (otros paquetes)

| Archivo | Paquete | Función |
|---------|---------|---------|
| `generadorTopicoDesdeXbox.py` | rate_position | Convierte `/joy` → `/fd/ee_pose` (pose del dron) |
| `launchRatePos.launch.py` | rate_position | Lanza rate_position_node con config YAML |
| `bring_up_drone.launch.py` | bring_up_drone | Simulación Gazebo + controlador + Velodyne |

## 📜 Licencia

MIT
