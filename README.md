# 🚁 Sistema de Navegación RRT con Drone SJTU

Sistema de planificación de trayectorias RRT en tiempo real para drones con detección de obstáculos mediante LIDAR Velodyne.
Este programa permite abrir todo, manejarlo con el control de Joy y ademas que vaua midiendo cada 100 milisegundos el RRT y me de en un topico /rrt/path que se puede visualizar en el Rviz2

---

## 🚀 Pasos de Ejecución

### Terminal 1 - Simulación
```bash
ros2 launch sjtu_drone_bringup launchVelodyne.launch.py
```

### Terminal 2 - Controlador de Posición
```bash
ros2 run controlador_drone posicion_controller_node
```

### Terminal 3 - Rate Position
```bash
ros2 launch rate_position launchRatePos.launch.py
```

### Terminal 4 - Generador de Tópico Xbox
```bash
python3 src/rate_position/scripts/generadorTopicoDesdeXbox.py
```

### Terminal 5 - Joy Node
```bash
ros2 run joy joy_node
```

### Terminal 6 - Spawn del Cubo (Obstáculo)
```bash
python3 ~/rrt_mvb/src/drone_rrt_controller/drone_rrt_controller/spawn_cube.py --x 6.0 --y 0.0 --z 1.5 --size 2.0
```

### Terminal 7 - RRT + Joystick
```bash
ros2 launch drone_rrt_controller rrt_joystick.launch.py \
    goal_x:=10.0 \
    goal_y:=0.0 \
    goal_z:=4.0 \
    rrt_rate_ms:=100 \
    safety_margin:=0.5 \
    max_iterations:=1000
```

### Terminal 8 - Rviz2
```bash
rviz2
```

---

## 📦 Instalación

### 1. Clonar/Copiar el paquete
```bash
cp -r drone_rrt_controller ~/rrt_mvb/src/
```

### 2. Compilar
```bash
cd ~/rrt_mvb
colcon build --packages-select drone_rrt_controller
source install/setup.bash
```

---

## ⚙️ Parámetros Configurables

| Parámetro | Valor Default | Descripción |
|-----------|---------------|-------------|
| `goal_x` | 10.0 | Coordenada X del objetivo |
| `goal_y` | 0.0 | Coordenada Y del objetivo |
| `goal_z` | 4.0 | Coordenada Z del objetivo |
| `rrt_rate_ms` | 100 | Frecuencia de cálculo RRT (ms) |
| `safety_margin` | 0.5 | Margen de seguridad (metros) |
| `max_iterations` | 1000 | Iteraciones máximas del RRT |

### Parámetros del Cubo
| Parámetro | Descripción |
|-----------|-------------|
| `--x` | Posición X del cubo |
| `--y` | Posición Y del cubo |
| `--z` | Posición Z del cubo |
| `--size` | Tamaño del cubo (metros) |

---

## 📡 Topics

### Publicados por RRT
| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/rrt/path` | `nav_msgs/Path` | Trayectoria calculada |
| `/rrt/markers` | `MarkerArray` | Visualización del path |
| `/rrt/obstacles` | `MarkerArray` | Obstáculos detectados |
| `/rrt/goal` | `Marker` | Posición del objetivo |

### Suscritos
| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/simple_drone/odom` | `Odometry` | Posición del drone |
| `/simple_drone/velodyne_points` | `PointCloud2` | Nube de puntos LIDAR |

---

## 🎮 Visualización en RViz

Añadir los siguientes displays:

1. **MarkerArray** → `/rrt/markers` (path verde)
2. **MarkerArray** → `/rrt/obstacles` (cubos rojos)
3. **Path** → `/rrt/path`
4. **Marker** → `/rrt/goal` (esfera roja)
5. **PointCloud2** → `/simple_drone/velodyne_points`

---

## 📁 Estructura del Paquete

```
drone_rrt_controller/
├── drone_rrt_controller/
│   ├── __init__.py
│   ├── rrt_realtime_node.py
│   ├── rrt_planner.py
│   ├── funciones_laser.py
│   ├── funciones_obstaculos.py
│   ├── funciones_rrt.py
│   └── spawn_cube.py
├── launch/
│   └── rrt_joystick.launch.py
├── config/
│   └── rrt_params.yaml
├── package.xml
├── setup.py
└── README.md
```

---

## 🛠️ Troubleshooting

### El path atraviesa el obstáculo
```bash
# Aumentar margen de seguridad
safety_margin:=0.8
```

### RRT no encuentra camino
```bash
# Aumentar iteraciones
max_iterations:=3000
```

### El sistema es lento
```bash
# Reducir frecuencia
rrt_rate_ms:=200
```

---

## 📝 Archivo de Waypoints

Los waypoints se guardan automáticamente en:
```
/tmp/rrt_waypoints.txt
```

---

**Autor:** Mario Fernando Vargas Brito
**Fecha:** 2026
