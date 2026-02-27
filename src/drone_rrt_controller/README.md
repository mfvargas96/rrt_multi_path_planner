# 🚁 Drone RRT Controller - Joystick + RRT Realtime

Sistema de planificación RRT en tiempo real mientras controlas el drone con joystick.

## 📋 Descripción

Este paquete ejecuta el algoritmo RRT cada 100ms mientras tú controlas el drone manualmente.
El sistema:
- Lee tu posición actual del drone (odometría)
- Procesa datos LIDAR para detectar obstáculos
- Calcula el camino óptimo desde tu posición hasta el goal
- Publica el path en `/rrt/path` y markers en RViz
- Guarda waypoints en archivo

---

## 🔧 Instalación

### 1. Copiar el paquete a tu workspace
```bash
cp -r drone_rrt_controller ~/rrt_mvb/src/
```

### 2. IMPORTANTE: Corregir package.xml
Abre `package.xml` y verifica que el tag del nombre sea `<name>` (no `<n>`):
```xml
<name>drone_rrt_controller</name>
```

### 3. Compilar
```bash
cd ~/rrt_mvb
colcon build --packages-select drone_rrt_controller
source install/setup.bash
```

---

## 🚀 Uso

### Paso 1: Lanzar la simulación (en terminal 1)
```bash
ros2 launch sjtu_drone_bringup launchVelodyne.launch.py
```

### Paso 2: (Opcional) Spawnear un cubo
```bash
python3 ~/rrt_mvb/src/drone_rrt_controller/drone_rrt_controller/spawn_cube.py --x 5.0 --y 0.0 --z 1.5 --size 3.0
```

### Paso 3: Lanzar Joystick + RRT (en terminal 2)
```bash
# Con parámetros por defecto (goal en x=5, y=0, z=1.5)
ros2 launch drone_rrt_controller rrt_joystick.launch.py

# Con goal personalizado
ros2 launch drone_rrt_controller rrt_joystick.launch.py goal_x:=10.0 goal_y:=5.0 goal_z:=2.0

# Con rate diferente (200ms en lugar de 100ms)
ros2 launch drone_rrt_controller rrt_joystick.launch.py rrt_rate_ms:=200
```

### Paso 4: Visualizar en RViz (en terminal 3)
```bash
rviz2
```
Añadir displays:
- `MarkerArray` → Topic: `/rrt/markers`
- `Path` → Topic: `/rrt/path`
- `Marker` → Topic: `/rrt/goal`
- `PointCloud2` → Topic: `/simple_drone/velodyne_points`

---

## ⚙️ Parámetros

| Parámetro | Default | Descripción |
|-----------|---------|-------------|
| `goal_x` | 5.0 | Coordenada X del objetivo |
| `goal_y` | 0.0 | Coordenada Y del objetivo |
| `goal_z` | 1.5 | Coordenada Z del objetivo |
| `rrt_rate_ms` | 100 | Frecuencia de RRT (ms) |
| `safety_margin` | 0.5 | Margen de seguridad (m) |
| `max_iterations` | 1000 | Iteraciones máximas RRT |
| `step_size` | 0.4 | Tamaño de paso (m) |
| `goal_bias` | 0.15 | Sesgo hacia goal (0-1) |
| `seeds_per_axis` | 5 | Densidad de exploración |
| `waypoints_file` | /tmp/rrt_waypoints.txt | Archivo de salida |

---

## 📡 Topics

### Publicados
| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/rrt/path` | `nav_msgs/Path` | Camino RRT planificado |
| `/rrt/markers` | `visualization_msgs/MarkerArray` | Visualización RViz |
| `/rrt/goal` | `visualization_msgs/Marker` | Posición del goal |

### Suscritos
| Topic | Tipo | Descripción |
|-------|------|-------------|
| `/simple_drone/odom` | `nav_msgs/Odometry` | Posición del drone |
| `/simple_drone/velodyne_points` | `sensor_msgs/PointCloud2` | Nube de puntos LIDAR |

---

## 📁 Estructura del Paquete

```
drone_rrt_controller/
├── drone_rrt_controller/
│   ├── __init__.py
│   ├── rrt_realtime_node.py     # Nodo principal
│   ├── rrt_planner.py           # Algoritmo RRT
│   ├── funciones_laser.py       # Procesamiento LIDAR
│   ├── funciones_obstaculos.py  # Manejo de obstáculos
│   └── funciones_rrt.py         # Funciones auxiliares
├── launch/
│   └── rrt_joystick.launch.py   # Launch principal
├── config/
│   └── rrt_params.yaml          # Configuración
├── resource/
│   └── drone_rrt_controller
├── package.xml
├── setup.py
├── setup.cfg
└── README.md
```

---

## 🎮 Visualización en RViz

El sistema publica markers de colores:
- 🟢 **Línea verde gruesa**: Camino RRT suavizado
- 🔵 **Esferas azules**: Waypoints
- 🟠 **Esfera naranja**: Posición actual del drone
- 🔴 **Línea roja tenue**: Línea directa al goal (para comparar)
- 🔴 **Esfera roja grande**: Posición del goal

---

## 📄 Archivo de Waypoints

Los waypoints se guardan en `/tmp/rrt_waypoints.txt`:
```
# RRT Waypoints - 2025-02-21 10:30:45.123
# Goal: [5.0, 0.0, 1.5]
# Num waypoints: 8
# Format: x, y, z
#==================================================
1.0000, 2.5000, 1.0000
1.5234, 2.3456, 1.1234
...
```

---

## ⚠️ Troubleshooting

### El RRT no encuentra camino
```bash
# Aumentar iteraciones
ros2 launch drone_rrt_controller rrt_joystick.launch.py max_iterations:=3000
```

### El path pasa muy cerca de obstáculos
```bash
# Aumentar margen de seguridad
ros2 launch drone_rrt_controller rrt_joystick.launch.py safety_margin:=0.8
```

### El RRT es muy lento
```bash
# Reducir frecuencia (200ms en lugar de 100ms)
ros2 launch drone_rrt_controller rrt_joystick.launch.py rrt_rate_ms:=200

# Reducir iteraciones
ros2 launch drone_rrt_controller rrt_joystick.launch.py max_iterations:=500
```

### No se detectan obstáculos
Verificar que el LIDAR está publicando:
```bash
ros2 topic echo /simple_drone/velodyne_points --once
```

---

## 📝 Notas

- El RRT se ejecuta continuamente mientras el nodo esté activo
- El path se actualiza cada 100ms (configurable)
- Los obstáculos se procesan desde el LIDAR Velodyne en tiempo real
- El goal es fijo durante la ejecución (se define en el launch)

---

**¡Disfruta volando con planificación RRT en tiempo real!** 🚁✨
