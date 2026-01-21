# 🚁 Drone RRT Controller - Paquete ROS2

Sistema de control autónomo de drones usando el algoritmo RRT (Rapidly-exploring Random Tree) integrado en ROS2.

## 📋 Descripción

Este paquete ROS2 implementa un controlador de navegación autónoma para drones que:
- Planifica trayectorias usando RRT para evitar obstáculos
- Se comunica con simulaciones de drones en RViz
- Procesa datos LIDAR o usa obstáculos predefinidos
- Publica comandos de velocidad para control del dron

## 🎯 Características

- ✅ **Nodo Controlador RRT**: Planificación y seguimiento de trayectorias
- ✅ **Nodo de Prueba**: Verificación de comunicación con el dron
- ✅ **Visualización en RViz**: Caminos, obstáculos y objetivos
- ✅ **Configuración flexible**: Parámetros ajustables vía launch files
- ✅ **Dos modos de obstáculos**: LIDAR o cubo directo

## 📦 Requisitos

### Dependencias de ROS2
```bash
sudo apt install ros-<distro>-nav-msgs
sudo apt install ros-<distro>-geometry-msgs
sudo apt install ros-<distro>-visualization-msgs
```

### Dependencias de Python
```bash
pip3 install numpy scipy matplotlib
```

## 🚀 Instalación

### 1. Crear workspace (si no existe)
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
```

### 2. Copiar el paquete
```bash
# Copiar la carpeta drone_rrt_controller a ~/ros2_ws/src/
```

### 3. Compilar el paquete
```bash
cd ~/ros2_ws
colcon build --packages-select drone_rrt_controller
source install/setup.bash
```

## 📡 Tópicos

### Suscripciones
- `/simple_drone/odom` (nav_msgs/Odometry) - Odometría del dron

### Publicaciones
- `/simple_drone/cmd_vel` (geometry_msgs/Twist) - Comandos de velocidad
- `/rrt_path` (nav_msgs/Path) - Camino planificado
- `/obstacles` (visualization_msgs/MarkerArray) - Obstáculos detectados
- `/goal_marker` (visualization_msgs/Marker) - Marcador del objetivo

## 🎮 Uso

### Modo 1: Nodo de Prueba (Verificación)

Primero, verifica que la comunicación con el dron funciona:

```bash
# Terminal 1: Lanzar simulación del dron en RViz
# (tu comando de simulación aquí)

# Terminal 2: Lanzar nodo de prueba
ros2 launch drone_rrt_controller test_controller.launch.py
```

Deberías ver:
```
[test_controller]: ✓ Nodo de prueba iniciado
[test_controller]: Posición dron: X=0.00, Y=0.00, Z=0.00
[test_controller]: → Comando enviado: Vx=0.1
```

### Modo 2: Controlador RRT Completo

Una vez verificada la comunicación:

```bash
# Terminal 1: Lanzar simulación del dron en RViz
# (tu comando de simulación aquí)

# Terminal 2: Lanzar controlador RRT
ros2 launch drone_rrt_controller rrt_controller.launch.py
```

### Modo 3: Con Objetivo Personalizado

```bash
ros2 launch drone_rrt_controller rrt_controller.launch.py \
    goal_x:=6.0 \
    goal_y:=3.0 \
    goal_z:=1.5
```

### Modo 4: Con Cubo Directo (obstáculo simple)

```bash
ros2 launch drone_rrt_controller rrt_controller.launch.py \
    data_file:=cubo_directo.pkl \
    goal_x:=5.0 \
    goal_y:=2.5 \
    goal_z:=1.0
```

## 🔧 Parámetros del Launch

| Parámetro | Descripción | Valor por defecto |
|-----------|-------------|-------------------|
| `goal_x` | Coordenada X del objetivo | 5.0 |
| `goal_y` | Coordenada Y del objetivo | 2.5 |
| `goal_z` | Coordenada Z del objetivo | 1.0 |
| `data_file` | Archivo de datos (.pkl) | ventana1.pkl |
| `control_frequency` | Frecuencia de control (Hz) | 10.0 |

## 📊 Visualización en RViz

Para visualizar el sistema completo en RViz:

1. Abre RViz:
```bash
rviz2
```

2. Agrega los siguientes displays:
   - **Path** → Tópico: `/rrt_path` (camino planificado en verde)
   - **MarkerArray** → Tópico: `/obstacles` (obstáculos en cyan)
   - **Marker** → Tópico: `/goal_marker` (objetivo en rojo)
   - **Odometry** → Tópico: `/simple_drone/odom` (posición del dron)

3. Configura el Fixed Frame a `world`

## 🗂️ Estructura del Paquete

```
drone_rrt_controller/
├── package.xml                      # Metadatos del paquete
├── setup.py                         # Configuración de Python
├── setup.cfg                        # Configuración adicional
├── resource/                        # Recursos del paquete
├── launch/                          # Archivos launch
│   ├── rrt_controller.launch.py
│   └── test_controller.launch.py
├── config/                          # Archivos de configuración
└── drone_rrt_controller/           # Código Python
    ├── __init__.py
    ├── rrt_controller_node.py      # Nodo principal
    ├── test_controller.py          # Nodo de prueba
    ├── rrt_planner.py              # Algoritmo RRT
    ├── funciones_laser.py          # Procesamiento LIDAR
    ├── funciones_obstaculos.py     # Manejo de obstáculos
    ├── funciones_rrt.py            # Utilidades RRT
    ├── config.py                   # Configuración
    ├── ventana1.pkl                # Datos de obstáculos
    └── cubo_directo.pkl            # Datos de cubo simple
```

## 🔍 Debugging

### Ver mensajes del nodo
```bash
ros2 topic echo /simple_drone/odom
ros2 topic echo /simple_drone/cmd_vel
```

### Ver tópicos activos
```bash
ros2 topic list
```

### Ver información del nodo
```bash
ros2 node info /rrt_controller
```

### Logs del nodo
```bash
ros2 run drone_rrt_controller rrt_controller --ros-args --log-level debug
```

## 🎯 Flujo de Operación

1. **Inicio**: El nodo se suscribe a `/simple_drone/odom`
2. **Carga**: Lee los obstáculos desde archivo .pkl
3. **Planificación**: Al recibir la primera odometría, ejecuta RRT
4. **Control**: Sigue el camino planificado enviando comandos de velocidad
5. **Finalización**: Se detiene al llegar al objetivo

## ⚙️ Configuración Avanzada

Puedes modificar los parámetros del RRT editando `config.py`:

```python
RRT_CONFIG = {
    'seedsPerAxis': 7,          # Densidad de exploración (3-10)
    'stepSize': 0.3,            # Tamaño del paso (metros)
    'goalBias': 0.1,            # Sesgo hacia objetivo (0-1)
    'maxIterations': 2000,      # Iteraciones máximas
}
```

## 🐛 Solución de Problemas

### Error: "No se encuentra el archivo ventana1.pkl"
```bash
# Verifica que los archivos .pkl estén en el directorio correcto
ls ~/ros2_ws/install/drone_rrt_controller/lib/python3.*/site-packages/drone_rrt_controller/
```

### Error: "No message on /simple_drone/odom"
- Verifica que la simulación del dron esté corriendo
- Comprueba el nombre del tópico: `ros2 topic list`

### El dron no se mueve
- Verifica que se publiquen comandos: `ros2 topic echo /simple_drone/cmd_vel`
- Revisa los logs del nodo para ver si encuentra camino

### RRT no encuentra camino
- Aumenta `maxIterations` en config.py
- Verifica que el objetivo sea alcanzable
- Revisa que los obstáculos no bloqueen completamente

## 📝 Notas Importantes

1. **Frame de referencia**: El sistema asume que todo está en el frame `world`
2. **Unidades**: Todas las distancias están en metros
3. **Frecuencia de control**: 10 Hz por defecto (ajustable)
4. **Tolerancia de waypoint**: 0.3 metros
5. **Velocidad máxima**: 0.5 m/s (configurable en el código)

## 🔄 Ciclo de Desarrollo

```bash
# 1. Editar código
# 2. Recompilar
cd ~/ros2_ws
colcon build --packages-select drone_rrt_controller

# 3. Source
source install/setup.bash

# 4. Ejecutar
ros2 launch drone_rrt_controller rrt_controller.launch.py
```

## 📚 Recursos Adicionales

- [Documentación ROS2](https://docs.ros.org/en/humble/index.html)
- [nav_msgs](http://docs.ros.org/en/api/nav_msgs/html/index-msg.html)
- [geometry_msgs](http://docs.ros.org/en/api/geometry_msgs/html/index-msg.html)

## 👨‍💻 Autor

Traducido y adaptado de MATLAB a Python/ROS2
Basado en el sistema de navegación autónoma con RRT

## 📄 Licencia

MIT License - Libre para uso educativo y de investigación

---

**¡Listo para volar! 🚁✨**
