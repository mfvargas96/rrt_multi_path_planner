# rrt_testing

# 🚁 Drone RRT Controller - Sistema de Navegación Autónoma

Sistema de control autónomo de drones usando el algoritmo RRT (Rapidly-exploring Random Tree) integrado en ROS2.

## 📋 Descripción

Este paquete ROS2 implementa un controlador de navegación autónoma para el **dron SJTU** que:
- ✅ Planifica trayectorias usando RRT para evitar obstáculos
- ✅ Se comunica con la simulación del dron SJTU en RViz/Gazebo
- ✅ Procesa datos LIDAR (Velodyne) o usa obstáculos predefinidos
- ✅ Publica comandos de velocidad para control del dron
- ✅ Visualiza caminos y obstáculos en RViz

---

## 🎯 Características

- **Nodo Controlador RRT**: Planificación y seguimiento de trayectorias
- **Nodo de Prueba**: Verificación de comunicación con el dron
- **Visualización en RViz**: Caminos, obstáculos y objetivos
- **Configuración flexible**: Parámetros ajustables vía launch files
- **Integración con dron SJTU**: Compatible con simulación Velodyne

---

## 📦 Requisitos

### Sistema
- **ROS2 Humble** (o superior)
- **Python 3.10+**
- **Simulación del dron SJTU** instalada

### Dependencias de ROS2
```bash
sudo apt install ros-humble-nav-msgs
sudo apt install ros-humble-geometry-msgs
sudo apt install ros-humble-visualization-msgs
sudo apt install ros-humble-sensor-msgs
```

### Dependencias de Python
```bash
pip3 install numpy scipy matplotlib
```

---

## 🚀 Instalación

### 1. Verificar que el paquete está en el workspace

```bash
cd ~/rrt_mvb/src
ls drone_rrt_controller
```

### 2. Compilar el paquete

```bash
cd ~/rrt_mvb
colcon build --packages-select drone_rrt_controller
```

### 3. Source el workspace

```bash
source ~/rrt_mvb/install/setup.bash
```

**💡 Tip:** Agrégalo a tu `.bashrc` para no repetirlo:
```bash
echo "source ~/rrt_mvb/install/setup.bash" >> ~/.bashrc
```

### 4. Verificar instalación

```bash
ros2 pkg list | grep drone_rrt_controller
```

Deberías ver: `drone_rrt_controller` ✅

---

## 🎮 Uso Completo

### 🔵 Paso 1: Iniciar Simulación del Dron SJTU

**SIEMPRE ejecuta esto primero:**

```bash
# Terminal 1: Lanzar simulación del dron con Velodyne
ros2 launch sjtu_drone_bringup launchVelodyne.launch.py
```

Esto inicia:
- El modelo del dron en Gazebo/RViz
- El sensor LIDAR Velodyne
- Los tópicos de comunicación necesarios

---

### 🟢 Paso 2A: Prueba de Comunicación (Recomendado primero)

```bash
# Terminal 2: Lanzar nodo de prueba
ros2 launch drone_rrt_controller test_controller.launch.py
```

**Deberías ver:**
```
[test_controller]: ✓ Nodo de prueba iniciado
[test_controller]:   Escuchando: /simple_drone/odom
[test_controller]:   Publicando: /simple_drone/cmd_vel
[test_controller]: Posición dron: X=0.00, Y=0.00, Z=1.00
[test_controller]: → Comando enviado: Vx=0.1
```

Si ves esto, **¡la comunicación funciona!** ✅

**Para detener:** `Ctrl+C`

---

### 🟢 Paso 2B: Controlador RRT Completo

```bash
# Terminal 2: Lanzar controlador RRT
ros2 launch drone_rrt_controller rrt_controller.launch.py
```

**Salida esperada:**
```
[rrt_controller]: ✓ Nodo RRT Controller iniciado
[rrt_controller]:   - Objetivo: [5.00, 2.50, 1.00]
[rrt_controller]:   - Archivo de datos: ventana1.pkl
[rrt_controller]: ✓ Obstáculos procesados: 16 obstáculos
[rrt_controller]: 🔄 Computando camino RRT...
[rrt_controller]: ✅ Camino encontrado con 8 puntos
[rrt_controller]: → Waypoint 1/8
[rrt_controller]: → Waypoint 2/8
...
[rrt_controller]: ✅ ¡Objetivo alcanzado!
```

El dron comenzará a moverse automáticamente siguiendo el camino planificado.

---

### 🎨 Paso 3: Visualización en RViz (Opcional)

```bash
# Terminal 3: Abrir RViz
rviz2
```

**Configuración de RViz:**

1. **Fixed Frame:** Cambiar a `world`
2. **Agregar displays:**
   - `Add` → `Path` → Topic: `/rrt_path` (Camino verde)
   - `Add` → `MarkerArray` → Topic: `/obstacles` (Obstáculos cyan)
   - `Add` → `Marker` → Topic: `/goal_marker` (Objetivo rojo)
   - `Add` → `Odometry` → Topic: `/simple_drone/odom` (Posición del dron)

3. **Guardar configuración:** `File` → `Save Config As` → `drone_rrt.rviz`

---

## ⚙️ Configuración de Parámetros

### Cambiar Objetivo del Dron

```bash
ros2 launch drone_rrt_controller rrt_controller.launch.py \
    goal_x:=6.0 \
    goal_y:=3.0 \
    goal_z:=1.5
```

### Usar Escenario con Cubo Simple

```bash
ros2 launch drone_rrt_controller rrt_controller.launch.py \
    data_file:=cubo_directo.pkl \
    goal_x:=5.0 \
    goal_y:=2.5 \
    goal_z:=1.0
```

### Parámetros Disponibles

| Parámetro | Descripción | Valor por defecto |
|-----------|-------------|-------------------|
| `goal_x` | Coordenada X del objetivo (metros) | 5.0 |
| `goal_y` | Coordenada Y del objetivo (metros) | 2.5 |
| `goal_z` | Coordenada Z del objetivo (metros) | 1.0 |
| `data_file` | Archivo de obstáculos (.pkl) | ventana1.pkl |
| `control_frequency` | Frecuencia de control (Hz) | 10.0 |

---

## 📡 Tópicos ROS2

### El controlador se comunica mediante:

**Suscripciones (recibe):**
- `/simple_drone/odom` (nav_msgs/Odometry) - Posición actual del dron

**Publicaciones (envía):**
- `/simple_drone/cmd_vel` (geometry_msgs/Twist) - Comandos de velocidad
- `/rrt_path` (nav_msgs/Path) - Camino planificado (visualización)
- `/obstacles` (visualization_msgs/MarkerArray) - Obstáculos (visualización)
- `/goal_marker` (visualization_msgs/Marker) - Objetivo (visualización)

---

## 🔍 Comandos Útiles para Debugging

### Ver tópicos activos
```bash
ros2 topic list
```

### Ver odometría del dron en tiempo real
```bash
ros2 topic echo /simple_drone/odom
```

### Ver comandos de velocidad enviados
```bash
ros2 topic echo /simple_drone/cmd_vel
```

### Ver información del nodo controlador
```bash
ros2 node info /rrt_controller
```

### Ver frecuencia de publicación
```bash
ros2 topic hz /simple_drone/odom
ros2 topic hz /simple_drone/cmd_vel
```

### Ver estructura de mensajes
```bash
ros2 interface show nav_msgs/msg/Odometry
ros2 interface show geometry_msgs/msg/Twist
```

---

## 🎯 Flujo de Operación

```
┌─────────────────────────────────────┐
│  1. Iniciar Simulación Dron SJTU   │
│     launchVelodyne.launch.py        │
└────────────┬────────────────────────┘
             │
             ↓
    ┌────────────────────┐
    │  Dron publica en:  │
    │  /simple_drone/odom│
    └────────┬───────────┘
             │
             ↓
┌────────────────────────────────────┐
│  2. Iniciar Controlador RRT        │
│     rrt_controller.launch.py       │
└────────────┬───────────────────────┘
             │
             ↓
    ┌────────────────────┐
    │  Nodo RRT:         │
    │  - Lee odometría   │
    │  - Carga obstáculos│
    │  - Calcula RRT     │
    │  - Publica cmd_vel │
    └────────┬───────────┘
             │
             ↓
    ┌────────────────────┐
    │  Dron se mueve     │
    │  siguiendo camino  │
    └────────────────────┘
```

---

## 🗂️ Estructura del Paquete

```
drone_rrt_controller/
│
├── 📚 DOCUMENTACIÓN
│   ├── README.md ················· Este archivo
│   ├── QUICK_START.md ············ Guía rápida
│   ├── RESUMEN_FINAL.md ·········· Conceptos ROS2
│   ├── INSTALACION.md ············ Instalación
│   └── INDICE.md ················· Índice general
│
├── 📦 CONFIGURACIÓN ROS2
│   ├── package.xml ··············· Metadatos del paquete
│   ├── setup.py ·················· Setup de Python
│   └── setup.cfg ················· Configuración adicional
│
├── 🚀 LAUNCH FILES
│   ├── rrt_controller.launch.py · Controlador principal
│   └── test_controller.launch.py  Nodo de prueba
│
├── 📁 DATOS
│   ├── ventana1.pkl ·············· Escena compleja (340 puntos)
│   └── cubo_directo.pkl ·········· Cubo simple
│
└── 🐍 CÓDIGO PYTHON (drone_rrt_controller/)
    ├── __init__.py
    ├── rrt_controller_node.py ···· ⭐ Nodo principal
    ├── test_controller.py ········ 🧪 Nodo de prueba
    ├── rrt_planner.py ············ Algoritmo RRT
    ├── funciones_laser.py ········ Procesamiento LIDAR
    ├── funciones_obstaculos.py ··· Manejo de obstáculos
    ├── funciones_rrt.py ·········· Utilidades RRT
    └── config.py ················· Configuración
```

---

## 🔧 Configuración Avanzada del RRT

Edita `~/rrt_mvb/src/drone_rrt_controller/drone_rrt_controller/config.py`:

```python
# Parámetros del algoritmo RRT
RRT_CONFIG = {
    'seedsPerAxis': 7,          # Densidad de exploración (3-10)
                                # Mayor = más denso pero más lento
    
    'stepSize': 0.3,            # Tamaño del paso en metros (0.1-0.5)
                                # Menor = más preciso pero más lento
    
    'goalBias': 0.1,            # Sesgo hacia objetivo (0.0-0.3)
                                # Mayor = más directo pero menos exploración
    
    'maxIterations': 2000,      # Iteraciones máximas (1000-5000)
                                # Mayor = más probabilidad de encontrar camino
}

# Velocidades del dron
VELOCIDADES_DRONE = {
    'Vx': 0.5,      # Velocidad en X (m/s) - adelante/atrás
    'Vy': 0.01,     # Velocidad en Y (m/s) - izquierda/derecha
    'Vz': 0.0,      # Velocidad en Z (m/s) - arriba/abajo
    'w': 0.0        # Velocidad angular (rad/s) - rotación
}

# Márgenes de seguridad
MARGENES_SEGURIDAD = {
    'margen_general': 0.3,  # Margen alrededor de obstáculos (metros)
}
```

**Después de modificar:** Recompilar el paquete:
```bash
cd ~/rrt_mvb
colcon build --packages-select drone_rrt_controller
source install/setup.bash
```

---

## 🐛 Solución de Problemas

### ❌ Error: "Package 'drone_rrt_controller' not found"

**Causa:** El paquete no está compilado o no está sourceado.

**Solución:**
```bash
cd ~/rrt_mvb
colcon build --packages-select drone_rrt_controller
source install/setup.bash
ros2 pkg list | grep drone_rrt_controller  # Verificar
```

---

### ❌ Error: "No message on /simple_drone/odom"

**Causa:** La simulación del dron no está corriendo.

**Solución:**
```bash
# Terminal 1: SIEMPRE iniciar esto primero
ros2 launch sjtu_drone_bringup launchVelodyne.launch.py

# Verificar que el tópico existe
ros2 topic list | grep odom
```

---

### ❌ El dron no se mueve

**Diagnóstico:**
```bash
# ¿Se están publicando comandos?
ros2 topic echo /simple_drone/cmd_vel

# ¿El nodo está corriendo?
ros2 node list | grep rrt_controller

# Ver logs del nodo
ros2 node info /rrt_controller
```

**Solución:**
- Verificar que el controlador encontró un camino (ver logs)
- Verificar que el objetivo sea alcanzable
- Reducir distancia al objetivo

---

### ❌ RRT no encuentra camino

**Causa:** Objetivo bloqueado o parámetros muy restrictivos.

**Solución 1:** Objetivo más cercano
```bash
ros2 launch drone_rrt_controller rrt_controller.launch.py \
    goal_x:=3.0 goal_y:=2.0 goal_z:=1.0
```

**Solución 2:** Ajustar parámetros en `config.py`
```python
RRT_CONFIG = {
    'seedsPerAxis': 5,          # Reducir para más rápido
    'maxIterations': 5000,      # Aumentar para más intentos
    'goalBias': 0.2,            # Aumentar sesgo
}
```

---

### ❌ Error al compilar: package.xml duplicado

**Solución:**
```bash
nano ~/rrt_mvb/src/drone_rrt_controller/package.xml
```

Asegurar que solo hay **UNA** línea al inicio:
```xml
<?xml version="1.0"?>
```

**NO** debe haber dos líneas como:
```xml
<?xml version="1.0"?>
<?xml version="1.0"?>  <!-- ❌ ELIMINAR ESTA -->
```

---

### ❌ El dron vuela erráticamente

**Causa:** Frecuencia de control muy alta o velocidades inadecuadas.

**Solución:** Ajustar en `config.py`
```python
VELOCIDADES_DRONE = {
    'Vx': 0.3,      # Reducir velocidad
    'Vy': 0.01,
    'Vz': 0.0,
    'w': 0.0
}
```

O cambiar frecuencia en launch:
```bash
ros2 launch drone_rrt_controller rrt_controller.launch.py \
    control_frequency:=5.0  # Reducir de 10 a 5 Hz
```

---

## 📊 Ejemplos de Uso

### Ejemplo 1: Vuelo Básico

```bash
# Terminal 1
ros2 launch sjtu_drone_bringup launchVelodyne.launch.py

# Terminal 2
ros2 launch drone_rrt_controller rrt_controller.launch.py

# Terminal 3 (RViz)
rviz2
```

---

### Ejemplo 2: Objetivo Personalizado

```bash
# Terminal 1
ros2 launch sjtu_drone_bringup launchVelodyne.launch.py

# Terminal 2: Volar a punto específico
ros2 launch drone_rrt_controller rrt_controller.launch.py \
    goal_x:=10.0 \
    goal_y:=5.0 \
    goal_z:=2.0
```

---

### Ejemplo 3: Prueba con Cubo Simple

```bash
# Terminal 1
ros2 launch sjtu_drone_bringup launchVelodyne.launch.py

# Terminal 2: Usar escenario simple
ros2 launch drone_rrt_controller rrt_controller.launch.py \
    data_file:=cubo_directo.pkl \
    goal_x:=5.0 \
    goal_y:=2.5 \
    goal_z:=1.0
```

---

## 🎓 Conceptos ROS2

### ¿Qué es un NODO?
Un **programa ejecutable** que realiza una tarea específica.
- Ejemplo: `rrt_controller` es un nodo que planifica caminos.

### ¿Qué es un TÓPICO?
Un **canal de comunicación** entre nodos.
- Ejemplo: `/simple_drone/odom` transporta la posición del dron.

### ¿Cómo funciona?
```
Simulación del Dron (nodo)
    ↓ publica
/simple_drone/odom (tópico)
    ↓ suscribe
Controlador RRT (nodo)
    ↓ publica
/simple_drone/cmd_vel (tópico)
    ↓ suscribe
Simulación del Dron (nodo) → mueve el dron
```

---

## 📚 Documentación Adicional

- **QUICK_START.md** - Guía rápida de inicio
- **RESUMEN_FINAL.md** - Explicación de conceptos ROS2
- **INSTALACION.md** - Guía detallada de instalación
- **INDICE.md** - Índice de todos los documentos

---

## 🔄 Ciclo de Desarrollo

```bash
# 1. Editar código
nano ~/rrt_mvb/src/drone_rrt_controller/drone_rrt_controller/config.py

# 2. Recompilar
cd ~/rrt_mvb
colcon build --packages-select drone_rrt_controller

# 3. Source
source install/setup.bash

# 4. Ejecutar
ros2 launch drone_rrt_controller rrt_controller.launch.py
```

---

## 💡 Mejores Prácticas

1. **SIEMPRE** iniciar la simulación del dron primero
2. **SIEMPRE** hacer `source install/setup.bash` después de compilar
3. Usar el **nodo de prueba** primero para verificar comunicación
4. **Visualizar en RViz** para debugging
5. Empezar con **objetivos cercanos** y aumentar gradualmente
6. Revisar los **logs del nodo** si algo falla

---

## 🚀 Comandos de Referencia Rápida

```bash
# Iniciar todo el sistema
ros2 launch sjtu_drone_bringup launchVelodyne.launch.py  # Terminal 1
ros2 launch drone_rrt_controller rrt_controller.launch.py # Terminal 2

# Verificaciones
ros2 topic list                          # Ver tópicos activos
ros2 node list                           # Ver nodos activos
ros2 pkg list | grep drone_rrt           # Verificar paquete

# Debugging
ros2 topic echo /simple_drone/odom       # Ver odometría
ros2 topic echo /simple_drone/cmd_vel    # Ver comandos
ros2 node info /rrt_controller           # Info del nodo

# Recompilar
cd ~/rrt_mvb
colcon build --packages-select drone_rrt_controller
source install/setup.bash
```

---

## 👨‍💻 Autor

Sistema de navegación autónoma con RRT
- Traducido de MATLAB a Python
- Integrado en ROS2
- Compatible con dron SJTU

---

## 📄 Licencia

MIT License - Libre para uso educativo y de investigación

---

## ✅ Checklist de Éxito

Tu sistema funciona correctamente cuando:

- [ ] `ros2 pkg list` muestra `drone_rrt_controller`
- [ ] Simulación del dron SJTU inicia sin errores
- [ ] `test_controller` imprime odometría del dron
- [ ] `rrt_controller` encuentra un camino
- [ ] El dron se mueve en la simulación
- [ ] RViz muestra el camino planificado
- [ ] El dron llega al objetivo sin colisiones

---

**🚁 ¡Sistema listo para navegación autónoma! ✨**

Para comenzar, ve a **QUICK_START.md** o ejecuta:
```bash
ros2 launch sjtu_drone_bringup launchVelodyne.launch.py
```