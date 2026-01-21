# 📥 INSTALACIÓN DEL PAQUETE drone_rrt_controller

## 🎯 Archivo: drone_rrt_controller.tar.gz

Este archivo contiene el paquete ROS2 completo listo para usar.

---

## 🚀 Instalación Rápida (3 minutos)

### Paso 1: Descomprimir el Paquete

```bash
# Ir a tu workspace de ROS2 (créalo si no existe)
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# Descomprimir el paquete
tar -xzf /ruta/a/drone_rrt_controller.tar.gz
```

### Paso 2: Instalar Dependencias

```bash
# Dependencias de Python
pip3 install numpy scipy matplotlib

# Dependencias de ROS2 (si no las tienes)
sudo apt update
sudo apt install ros-$ROS_DISTRO-nav-msgs
sudo apt install ros-$ROS_DISTRO-geometry-msgs
sudo apt install ros-$ROS_DISTRO-visualization-msgs
```

### Paso 3: Compilar

```bash
cd ~/ros2_ws
colcon build --packages-select drone_rrt_controller
source install/setup.bash
```

---

## ✅ Verificación

Verifica que todo esté instalado correctamente:

```bash
# Verificar que el paquete existe
ros2 pkg list | grep drone_rrt_controller

# Deberías ver:
# drone_rrt_controller
```

---

## 🧪 Prueba Inicial

### Opción 1: Nodo de Prueba Simple

```bash
# Terminal 1: Tu simulación de dron (si tienes)
# ...

# Terminal 2: Nodo de prueba
ros2 launch drone_rrt_controller test_controller.launch.py
```

**Salida esperada:**
```
[test_controller]: ✓ Nodo de prueba iniciado
[test_controller]:   Escuchando: /simple_drone/odom
[test_controller]:   Publicando: /simple_drone/cmd_vel
```

### Opción 2: Controlador RRT Completo

```bash
ros2 launch drone_rrt_controller rrt_controller.launch.py
```

---

## 📁 Contenido del Paquete

Después de descomprimir, tendrás:

```
drone_rrt_controller/
├── README.md                       ← Documentación completa
├── QUICK_START.md                  ← Guía rápida
├── RESUMEN_FINAL.md                ← Resumen del sistema
├── INSTALACION.md                  ← Este archivo
├── package.xml                     ← Metadatos ROS2
├── setup.py                        ← Setup Python
├── setup.cfg                       ← Configuración
├── install.sh                      ← Script de instalación
│
├── launch/                         ← Archivos launch
│   ├── rrt_controller.launch.py
│   └── test_controller.launch.py
│
├── config/                         ← Configuraciones
│
├── resource/                       ← Recursos del paquete
│
└── drone_rrt_controller/          ← Código Python
    ├── __init__.py
    ├── rrt_controller_node.py     ← Nodo principal ⭐
    ├── test_controller.py         ← Nodo de prueba
    ├── rrt_planner.py             ← Algoritmo RRT
    ├── funciones_laser.py         ← Procesamiento LIDAR
    ├── funciones_obstaculos.py    ← Manejo de obstáculos
    ├── funciones_rrt.py           ← Utilidades RRT
    ├── config.py                  ← Configuración
    ├── ventana1.pkl               ← Datos de obstáculos
    └── cubo_directo.pkl           ← Cubo simple
```

---

## 🔧 Configuración Inicial

### Configurar ROS2 (si no lo has hecho)

```bash
# Agregar al ~/.bashrc
echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### Verificar Tópicos del Dron

Tu simulación de dron debe publicar en:
- `/simple_drone/odom` (nav_msgs/Odometry)

Y suscribirse a:
- `/simple_drone/cmd_vel` (geometry_msgs/Twist)

Para verificar:
```bash
ros2 topic list | grep simple_drone
```

---

## 📚 Documentación

El paquete incluye 3 archivos de documentación:

1. **README.md**: Documentación técnica completa
   - Descripción detallada de cada componente
   - API de los nodos
   - Parámetros configurables
   - Solución de problemas

2. **QUICK_START.md**: Guía rápida de inicio
   - Comandos básicos
   - Ejemplos de uso
   - Tips y trucos

3. **RESUMEN_FINAL.md**: Resumen del sistema
   - Conceptos ROS2
   - Diferencias Python vs ROS2
   - Flujo de comunicación
   - Checklist de verificación

---

## 🎯 Primeros Pasos Recomendados

### 1. Leer la Documentación
```bash
cd ~/ros2_ws/src/drone_rrt_controller
cat QUICK_START.md
```

### 2. Probar Nodo de Verificación
```bash
ros2 launch drone_rrt_controller test_controller.launch.py
```

### 3. Ejecutar Controlador RRT
```bash
ros2 launch drone_rrt_controller rrt_controller.launch.py
```

### 4. Visualizar en RViz
```bash
rviz2
```

---

## 🐛 Solución de Problemas

### Error: "Package not found"
```bash
# Solución: Recompilar y source
cd ~/ros2_ws
colcon build --packages-select drone_rrt_controller
source install/setup.bash
```

### Error: "No module named 'numpy'"
```bash
# Solución: Instalar dependencias Python
pip3 install numpy scipy matplotlib
```

### Error: "Topic /simple_drone/odom not found"
```bash
# Solución: La simulación del dron no está corriendo
# O el nombre del tópico es diferente
# Verificar tópicos disponibles:
ros2 topic list
```

---

## 📞 Comandos Útiles

```bash
# Ver todos los paquetes ROS2
ros2 pkg list

# Ver ejecutables del paquete
ros2 pkg executables drone_rrt_controller

# Ver información de un nodo activo
ros2 node info /rrt_controller

# Ver tópicos activos
ros2 topic list

# Ver mensajes en un tópico
ros2 topic echo /simple_drone/odom

# Ver estructura de un mensaje
ros2 interface show nav_msgs/msg/Odometry
```

---

## 🎓 Siguiente Nivel

Una vez que el sistema básico funcione:

1. **Personalizar objetivos**
   ```bash
   ros2 launch drone_rrt_controller rrt_controller.launch.py \
       goal_x:=6.0 goal_y:=3.0 goal_z:=1.5
   ```

2. **Ajustar parámetros del RRT**
   - Editar `config.py`
   - Cambiar `seedsPerAxis`, `stepSize`, etc.

3. **Integrar con tu simulación específica**
   - Modificar nombres de tópicos si necesario
   - Ajustar tipos de mensajes

4. **Agregar funcionalidades**
   - Replanificación dinámica
   - Múltiples waypoints
   - Integración con LIDAR real

---

## ✅ Checklist de Instalación

- [ ] Paquete descomprimido en `~/ros2_ws/src/`
- [ ] Dependencias Python instaladas
- [ ] Dependencias ROS2 instaladas
- [ ] Paquete compilado con `colcon build`
- [ ] Workspace sourced: `source install/setup.bash`
- [ ] Verificación: `ros2 pkg list | grep drone_rrt_controller`
- [ ] Nodo de prueba ejecuta sin errores
- [ ] Simulación de dron corriendo
- [ ] Tópicos verificados con `ros2 topic list`

---

## 🎉 ¡Listo!

Si completaste todos los pasos, tu sistema está listo para usar.

**Siguiente paso:** Ver **QUICK_START.md** para comenzar a usar el sistema.

---

## 💡 Tip Final

Siempre que abras una terminal nueva para trabajar con ROS2:

```bash
source ~/ros2_ws/install/setup.bash
```

O mejor aún, agrégalo a tu `~/.bashrc`:

```bash
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
```

---

**¡Disfruta tu sistema de control de drones con ROS2! 🚁✨**
