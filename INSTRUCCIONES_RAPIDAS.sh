# ============================================================
# INSTRUCCIONES RÁPIDAS DE INSTALACIÓN
# ============================================================

# IMPORTANTE: Antes de compilar, corrige el package.xml
# Cambia la línea 4 de:
#   <n>drone_rrt_controller</n>
# A:
#   <name>drone_rrt_controller</name>
#
# (El sistema de chat transformó "name" a "n" automáticamente)

# ============================================================
# PASO 1: Copiar el paquete
# ============================================================
mkdir -p ~/rrt_mvb/src
cp -r drone_rrt_controller ~/rrt_mvb/src/

# ============================================================
# PASO 2: Corregir package.xml (IMPORTANTE)
# ============================================================
sed -i 's/<n>drone_rrt_controller<\/n>/<name>drone_rrt_controller<\/name>/g' ~/rrt_mvb/src/drone_rrt_controller/package.xml

# ============================================================
# PASO 3: Compilar
# ============================================================
cd ~/rrt_mvb
colcon build --packages-select drone_rrt_controller
source install/setup.bash

# ============================================================
# PASO 4: Ejecutar
# ============================================================

# Terminal 1 - Simulación
ros2 launch sjtu_drone_bringup launchVelodyne.launch.py

# Terminal 2 - (Opcional) Spawnear cubo
python3 ~/rrt_mvb/src/drone_rrt_controller/drone_rrt_controller/spawn_cube.py --x 5.0 --y 0.0 --z 1.5 --size 3.0

# Terminal 3 - Joystick + RRT
ros2 launch drone_rrt_controller rrt_joystick.launch.py goal_x:=5.0 goal_y:=0.0 goal_z:=1.5

# Terminal 4 - RViz (opcional)
rviz2
# Añadir: MarkerArray -> /rrt/markers
# Añadir: Path -> /rrt/path

# ============================================================
# TOPICS GENERADOS
# ============================================================
# /rrt/path          - nav_msgs/Path con waypoints
# /rrt/markers       - Visualización en RViz
# /rrt/goal          - Marker del objetivo
# /tmp/rrt_waypoints.txt - Archivo con waypoints

# ============================================================
# PARÁMETROS DISPONIBLES
# ============================================================
# goal_x:=5.0         - Coordenada X del goal
# goal_y:=0.0         - Coordenada Y del goal  
# goal_z:=1.5         - Coordenada Z del goal
# rrt_rate_ms:=100    - Frecuencia del RRT (ms)
# safety_margin:=0.5  - Margen de seguridad (m)
# max_iterations:=1000 - Iteraciones máximas

# ============================================================
# EJEMPLO COMPLETO
# ============================================================
ros2 launch drone_rrt_controller rrt_joystick.launch.py \
    goal_x:=10.0 \
    goal_y:=5.0 \
    goal_z:=2.0 \
    rrt_rate_ms:=100 \
    safety_margin:=0.5
