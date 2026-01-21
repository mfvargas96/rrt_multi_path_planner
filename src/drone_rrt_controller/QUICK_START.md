# 🚀 GUÍA RÁPIDA DE INICIO

## ⚡ Instalación en 3 Pasos

### 1. Copiar el paquete
```bash
# Copiar la carpeta drone_rrt_controller a tu workspace
cp -r drone_rrt_controller ~/ros2_ws/src/
```

### 2. Compilar
```bash
cd ~/ros2_ws
colcon build --packages-select drone_rrt_controller
source install/setup.bash
```

### 3. Probar
```bash
# Nodo de prueba simple
ros2 launch drone_rrt_controller test_controller.launch.py
```

---

## 🎯 Uso Básico

### Escenario 1: Verificar Comunicación con el Dron

```bash
# Terminal 1: Tu simulación de dron
# (comando de tu simulación aquí)

# Terminal 2: Nodo de prueba
ros2 launch drone_rrt_controller test_controller.launch.py
```

**Deberías ver:**
```
[test_controller]: ✓ Nodo de prueba iniciado
[test_controller]: Posición dron: X=0.00, Y=0.00, Z=0.00
```

---

### Escenario 2: Control RRT Básico

```bash
# Terminal 1: Tu simulación de dron
# (comando de tu simulación aquí)

# Terminal 2: Controlador RRT
ros2 launch drone_rrt_controller rrt_controller.launch.py
```

**Deberías ver:**
```
[rrt_controller]: ✓ Nodo RRT Controller iniciado
[rrt_controller]: ✓ Obstáculos procesados: 16 obstáculos
[rrt_controller]: 🔄 Computando camino RRT...
[rrt_controller]: ✅ Camino encontrado con 8 puntos
[rrt_controller]: → Waypoint 1/8
```

---

### Escenario 3: Con Objetivo Personalizado

```bash
ros2 launch drone_rrt_controller rrt_controller.launch.py \
    goal_x:=6.0 \
    goal_y:=3.0 \
    goal_z:=1.5
```

---

## 🔍 Comandos Útiles

### Ver tópicos
```bash
ros2 topic list
```

### Ver odometría del dron
```bash
ros2 topic echo /simple_drone/odom
```

### Ver comandos de velocidad
```bash
ros2 topic echo /simple_drone/cmd_vel
```

### Ver información del nodo
```bash
ros2 node info /rrt_controller
```

---

## 📊 Visualización en RViz

```bash
# 1. Abrir RViz
rviz2

# 2. Configurar:
#    - Fixed Frame: world
#    - Add → Path → Topic: /rrt_path
#    - Add → MarkerArray → Topic: /obstacles
#    - Add → Marker → Topic: /goal_marker
```

---

## ⚙️ Parámetros Principales

| Parámetro | Descripción | Por defecto |
|-----------|-------------|-------------|
| `goal_x` | X del objetivo | 5.0 |
| `goal_y` | Y del objetivo | 2.5 |
| `goal_z` | Z del objetivo | 1.0 |
| `data_file` | Archivo de obstáculos | ventana1.pkl |

---

## 🐛 Troubleshooting Rápido

### ❌ "No message on /simple_drone/odom"
**Solución:** Verifica que la simulación del dron esté corriendo

### ❌ "No se encuentra el archivo ventana1.pkl"
**Solución:** Los archivos .pkl deben estar en el directorio del paquete (ya incluidos)

### ❌ El dron no se mueve
**Solución:** 
1. Verifica que se publiquen comandos: `ros2 topic echo /simple_drone/cmd_vel`
2. Revisa los logs del nodo

### ❌ RRT no encuentra camino
**Solución:** El objetivo puede estar bloqueado. Prueba con otro objetivo:
```bash
ros2 launch drone_rrt_controller rrt_controller.launch.py \
    goal_x:=4.0 goal_y:=2.0 goal_z:=1.0
```

---

## 📁 Estructura del Paquete

```
drone_rrt_controller/
├── README.md                    ← Documentación completa
├── QUICK_START.md              ← Este archivo
├── install.sh                   ← Script de instalación
├── package.xml                  ← Metadatos ROS2
├── setup.py                     ← Setup Python
└── drone_rrt_controller/
    ├── rrt_controller_node.py  ← Nodo principal ⭐
    ├── test_controller.py      ← Nodo de prueba 🧪
    ├── rrt_planner.py          ← Algoritmo RRT
    ├── ventana1.pkl            ← Datos de obstáculos
    └── cubo_directo.pkl        ← Cubo simple
```

---

## 🎓 Próximos Pasos

1. ✅ Probar nodo de verificación
2. ✅ Ejecutar controlador RRT básico
3. ✅ Visualizar en RViz
4. ⬜ Personalizar objetivos
5. ⬜ Ajustar parámetros RRT (ver README.md)
6. ⬜ Integrar con tu simulación específica

---

## 💡 Tips

- **Siempre** haz `source install/setup.bash` en cada terminal nueva
- Usa el **nodo de prueba** primero para verificar comunicación
- **RViz** es muy útil para ver qué está pasando
- Los **logs** del nodo muestran todo el proceso

---

## 📞 Más Información

Ver **README.md** para:
- Documentación completa
- Configuración avanzada
- Ejemplos detallados
- Solución de problemas

---

**¡Listo para despegar! 🚁✨**
