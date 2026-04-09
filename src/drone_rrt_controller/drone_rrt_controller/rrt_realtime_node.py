#!/usr/bin/env python3
"""
=============================================================================
 RRT Realtime Node V8d — Intent-Aware con KD-Tree y Filtro de Suelo Robusto
=============================================================================

NODO ROS2 que planifica trayectorias en tiempo real para un drone SJTU
usando el algoritmo RRT con sesgo de intención por joystick Xbox.

ARQUITECTURA:
    ┌─────────┐    ┌──────────┐    ┌──────────────┐
    │ /joy    │───▶│ joy_cb   │───▶│ v_user (3D)  │
    └─────────┘    └──────────┘    │ magnitude    │
                                    └──────┬───────┘
    ┌─────────┐    ┌──────────┐           │
    │ /odom   │───▶│ odom_cb  │───▶ pos, yaw
    └─────────┘    └──────────┘           │
                                    ┌─────▼───────┐
    ┌─────────┐    ┌──────────┐    │              │    ┌──────────┐
    │ /velodyne│──▶│ lidar_cb │───▶│ rrt_timer_cb │───▶│ /rrt/path│
    └─────────┘    └──────────┘    │              │    └──────────┘
                   │ obstacles │───▶│  run_rrt()   │
                   └──────────┘    └──────────────┘

FLUJO DE DATOS:
    1. joy_callback:   Lee axes[4,3,1] del Xbox → calcula v_user en world-frame
    2. lidar_callback: Procesa nube de puntos → detecta obstáculos (bounding boxes)
    3. rrt_timer (20Hz): Ejecuta RRT con start=pos, goal=goal_real,
                         sesgo=v_user, obstáculos=boxes → publica path

CORRECCIONES SOBRE V7:
    - Mapeo de ejes CORRECTO (= generadorTopicoDesdeXbox.py)
    - Filtro de suelo RELATIVO al dron (evita falsos por inclinación)
    - Obstáculos PERSISTEN cuando LIDAR se rechaza por tilt
    - RRT NO genera línea recta cuando falla (path persiste)
    - KD-Tree en planner para búsqueda O(log n) vs O(n)
    - step_size=1.0m y max_iter=150 para ejecución <30ms

=============================================================================
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped, Point
from sensor_msgs.msg import PointCloud2, Joy
from visualization_msgs.msg import Marker, MarkerArray

import numpy as np
import struct
import time
from threading import Lock

from drone_rrt_controller.rrt_planner import RrtPlanner


class RRTRealtimeNode(Node):
    """
    Nodo ROS2 que combina detección de obstáculos por LIDAR, intención
    del operador por joystick, y planificación RRT en tiempo real.
    
    Publica:
        /rrt/path       (Path)         — Trayectoria calculada
        /rrt/markers    (MarkerArray)  — Path como LINE_STRIP verde
        /rrt/obstacles  (MarkerArray)  — Bounding boxes de obstáculos
        /rrt/intention  (Marker)       — Flecha cyan de intención
        /rrt/goal       (Marker)       — Esfera roja del goal
    
    Suscribe:
        /simple_drone/odom             — Posición y orientación del dron
        /simple_drone/velodyne_points  — Nube de puntos LIDAR
        /joy                           — Ejes del joystick Xbox
    """
    
    def __init__(self):
        super().__init__('rrt_realtime_node')
        
        # ==============================================================
        # DECLARACIÓN DE PARÁMETROS ROS2
        # Todos se pueden sobreescribir desde el launch file:
        #   ros2 launch ... goal_x:=15.0 step_size:=0.8
        # ==============================================================
        
        # --- Objetivo ---
        self.declare_parameter('goal_x', 10.0)   # Coordenada X del destino (m)
        self.declare_parameter('goal_y', 0.0)    # Coordenada Y del destino (m)
        self.declare_parameter('goal_z', 1.5)    # Coordenada Z del destino (m)
        
        # --- Timing del RRT ---
        self.declare_parameter('rrt_rate_ms', 50) # Período del timer RRT (ms)
                                                   # 50ms = 20 Hz máximo
        
        # --- Parámetros del algoritmo RRT ---
        self.declare_parameter('safety_margin', 0.5)   # Margen de seguridad
                                                        # alrededor de obstáculos (m)
        self.declare_parameter('max_iterations', 150)   # Iteraciones máx por ciclo
        self.declare_parameter('step_size', 1.0)        # Paso de extensión del árbol (m)
        self.declare_parameter('goal_bias', 0.10)       # P(muestrear goal) = 10%
        self.declare_parameter('seeds_per_axis', 5)     # Semillas para treesMax
        self.declare_parameter('waypoints_file', '/tmp/rrt_waypoints.txt')
        
        # --- Filtrado LIDAR ---
        self.declare_parameter('min_distance_xy', 0.8)      # Mínimo XY para eliminar
                                                              # retornos del cuerpo (m)
        self.declare_parameter('max_distance_xy', 12.0)     # Alcance máximo (m)
        self.declare_parameter('min_height_global', 0.3)    # Altura global mín (m)
        self.declare_parameter('min_height_below_drone', 0.5) # Descarta puntos más de
                                                               # 0.5m DEBAJO del dron
        self.declare_parameter('min_cluster_points', 8)     # Puntos mín para cluster
        self.declare_parameter('min_cluster_height', 0.2)   # Altura mín de cluster (m)
        self.declare_parameter('voxel_size', 0.3)           # Tamaño de voxel (m)
        
        # --- Intención del operador ---
        self.declare_parameter('intention_bias', 0.75)       # P máx de muestreo en cono
        self.declare_parameter('intention_horizon', 5.0)     # Alcance del cono (m)
        self.declare_parameter('intention_spread', 0.4)      # σ lateral nominal (m)
        self.declare_parameter('spread_compression', 0.7)    # Compresión de σ con mag
        self.declare_parameter('intention_lim_expand', 4.0)  # Expansión de límites (m)
        self.declare_parameter('joy_deadband', 0.10)         # Zona muerta del stick
        
        # --- Mapeo de ejes Xbox (= generadorTopicoDesdeXbox.py) ---
        # axes[4] = Right Stick Vertical  → adelante/atrás  (= X en generador)
        # axes[3] = Right Stick Horizontal → izquierda/derecha (= Y en generador)
        # axes[1] = Left Stick Vertical   → arriba/abajo    (= Z en generador)
        self.declare_parameter('joy_axis_fwd', 4)
        self.declare_parameter('joy_axis_lat', 3)
        self.declare_parameter('joy_axis_vert', 1)
        self.declare_parameter('joy_invert_fwd', False)
        self.declare_parameter('joy_invert_lat', False)
        self.declare_parameter('joy_invert_vert', False)
        
        # --- Filtro de inclinación ---
        # Si pitch o roll > este valor, se descarta el frame LIDAR completo
        # pero los obstáculos anteriores se MANTIENEN (no se borran)
        self.declare_parameter('max_tilt_deg', 15.0)
        
        # ==============================================================
        # LECTURA DE PARÁMETROS
        # ==============================================================
        self.goal_x = self.get_parameter('goal_x').value
        self.goal_y = self.get_parameter('goal_y').value
        self.goal_z = self.get_parameter('goal_z').value
        self.rrt_rate_ms = self.get_parameter('rrt_rate_ms').value
        self.safety_margin = self.get_parameter('safety_margin').value
        self.max_iterations = self.get_parameter('max_iterations').value
        self.step_size = self.get_parameter('step_size').value
        self.goal_bias = self.get_parameter('goal_bias').value
        self.seeds_per_axis = self.get_parameter('seeds_per_axis').value
        self.waypoints_file = self.get_parameter('waypoints_file').value
        
        self.min_distance_xy = self.get_parameter('min_distance_xy').value
        self.max_distance_xy = self.get_parameter('max_distance_xy').value
        self.min_height_global = self.get_parameter('min_height_global').value
        self.min_height_below_drone = self.get_parameter('min_height_below_drone').value
        self.min_cluster_points = self.get_parameter('min_cluster_points').value
        self.min_cluster_height = self.get_parameter('min_cluster_height').value
        self.voxel_size = self.get_parameter('voxel_size').value
        
        self.intention_bias = self.get_parameter('intention_bias').value
        self.intention_horizon = self.get_parameter('intention_horizon').value
        self.intention_spread = self.get_parameter('intention_spread').value
        self.spread_compression = self.get_parameter('spread_compression').value
        self.intention_lim_expand = self.get_parameter('intention_lim_expand').value
        self.joy_deadband = self.get_parameter('joy_deadband').value
        
        self.joy_axis_fwd = self.get_parameter('joy_axis_fwd').value
        self.joy_axis_lat = self.get_parameter('joy_axis_lat').value
        self.joy_axis_vert = self.get_parameter('joy_axis_vert').value
        self.joy_invert_fwd = self.get_parameter('joy_invert_fwd').value
        self.joy_invert_lat = self.get_parameter('joy_invert_lat').value
        self.joy_invert_vert = self.get_parameter('joy_invert_vert').value
        
        # Convertir grados a radianes para comparación con euler angles
        self.max_tilt_rad = np.radians(self.get_parameter('max_tilt_deg').value)
        
        # Goal como vector numpy para cálculos
        self.goal_point = np.array([self.goal_x, self.goal_y, self.goal_z])
        
        # ==============================================================
        # ESTADO INTERNO (protegido por Lock para thread-safety)
        # ==============================================================
        self.current_position = None    # np.array [x, y, z] del dron
        self.current_yaw = 0.0         # Orientación yaw (rad)
        self.current_pitch = 0.0       # Inclinación pitch (rad)
        self.current_roll = 0.0        # Inclinación roll (rad)
        self.obstacle_boxes = []       # Lista de AABB (x0,y0,z0,x1,y1,z1)
        self.v_user = None             # Vector intención unitario world-frame
        self.v_user_magnitude = 0.0    # Deflexión normalizada [0, 1]
        self.data_lock = Lock()        # Mutex para acceso concurrente
        self.path_count = 0            # Contador de paths generados
        self.last_valid_path = None    # Último path exitoso (persistencia)
        
        # --- Contadores de diagnóstico (se resetean cada 2s) ---
        self.joy_msg_count = 0         # Mensajes de /joy recibidos
        self.last_joy_axes = []        # Último array de ejes crudos
        self.rrt_fail_count = 0        # RRT que no encontraron camino
        self.rrt_success_count = 0     # RRT exitosos
        self.last_obs_count = 0        # Obstáculos detectados
        self.lidar_accepted = 0        # Frames LIDAR procesados
        self.lidar_rejected_tilt = 0   # Frames descartados por inclinación
        
        # ==============================================================
        # QoS PARA LIDAR (Best Effort, keep last 1)
        # El Velodyne publica a alta frecuencia, solo necesitamos el último
        # ==============================================================
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=1)
        
        # ==============================================================
        # SUSCRIPTORES
        # ==============================================================
        
        # Odometría del dron (posición + orientación)
        self.odom_sub = self.create_subscription(
            Odometry, '/simple_drone/odom', self.odom_callback, 10)
        
        # Nube de puntos del Velodyne LIDAR
        self.lidar_sub = self.create_subscription(
            PointCloud2, '/simple_drone/velodyne_points',
            self.lidar_callback, sensor_qos)
        
        # Joystick Xbox (publicado por joy_node)
        self.joy_sub = self.create_subscription(
            Joy, '/joy', self.joy_callback, 10)
        
        # ==============================================================
        # PUBLICADORES
        # ==============================================================
        self.path_pub = self.create_publisher(Path, '/rrt/path', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/rrt/markers', 10)
        self.goal_marker_pub = self.create_publisher(Marker, '/rrt/goal', 10)
        self.obstacles_pub = self.create_publisher(MarkerArray, '/rrt/obstacles', 10)
        self.intention_pub = self.create_publisher(Marker, '/rrt/intention', 10)
        
        # ==============================================================
        # TIMERS
        # ==============================================================
        
        # Timer principal: ejecuta RRT cada rrt_rate_ms
        self.rrt_timer = self.create_timer(
            self.rrt_rate_ms / 1000.0, self.rrt_timer_callback)
        
        # Timer de visualización de intención (10 Hz)
        self.intention_viz_timer = self.create_timer(
            0.1, self.publish_intention_marker)
        
        # Timer de diagnóstico (cada 2 segundos)
        self.diag_timer = self.create_timer(2.0, self.diagnostic_callback)
        
        # ==============================================================
        # LOG DE INICIO
        # ==============================================================
        self.get_logger().info('=' * 60)
        self.get_logger().info('🚁 RRT V8d - INTENT-AWARE + KD-TREE + GROUND FIX')
        self.get_logger().info(f'📍 Goal: [{self.goal_x}, {self.goal_y}, {self.goal_z}]')
        self.get_logger().info(f'🎮 Axis: fwd=ax[{self.joy_axis_fwd}] '
                               f'lat=ax[{self.joy_axis_lat}] '
                               f'vert=ax[{self.joy_axis_vert}]')
        self.get_logger().info(f'🔧 Ground: global>{self.min_height_global}m '
                               f'AND above drone-{self.min_height_below_drone}m')
        self.get_logger().info(f'🔧 Tilt gate: {np.degrees(self.max_tilt_rad):.0f}°')
        self.get_logger().info(f'⏱  RRT: {self.rrt_rate_ms}ms / '
                               f'{self.max_iterations} iter / '
                               f'step={self.step_size}m / KD-Tree')
        self.get_logger().info('=' * 60)
        
        # Publicar marker del goal (se repite cada 1s)
        self.publish_goal_marker()
    
    # ==================================================================
    #  CONVERSIÓN QUATERNION → EULER (Convención ZYX)
    # ==================================================================
    
    def quaternion_to_euler(self, q):
        """
        Convierte quaternion a ángulos de Euler (roll, pitch, yaw).
        
        Usa convención ZYX (yaw-pitch-roll). El pitch se clampea
        con np.clip para evitar NaN en arcsin.
        
        Args:
            q: Quaternion con campos w, x, y, z.
        
        Returns:
            tuple: (roll, pitch, yaw) en radianes.
        """
        # Roll (rotación en X)
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x**2 + q.y**2)
        roll = np.arctan2(sinr_cosp, cosr_cosp)
        
        # Pitch (rotación en Y) — clampeado para estabilidad numérica
        sinp = np.clip(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0)
        pitch = np.arcsin(sinp)
        
        # Yaw (rotación en Z)
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y**2 + q.z**2)
        yaw = np.arctan2(siny_cosp, cosy_cosp)
        
        return roll, pitch, yaw
    
    # ==================================================================
    #  DIAGNÓSTICO PERIÓDICO (cada 2 segundos)
    # ==================================================================
    
    def diagnostic_callback(self):
        """
        Imprime estado del sistema cada 2 segundos:
        - Estado del joystick (ejes, v_user, magnitud)
        - Tasa de éxito del RRT
        - Frames LIDAR aceptados vs rechazados por tilt
        - Número de obstáculos detectados
        """
        with self.data_lock:
            v = self.v_user.copy() if self.v_user is not None else None
            mag = self.v_user_magnitude
        
        if self.joy_msg_count == 0:
            self.get_logger().warn('⚠️  NO /joy msgs')
        else:
            n = len(self.last_joy_axes)
            fwd_v = f'{self.last_joy_axes[self.joy_axis_fwd]:.2f}' \
                if self.joy_axis_fwd < n else '?'
            lat_v = f'{self.last_joy_axes[self.joy_axis_lat]:.2f}' \
                if self.joy_axis_lat < n else '?'
            
            joy_str = f'fwd={fwd_v} lat={lat_v}'
            if v is not None:
                joy_str += f' v=[{v[0]:.2f},{v[1]:.2f},{v[2]:.2f}] mag={mag:.2f}'
            else:
                joy_str += ' CENTRADO'
            
            self.get_logger().info(
                f'🎮 {joy_str} | '
                f'RRT {self.rrt_success_count}ok/{self.rrt_fail_count}fail | '
                f'LIDAR {self.lidar_accepted}ok/{self.lidar_rejected_tilt}tilt | '
                f'obs={self.last_obs_count}')
        
        # Resetear contadores
        self.joy_msg_count = 0
        self.rrt_success_count = 0
        self.rrt_fail_count = 0
        self.lidar_accepted = 0
        self.lidar_rejected_tilt = 0
    
    # ==================================================================
    #  CALLBACK DE ODOMETRÍA
    # ==================================================================
    
    def odom_callback(self, msg):
        """
        Actualiza posición y orientación del dron desde /simple_drone/odom.
        
        Protegido por Lock porque se accede desde múltiples timers.
        """
        with self.data_lock:
            self.current_position = np.array([
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                msg.pose.pose.position.z
            ])
            q = msg.pose.pose.orientation
            self.current_roll, self.current_pitch, self.current_yaw = \
                self.quaternion_to_euler(q)
    
    # ==================================================================
    #  CALLBACK DEL JOYSTICK
    # ==================================================================
    
    def joy_callback(self, msg):
        """
        Extrae intención de DESPLAZAMIENTO LINEAL del joystick Xbox.
        
        Mapeo de ejes (idéntico a generadorTopicoDesdeXbox.py):
            axes[4] (Right Stick Vert)  → fwd   (adelante/atrás)
            axes[3] (Right Stick Horz)  → lat   (izquierda/derecha)
            axes[1] (Left Stick Vert)   → vert  (arriba/abajo)
        
        Yaw (axes[3] de rotación) NO se usa — solo traslación lineal.
        
        Procesamiento:
            1. Leer ejes configurables
            2. Aplicar inversiones si configuradas
            3. Aplicar deadband por eje
            4. Calcular magnitud y dirección
            5. Rotar de body-frame a world-frame usando yaw del dron
            6. Normalizar a vector unitario + magnitud [0,1]
        """
        self.joy_msg_count += 1
        self.last_joy_axes = list(msg.axes) if msg.axes else []
        
        n_axes = len(msg.axes)
        
        # Leer ejes configurables con protección de índice
        fwd  = msg.axes[self.joy_axis_fwd]  if self.joy_axis_fwd  < n_axes else 0.0
        lat  = msg.axes[self.joy_axis_lat]  if self.joy_axis_lat  < n_axes else 0.0
        vert = msg.axes[self.joy_axis_vert] if self.joy_axis_vert < n_axes else 0.0
        
        # Inversiones configurables por parámetro
        if self.joy_invert_fwd:  fwd  = -fwd
        if self.joy_invert_lat:  lat  = -lat
        if self.joy_invert_vert: vert = -vert
        
        # Deadband: eliminar drift cuando el stick está "centrado"
        if abs(fwd)  < self.joy_deadband: fwd  = 0.0
        if abs(lat)  < self.joy_deadband: lat  = 0.0
        if abs(vert) < self.joy_deadband: vert = 0.0
        
        # Magnitud del desplazamiento lineal
        raw_mag = np.sqrt(fwd**2 + lat**2 + vert**2)
        
        # Si todos los ejes están en deadband → sin intención
        if raw_mag < self.joy_deadband:
            with self.data_lock:
                self.v_user = None
                self.v_user_magnitude = 0.0
            return
        
        # Obtener yaw actual para transformación body→world
        with self.data_lock:
            yaw = self.current_yaw
        
        # Rotación body-frame → world-frame (solo yaw)
        # fwd y lat están en el frame del dron; hay que rotarlos
        cy, sy = np.cos(yaw), np.sin(yaw)
        wx = fwd * cy - lat * sy   # Componente X en world
        wy = fwd * sy + lat * cy   # Componente Y en world
        wz = vert                   # Z no rota con yaw
        
        v = np.array([wx, wy, wz])
        norm = np.linalg.norm(v)
        
        if norm < 1e-6:
            with self.data_lock:
                self.v_user = None
                self.v_user_magnitude = 0.0
            return
        
        # Guardar vector unitario + magnitud normalizada
        with self.data_lock:
            self.v_user = v / norm
            self.v_user_magnitude = min(raw_mag, 1.0)
    
    # ==================================================================
    #  CALLBACK DEL LIDAR
    # ==================================================================
    
    def lidar_callback(self, msg):
        """
        Procesa nube de puntos Velodyne para detectar obstáculos.
        
        Pipeline:
            1. Verificar inclinación → si > 15°, descartar frame
               pero MANTENER obstáculos anteriores (no borrar)
            2. Parsear PointCloud2 a array XYZ
            3. Filtro de cuerpo propio (min_distance_xy=0.8m)
            4. Transformar local→global (solo rotación por yaw)
            5. Doble filtro de suelo:
               a) Global: Z > 0.3m
               b) Relativo: Z > drone_z - 0.5m
            6. Clustering por voxels (BFS en grid 3D)
            7. Filtrar clusters planos (suelo residual)
            8. Publicar bounding boxes como MarkerArray
        """
        try:
            with self.data_lock:
                if self.current_position is None:
                    return
                drone_pos = self.current_position.copy()
                drone_yaw = self.current_yaw
                drone_pitch = self.current_pitch
                drone_roll = self.current_roll
            
            # ----------------------------------------------------------
            # TILT GATE: si el dron está muy inclinado, los puntos del
            # suelo aparecen como obstáculos. Descartar el frame pero
            # MANTENER los obstáculos previos (no borrar).
            # ----------------------------------------------------------
            if abs(drone_pitch) > self.max_tilt_rad or \
               abs(drone_roll) > self.max_tilt_rad:
                self.lidar_rejected_tilt += 1
                return  # obstacle_boxes NO se modifica → persisten
            
            self.lidar_accepted += 1
            
            # ----------------------------------------------------------
            # PARSEAR POINTCLOUD2 → array Nx3
            # ----------------------------------------------------------
            points_local = self.pointcloud2_to_xyz(msg)
            if points_local is None or len(points_local) < 10:
                return
            
            # ----------------------------------------------------------
            # FILTRO DE CUERPO PROPIO: eliminar puntos muy cercanos
            # al dron (retornos del propio chasis/hélices)
            # ----------------------------------------------------------
            dist_xy = np.sqrt(points_local[:, 0]**2 + points_local[:, 1]**2)
            mask = (dist_xy > self.min_distance_xy) & \
                   (dist_xy < self.max_distance_xy)
            points_filtered = points_local[mask]
            if len(points_filtered) < 10:
                return
            
            # ----------------------------------------------------------
            # TRANSFORMACIÓN LOCAL → GLOBAL (solo yaw)
            # No se compensa pitch/roll porque el filtro de suelo
            # relativo lo maneja
            # ----------------------------------------------------------
            cy, sy = np.cos(drone_yaw), np.sin(drone_yaw)
            pg = np.zeros_like(points_filtered)
            pg[:, 0] = points_filtered[:, 0]*cy - points_filtered[:, 1]*sy + drone_pos[0]
            pg[:, 1] = points_filtered[:, 0]*sy + points_filtered[:, 1]*cy + drone_pos[1]
            pg[:, 2] = points_filtered[:, 2] + drone_pos[2]
            
            # ----------------------------------------------------------
            # DOBLE FILTRO DE SUELO
            #   1) Global:   Z > min_height_global (0.3m)
            #                → elimina puntos a ras de suelo
            #   2) Relativo: Z > drone_z - min_height_below_drone (0.5m)
            #                → elimina puntos que están debajo del dron
            #                  sin importar la inclinación
            #
            # Ejemplo: dron a 1.5m → descarta todo Z < 1.0m
            #          El suelo (Z≈0) nunca pasa
            #          Un cubo (Z=0.5 a 2.5) sí pasa
            # ----------------------------------------------------------
            drone_z = drone_pos[2]
            min_z_relative = drone_z - self.min_height_below_drone
            
            mask_ground = (pg[:, 2] > self.min_height_global) & \
                          (pg[:, 2] > min_z_relative)
            pts = pg[mask_ground]
            
            if len(pts) < self.min_cluster_points:
                with self.data_lock:
                    self.obstacle_boxes = []
                    self.last_obs_count = 0
                self.publish_obstacle_markers([])
                return
            
            # ----------------------------------------------------------
            # DETECCIÓN DE OBSTÁCULOS (voxel clustering)
            # ----------------------------------------------------------
            boxes = self.detect_obstacles(pts)
            
            with self.data_lock:
                self.obstacle_boxes = boxes
                self.last_obs_count = len(boxes)
            
            self.publish_obstacle_markers(boxes)
            
        except Exception as e:
            self.get_logger().warn(f'LIDAR: {e}')
    
    # ==================================================================
    #  PARSEO DE POINTCLOUD2
    # ==================================================================
    
    def pointcloud2_to_xyz(self, cloud_msg):
        """
        Convierte un mensaje PointCloud2 a un array Nx3 de puntos XYZ.
        
        Lee los offsets de los campos 'x', 'y', 'z' del mensaje y
        extrae cada punto con struct.unpack('f'). Descarta NaN.
        
        Args:
            cloud_msg: Mensaje sensor_msgs/PointCloud2.
        
        Returns:
            np.array Nx3 | None: Puntos XYZ, o None si no hay datos.
        """
        points = []
        x_off = y_off = z_off = None
        
        # Buscar offsets de los campos x, y, z
        for f in cloud_msg.fields:
            if f.name == 'x': x_off = f.offset
            elif f.name == 'y': y_off = f.offset
            elif f.name == 'z': z_off = f.offset
        
        if None in [x_off, y_off, z_off]:
            return None
        
        step = cloud_msg.point_step  # Bytes por punto
        data = cloud_msg.data        # Buffer binario
        
        # Extraer cada punto
        for i in range(0, len(data), step):
            try:
                x = struct.unpack('f', data[i+x_off:i+x_off+4])[0]
                y = struct.unpack('f', data[i+y_off:i+y_off+4])[0]
                z = struct.unpack('f', data[i+z_off:i+z_off+4])[0]
                if not (np.isnan(x) or np.isnan(y) or np.isnan(z)):
                    points.append([x, y, z])
            except:
                continue
        
        return np.array(points) if points else None
    
    # ==================================================================
    #  DETECCIÓN DE OBSTÁCULOS POR VOXEL CLUSTERING
    # ==================================================================
    
    def detect_obstacles(self, points):
        """
        Agrupa puntos LIDAR en clusters usando grid de voxels 3D
        y BFS (Breadth-First Search) para encontrar componentes conexos.
        
        Pipeline:
            1. Discretizar puntos en voxels (grid de voxel_size)
            2. BFS: conectar voxels adyacentes (26-connectivity)
            3. Filtrar clusters con pocos puntos
            4. Filtrar clusters planos (suelo residual)
            5. Generar AABB (bounding box) + safety_margin
        
        Args:
            points (np.array Nx3): Puntos filtrados en coordenadas globales.
        
        Returns:
            list: Lista de tuplas (x0,y0,z0, x1,y1,z1) = bounding boxes.
        """
        if len(points) < self.min_cluster_points:
            return []
        
        # --- Discretizar en voxels ---
        voxel_idx = np.floor(points / self.voxel_size).astype(int)
        voxels = {}
        for i, v in enumerate(voxel_idx):
            key = tuple(v)
            if key not in voxels:
                voxels[key] = []
            voxels[key].append(points[i])
        
        # --- BFS para encontrar clusters conexos ---
        clusters = []
        visited = set()
        
        for vkey in voxels:
            if vkey in visited:
                continue
            
            # BFS desde este voxel
            cluster_pts = []
            queue = [vkey]
            
            while queue:
                curr = queue.pop(0)
                if curr in visited or curr not in voxels:
                    continue
                visited.add(curr)
                cluster_pts.extend(voxels[curr])
                
                # 26-connectivity: verificar los 26 vecinos
                for dx in [-1, 0, 1]:
                    for dy in [-1, 0, 1]:
                        for dz in [-1, 0, 1]:
                            nb = (curr[0]+dx, curr[1]+dy, curr[2]+dz)
                            if nb in voxels and nb not in visited:
                                queue.append(nb)
            
            # Solo clusters con suficientes puntos
            if len(cluster_pts) >= self.min_cluster_points:
                clusters.append(np.array(cluster_pts))
        
        # --- Generar bounding boxes con filtrado ---
        boxes = []
        for cluster in clusters:
            mn = np.min(cluster, axis=0)  # [x_min, y_min, z_min]
            mx = np.max(cluster, axis=0)  # [x_max, y_max, z_max]
            h = mx[2] - mn[2]            # Altura del cluster
            wx = mx[0] - mn[0]           # Ancho en X
            wy = mx[1] - mn[1]           # Ancho en Y
            
            # Filtro cluster plano bajo: suelo residual
            if h < self.min_cluster_height and \
               mx[2] < self.min_height_global + 0.3:
                continue
            
            # Filtro "alfombra": muy ancho y plano = suelo
            if wx > 3.0 and wy > 3.0 and h < 0.4:
                continue
            
            # Generar AABB con margen de seguridad
            m = self.safety_margin
            boxes.append((
                mn[0]-m, mn[1]-m, max(mn[2]-m, 0.1),
                mx[0]+m, mx[1]+m, mx[2]+m
            ))
        
        return boxes
    
    # ==================================================================
    #  CÁLCULO DE LÍMITES EXPANDIDOS POR INTENCIÓN
    # ==================================================================
    
    def compute_limits(self, start, goal, v_user, v_mag):
        """
        Calcula el espacio de búsqueda del RRT.
        
        Base: bounding box de start↔goal con ±3m de margen.
        Si hay intención activa, expande los límites hasta 4m extra
        en la dirección de v_user para que el árbol pueda crecer
        hacia donde indica el operador.
        
        Args:
            start (np.array):     Posición actual del dron.
            goal (np.array):      Punto objetivo.
            v_user (np.array|None): Vector de intención.
            v_mag (float):        Magnitud del stick [0, 1].
        
        Returns:
            np.array 3×2: Límites [[x_min,x_max],[y_min,y_max],[z_min,z_max]]
        """
        lim = np.array([
            [min(start[0], goal[0]) - 3, max(start[0], goal[0]) + 3],
            [min(start[1], goal[1]) - 3, max(start[1], goal[1]) + 3],
            [max(0.3, min(start[2], goal[2]) - 1),
             max(start[2], goal[2]) + 2]
        ])
        
        # Expandir en dirección de intención
        if v_user is not None and v_mag > 0.0:
            tip = start + v_user * self.intention_lim_expand * v_mag
            for ax in range(3):
                if tip[ax] < lim[ax, 0]:
                    lim[ax, 0] = tip[ax] - 1.0
                if tip[ax] > lim[ax, 1]:
                    lim[ax, 1] = tip[ax] + 1.0
            # Mantener Z mínimo seguro
            lim[2, 0] = max(0.3, lim[2, 0])
        
        return lim
    
    # ==================================================================
    #  EJECUCIÓN DEL RRT
    # ==================================================================
    
    def run_rrt(self, start, goal, obstacles, v_user, v_mag):
        """
        Crea una instancia del RrtPlanner, configura parámetros,
        y ejecuta el algoritmo.
        
        El goal es SIEMPRE el goal real. La intención solo sesga
        el muestreo para que el árbol explore preferentemente en
        la dirección del joystick.
        
        Args:
            start (np.array):       Posición actual [x, y, z].
            goal (np.array):        Goal real [x, y, z].
            obstacles (list):       Bounding boxes de obstáculos.
            v_user (np.array|None): Vector intención unitario.
            v_mag (float):          Magnitud del stick [0, 1].
        
        Returns:
            np.array|None: Camino suavizado si encontró, None si falló.
        """
        try:
            # Crear instancia del planificador
            rrt = RrtPlanner(
                self.seeds_per_axis**3 * 3 + 2,
                self.seeds_per_axis, 'extVector')
            
            # Configurar parámetros del algoritmo
            rrt.stepSize = self.step_size
            rrt.goalBias = self.goal_bias
            rrt.maxIterations = self.max_iterations
            
            # Configurar intención
            rrt.intention_bias = self.intention_bias
            rrt.intention_horizon = self.intention_horizon
            rrt.intention_spread = self.intention_spread
            rrt.spread_compression = self.spread_compression
            rrt.SetIntention(v_user, v_mag)
            
            # Configurar start y goal
            rrt.SetStartPoint(start)
            rrt.SetGoal(goal)  # ← SIEMPRE el goal real
            
            # Calcular límites expandidos
            lim = self.compute_limits(start, goal, v_user, v_mag)
            rrt.SetLim(lim)
            
            # Configurar obstáculos
            if obstacles:
                rrt.SetObstacle(self.boxes_to_obs(obstacles))
            else:
                rrt.SetObstacle(np.zeros((4, 3, 1)))
            rrt.GenerateObstacles()
            
            # Sobreescribir collision check con verificación AABB directa
            # Esto evita pasar por el procesamiento de caras del planner
            rrt._isCollisionFree = lambda p1, p2, n=10: \
                self.collision_free(p1, p2, obstacles, n)
            
            # Ejecutar RRT
            success = rrt.Run()
            
            if success and rrt.smoothedPath is not None \
               and len(rrt.smoothedPath) > 0:
                return rrt.smoothedPath
            
            # Si no encontró → None (NO línea recta)
            return None
            
        except Exception as e:
            self.get_logger().warn(f'RRT: {e}')
            return None
    
    # ==================================================================
    #  CONVERSIÓN DE BOUNDING BOXES A CARAS
    # ==================================================================
    
    def boxes_to_obs(self, boxes):
        """
        Convierte lista de AABB a array de caras (4×3×N) para el planner.
        
        Cada AABB (x0,y0,z0, x1,y1,z1) genera 6 caras de 4 vértices.
        El resultado es un array (4, 3, 6*n_boxes).
        
        Args:
            boxes (list): Lista de tuplas AABB.
        
        Returns:
            np.array: Array (4, 3, N) de caras.
        """
        faces = []
        for b in boxes:
            x0, y0, z0, x1, y1, z1 = b
            # 6 caras del cubo
            faces.extend([
                np.array([[x1,y0,z0],[x1,y1,z0],[x1,y1,z1],[x1,y0,z1]]),  # +X
                np.array([[x0,y0,z0],[x0,y1,z0],[x0,y1,z1],[x0,y0,z1]]),  # -X
                np.array([[x0,y0,z0],[x1,y0,z0],[x1,y0,z1],[x0,y0,z1]]),  # -Y
                np.array([[x0,y1,z0],[x1,y1,z0],[x1,y1,z1],[x0,y1,z1]]),  # +Y
                np.array([[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]]),  # +Z
                np.array([[x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0]]),  # -Z
            ])
        obs = np.zeros((4, 3, len(faces)))
        for i, f in enumerate(faces):
            obs[:, :, i] = f
        return obs
    
    # ==================================================================
    #  VERIFICACIÓN DE COLISIÓN DIRECTA CON AABB
    # ==================================================================
    
    def collision_free(self, p1, p2, boxes, n=10):
        """
        Verifica si el segmento p1→p2 está libre de colisiones
        usando verificación directa contra bounding boxes.
        
        Interpola n puntos en el segmento y verifica cada uno
        contra todas las AABB. Más rápido que el método del planner
        porque no necesita procesar vértices de caras.
        
        Args:
            p1 (np.array):  Punto inicio del segmento.
            p2 (np.array):  Punto fin del segmento.
            boxes (list):   Lista de AABB (x0,y0,z0, x1,y1,z1).
            n (int):        Puntos de interpolación (10 para velocidad).
        
        Returns:
            bool: True si libre, False si colisiona.
        """
        if not boxes:
            return True
        for a in np.linspace(0, 1, n):
            p = p1 + a * (p2 - p1)
            for b in boxes:
                if b[0] <= p[0] <= b[3] and \
                   b[1] <= p[1] <= b[4] and \
                   b[2] <= p[2] <= b[5]:
                    return False
        return True
    
    # ==================================================================
    #  TIMER CALLBACK PRINCIPAL (20 Hz)
    # ==================================================================
    
    def rrt_timer_callback(self):
        """
        Ejecuta un ciclo de planificación RRT.
        
        1. Leer estado actual (posición, obstáculos, intención)
        2. Verificar si ya llegamos al goal
        3. Ejecutar RRT con goal REAL
        4. Si éxito → publicar nuevo path
        5. Si fallo → re-publicar último path válido (persistencia)
        """
        # Copiar estado bajo lock (snapshot atómico)
        with self.data_lock:
            pos = self.current_position.copy() \
                if self.current_position is not None else None
            obs = self.obstacle_boxes.copy()
            v_user = self.v_user.copy() if self.v_user is not None else None
            v_mag = self.v_user_magnitude
        
        if pos is None:
            return
        
        # No planificar si ya estamos en el goal
        dist = np.linalg.norm(pos - self.goal_point)
        if dist < 0.5:
            return
        
        # Ejecutar RRT (goal SIEMPRE es el real)
        path = self.run_rrt(pos, self.goal_point, obs, v_user, v_mag)
        
        if path is not None:
            # Nuevo path válido → guardar y publicar
            self.last_valid_path = path
            self.path_count += 1
            self.rrt_success_count += 1
            self.publish_path(path)
            self.publish_markers(path, pos)
        else:
            # RRT falló → re-publicar último path válido
            # El path NUNCA desaparece del RViz
            self.rrt_fail_count += 1
            if self.last_valid_path is not None:
                self.publish_path(self.last_valid_path)
                self.publish_markers(self.last_valid_path, pos)
    
    # ==================================================================
    #  PUBLICADORES DE VISUALIZACIÓN
    # ==================================================================
    
    def publish_path(self, path):
        """Publica el camino como nav_msgs/Path para RViz."""
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        for p in path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(p[0])
            ps.pose.position.y = float(p[1])
            ps.pose.position.z = float(p[2])
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)
    
    def publish_markers(self, path, drone_pos):
        """Publica el camino como LINE_STRIP verde en /rrt/markers."""
        ma = MarkerArray()
        st = self.get_clock().now().to_msg()
        m = Marker()
        m.header.stamp, m.header.frame_id = st, 'world'
        m.ns, m.id, m.type, m.action = 'path', 0, Marker.LINE_STRIP, Marker.ADD
        m.scale.x = 0.15       # Grosor de la línea
        m.color.g = 1.0        # Verde
        m.color.a = 1.0        # Opaco
        for p in path:
            pt = Point()
            pt.x, pt.y, pt.z = float(p[0]), float(p[1]), float(p[2])
            m.points.append(pt)
        ma.markers.append(m)
        self.markers_pub.publish(ma)
    
    def publish_obstacle_markers(self, boxes):
        """Publica obstáculos como cubos rojos semitransparentes."""
        ma = MarkerArray()
        st = self.get_clock().now().to_msg()
        
        # Borrar markers anteriores
        dm = Marker()
        dm.header.stamp, dm.header.frame_id = st, 'world'
        dm.action, dm.ns = Marker.DELETEALL, 'obs'
        ma.markers.append(dm)
        
        # Crear un cubo por cada bounding box
        for i, b in enumerate(boxes):
            m = Marker()
            m.header.stamp, m.header.frame_id = st, 'world'
            m.ns, m.id = 'obs', i + 1
            m.type, m.action = Marker.CUBE, Marker.ADD
            # Centro del cubo
            m.pose.position.x = (b[0] + b[3]) / 2
            m.pose.position.y = (b[1] + b[4]) / 2
            m.pose.position.z = (b[2] + b[5]) / 2
            m.pose.orientation.w = 1.0
            # Dimensiones del cubo
            m.scale.x = b[3] - b[0]
            m.scale.y = b[4] - b[1]
            m.scale.z = b[5] - b[2]
            # Rojo semitransparente
            m.color.r, m.color.a = 1.0, 0.5
            ma.markers.append(m)
        
        self.obstacles_pub.publish(ma)
    
    def publish_intention_marker(self):
        """
        Publica flecha cyan mostrando dirección y magnitud de intención.
        
        Largo = intention_horizon × magnitud del stick.
        Se oculta (DELETE) cuando el joystick está centrado.
        """
        m = Marker()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.ns, m.id = 'intention', 0
        
        with self.data_lock:
            pos = self.current_position.copy() \
                if self.current_position is not None else None
            v = self.v_user.copy() if self.v_user is not None else None
            mag = self.v_user_magnitude
        
        if pos is None or v is None:
            m.action = Marker.DELETE
            self.intention_pub.publish(m)
            return
        
        m.type, m.action = Marker.ARROW, Marker.ADD
        
        # Origen: posición del dron
        p0 = Point()
        p0.x, p0.y, p0.z = float(pos[0]), float(pos[1]), float(pos[2])
        
        # Punta: posición + v_user × horizon × magnitud
        tip = pos + v * self.intention_horizon * mag
        p1 = Point()
        p1.x, p1.y, p1.z = float(tip[0]), float(tip[1]), float(tip[2])
        
        m.points = [p0, p1]
        m.scale.x = 0.08   # Diámetro del shaft
        m.scale.y = 0.16   # Diámetro de la cabeza
        m.scale.z = 0.2    # Largo de la cabeza
        # Cyan (R=0, G=1, B=1)
        m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 1.0, 0.9
        
        self.intention_pub.publish(m)
    
    def publish_goal_marker(self):
        """Publica esfera roja fija en la posición del goal real."""
        m = Marker()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.ns, m.id = 'goal', 0
        m.type, m.action = Marker.SPHERE, Marker.ADD
        m.pose.position.x = self.goal_x
        m.pose.position.y = self.goal_y
        m.pose.position.z = self.goal_z
        m.scale.x = m.scale.y = m.scale.z = 0.5
        m.color.r, m.color.a = 1.0, 1.0
        # Re-publicar cada 1s para que no expire
        self.create_timer(1.0, lambda: self.goal_marker_pub.publish(m))


# ======================================================================
#  ENTRY POINT
# ======================================================================

def main(args=None):
    """Inicializa ROS2, crea el nodo, y ejecuta el spin."""
    rclpy.init(args=args)
    node = RRTRealtimeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
