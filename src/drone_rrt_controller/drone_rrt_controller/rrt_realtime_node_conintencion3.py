#!/usr/bin/env python3
"""
RRT Realtime Node V8b - Intent-Aware RRT con GOAL VIRTUAL

Problema resuelto: el RRT siempre planificaba hacia el goal fijo [10,0,1.5],
ignorando la dirección del joystick. Ahora:

  - Joystick ACTIVO:  goal_rrt = pos_actual + v_user * intention_horizon
                       → el camino VA en la dirección del stick
  - Joystick INACTIVO: goal_rrt = goal_real (el punto objetivo original)
                       → comportamiento RRT clásico hacia el destino

El muestreo tripartito sigue activo para explorar alrededor de obstáculos
en la dirección de intención.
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
    
    def __init__(self):
        super().__init__('rrt_realtime_node')
        
        # ============================================================
        # Parámetros RRT
        # ============================================================
        self.declare_parameter('goal_x', 10.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_z', 1.5)
        self.declare_parameter('rrt_rate_ms', 50)
        self.declare_parameter('safety_margin', 0.5)
        self.declare_parameter('max_iterations', 500)
        self.declare_parameter('step_size', 0.4)
        self.declare_parameter('goal_bias', 0.10)
        self.declare_parameter('seeds_per_axis', 5)
        self.declare_parameter('waypoints_file', '/tmp/rrt_waypoints.txt')
        
        # Filtrado LIDAR
        self.declare_parameter('min_distance_xy', 0.8)
        self.declare_parameter('max_distance_xy', 12.0)
        self.declare_parameter('min_height_global', 0.3)
        self.declare_parameter('min_cluster_points', 8)
        self.declare_parameter('min_cluster_height', 0.2)
        self.declare_parameter('voxel_size', 0.3)
        
        # ============================================================
        # Parámetros de intención LINEAL
        # ============================================================
        self.declare_parameter('intention_bias', 0.75)
        self.declare_parameter('intention_horizon', 5.0)
        self.declare_parameter('intention_spread', 0.4)
        self.declare_parameter('spread_compression', 0.7)
        self.declare_parameter('intention_lim_expand', 4.0)
        self.declare_parameter('joy_deadband', 0.10)
        
        # Mapeo de ejes Xbox = generadorTopicoDesdeXbox.py
        self.declare_parameter('joy_axis_fwd', 4)
        self.declare_parameter('joy_axis_lat', 3)
        self.declare_parameter('joy_axis_vert', 1)
        self.declare_parameter('joy_invert_fwd', False)
        self.declare_parameter('joy_invert_lat', False)
        self.declare_parameter('joy_invert_vert', False)
        
        self.declare_parameter('max_tilt_deg', 5.0)
        
        # ============================================================
        # Lectura de parámetros
        # ============================================================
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
        
        self.max_tilt_rad = np.radians(self.get_parameter('max_tilt_deg').value)
        
        self.goal_point = np.array([self.goal_x, self.goal_y, self.goal_z])
        
        # ============================================================
        # Estado interno
        # ============================================================
        self.current_position = None
        self.current_yaw = 0.0
        self.current_pitch = 0.0
        self.current_roll = 0.0
        self.obstacle_boxes = []
        self.v_user = None
        self.v_user_magnitude = 0.0
        self.data_lock = Lock()
        self.path_count = 0
        
        # Diagnóstico
        self.joy_msg_count = 0
        self.last_diag_time = time.time()
        self.last_joy_axes = []
        self.last_effective_goal = None  # Para diagnóstico
        
        # ============================================================
        # QoS
        # ============================================================
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # ============================================================
        # Suscriptores
        # ============================================================
        self.odom_sub = self.create_subscription(
            Odometry, '/simple_drone/odom', self.odom_callback, 10)
        self.lidar_sub = self.create_subscription(
            PointCloud2, '/simple_drone/velodyne_points',
            self.lidar_callback, sensor_qos)
        self.joy_sub = self.create_subscription(
            Joy, '/joy', self.joy_callback, 10)
        
        # ============================================================
        # Publicadores
        # ============================================================
        self.path_pub = self.create_publisher(Path, '/rrt/path', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/rrt/markers', 10)
        self.goal_marker_pub = self.create_publisher(Marker, '/rrt/goal', 10)
        self.obstacles_pub = self.create_publisher(MarkerArray, '/rrt/obstacles', 10)
        self.intention_pub = self.create_publisher(Marker, '/rrt/intention', 10)
        self.virtual_goal_pub = self.create_publisher(Marker, '/rrt/virtual_goal', 10)
        
        # ============================================================
        # Timers
        # ============================================================
        self.rrt_timer = self.create_timer(
            self.rrt_rate_ms / 1000.0, self.rrt_timer_callback)
        self.intention_viz_timer = self.create_timer(
            0.1, self.publish_intention_marker)
        self.diag_timer = self.create_timer(2.0, self.diagnostic_callback)
        
        self.get_logger().info('=' * 60)
        self.get_logger().info('🚁 RRT V8b - INTENT-AWARE + VIRTUAL GOAL')
        self.get_logger().info(f'📍 Goal real: [{self.goal_x}, {self.goal_y}, {self.goal_z}]')
        self.get_logger().info(f'🎮 Axis: fwd=axes[{self.joy_axis_fwd}] '
                               f'lat=axes[{self.joy_axis_lat}] '
                               f'vert=axes[{self.joy_axis_vert}]')
        self.get_logger().info(f'🎮 Joy activo → goal_rrt = pos + v_user * {self.intention_horizon}m')
        self.get_logger().info(f'🎮 Joy inactivo → goal_rrt = goal real')
        self.get_logger().info(f'⏱  RRT: {self.rrt_rate_ms}ms / {self.max_iterations} iter')
        self.get_logger().info('=' * 60)
        
        self.publish_goal_marker()
    
    # ================================================================
    #  Quaternion → Euler (ZYX)
    # ================================================================
    def quaternion_to_euler(self, q):
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x**2 + q.y**2)
        roll = np.arctan2(sinr_cosp, cosr_cosp)
        
        sinp = np.clip(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0)
        pitch = np.arcsin(sinp)
        
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y**2 + q.z**2)
        yaw = np.arctan2(siny_cosp, cosy_cosp)
        
        return roll, pitch, yaw
    
    # ================================================================
    #  Diagnóstico periódico
    # ================================================================
    def diagnostic_callback(self):
        with self.data_lock:
            v = self.v_user.copy() if self.v_user is not None else None
            mag = self.v_user_magnitude
            pos = self.current_position.copy() \
                if self.current_position is not None else None
        
        if self.joy_msg_count == 0:
            self.get_logger().warn(
                '⚠️  NO hay mensajes de /joy — verifica joy_node')
        else:
            axes_str = ', '.join([f'{a:.2f}' for a in self.last_joy_axes])
            n = len(self.last_joy_axes)
            fwd_val = f'{self.last_joy_axes[self.joy_axis_fwd]:.2f}' \
                if self.joy_axis_fwd < n else '?'
            lat_val = f'{self.last_joy_axes[self.joy_axis_lat]:.2f}' \
                if self.joy_axis_lat < n else '?'
            vert_val = f'{self.last_joy_axes[self.joy_axis_vert]:.2f}' \
                if self.joy_axis_vert < n else '?'
            
            if v is not None:
                eg = self.last_effective_goal
                eg_str = f'[{eg[0]:.1f},{eg[1]:.1f},{eg[2]:.1f}]' \
                    if eg is not None else '?'
                self.get_logger().info(
                    f'🎮 JOY [{self.joy_msg_count} msgs] '
                    f'fwd(ax{self.joy_axis_fwd})={fwd_val} '
                    f'lat(ax{self.joy_axis_lat})={lat_val} '
                    f'vert(ax{self.joy_axis_vert})={vert_val} | '
                    f'v_user=[{v[0]:.2f},{v[1]:.2f},{v[2]:.2f}] '
                    f'mag={mag:.2f} | '
                    f'GOAL_VIRTUAL={eg_str}')
            else:
                self.get_logger().info(
                    f'🎮 JOY [{self.joy_msg_count} msgs] '
                    f'axes=[{axes_str}] → CENTRADO → goal=REAL')
        
        self.joy_msg_count = 0
    
    # ================================================================
    #  Callbacks
    # ================================================================
    def odom_callback(self, msg):
        with self.data_lock:
            self.current_position = np.array([
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                msg.pose.pose.position.z
            ])
            q = msg.pose.pose.orientation
            self.current_roll, self.current_pitch, self.current_yaw = \
                self.quaternion_to_euler(q)
    
    def joy_callback(self, msg):
        """
        Ejes Xbox = generadorTopicoDesdeXbox.py:
          axes[4] → fwd, axes[3] → lat, axes[1] → vert
        """
        self.joy_msg_count += 1
        self.last_joy_axes = list(msg.axes) if msg.axes else []
        
        n_axes = len(msg.axes)
        fwd  = msg.axes[self.joy_axis_fwd]  if self.joy_axis_fwd  < n_axes else 0.0
        lat  = msg.axes[self.joy_axis_lat]  if self.joy_axis_lat  < n_axes else 0.0
        vert = msg.axes[self.joy_axis_vert] if self.joy_axis_vert < n_axes else 0.0
        
        if self.joy_invert_fwd:  fwd  = -fwd
        if self.joy_invert_lat:  lat  = -lat
        if self.joy_invert_vert: vert = -vert
        
        if abs(fwd)  < self.joy_deadband: fwd  = 0.0
        if abs(lat)  < self.joy_deadband: lat  = 0.0
        if abs(vert) < self.joy_deadband: vert = 0.0
        
        raw_magnitude = np.sqrt(fwd**2 + lat**2 + vert**2)
        
        if raw_magnitude < self.joy_deadband:
            with self.data_lock:
                self.v_user = None
                self.v_user_magnitude = 0.0
            return
        
        with self.data_lock:
            yaw = self.current_yaw
        
        cy, sy = np.cos(yaw), np.sin(yaw)
        wx = fwd * cy - lat * sy
        wy = fwd * sy + lat * cy
        wz = vert
        
        v = np.array([wx, wy, wz])
        norm = np.linalg.norm(v)
        if norm < 1e-6:
            with self.data_lock:
                self.v_user = None
                self.v_user_magnitude = 0.0
            return
        
        v_unit = v / norm
        mag_normalized = min(raw_magnitude, 1.0)
        
        with self.data_lock:
            self.v_user = v_unit
            self.v_user_magnitude = mag_normalized
    
    def lidar_callback(self, msg):
        try:
            with self.data_lock:
                if self.current_position is None:
                    return
                drone_pos = self.current_position.copy()
                drone_yaw = self.current_yaw
                drone_pitch = self.current_pitch
                drone_roll = self.current_roll
            
            if abs(drone_pitch) > self.max_tilt_rad or \
               abs(drone_roll) > self.max_tilt_rad:
                return
            
            points_local = self.pointcloud2_to_xyz(msg)
            if points_local is None or len(points_local) < 10:
                return
            
            dist_xy = np.sqrt(points_local[:, 0]**2 + points_local[:, 1]**2)
            mask = (dist_xy > self.min_distance_xy) & \
                   (dist_xy < self.max_distance_xy)
            points_filtered = points_local[mask]
            
            if len(points_filtered) < 10:
                return
            
            cy, sy = np.cos(drone_yaw), np.sin(drone_yaw)
            points_global = np.zeros_like(points_filtered)
            points_global[:, 0] = points_filtered[:, 0] * cy - \
                                  points_filtered[:, 1] * sy + drone_pos[0]
            points_global[:, 1] = points_filtered[:, 0] * sy + \
                                  points_filtered[:, 1] * cy + drone_pos[1]
            points_global[:, 2] = points_filtered[:, 2] + drone_pos[2]
            
            mask_ground = points_global[:, 2] > self.min_height_global
            points_final = points_global[mask_ground]
            
            if len(points_final) < self.min_cluster_points:
                with self.data_lock:
                    self.obstacle_boxes = []
                self.publish_obstacle_markers([])
                return
            
            boxes = self.detect_obstacles(points_final)
            
            with self.data_lock:
                self.obstacle_boxes = boxes
            
            self.publish_obstacle_markers(boxes)
                    
        except Exception as e:
            self.get_logger().warn(f'LIDAR error: {e}')
    
    # ================================================================
    #  PointCloud2 parsing
    # ================================================================
    def pointcloud2_to_xyz(self, cloud_msg):
        points = []
        x_off = y_off = z_off = None
        for f in cloud_msg.fields:
            if f.name == 'x': x_off = f.offset
            elif f.name == 'y': y_off = f.offset
            elif f.name == 'z': z_off = f.offset
        
        if None in [x_off, y_off, z_off]:
            return None
        
        step = cloud_msg.point_step
        data = cloud_msg.data
        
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
    
    # ================================================================
    #  Detección de obstáculos
    # ================================================================
    def detect_obstacles(self, points):
        if len(points) < self.min_cluster_points:
            return []
        
        voxel_idx = np.floor(points / self.voxel_size).astype(int)
        voxels = {}
        for i, v in enumerate(voxel_idx):
            key = tuple(v)
            if key not in voxels:
                voxels[key] = []
            voxels[key].append(points[i])
        
        clusters = []
        visited = set()
        
        for vkey in voxels:
            if vkey in visited:
                continue
            
            cluster_pts = []
            queue = [vkey]
            
            while queue:
                curr = queue.pop(0)
                if curr in visited or curr not in voxels:
                    continue
                visited.add(curr)
                cluster_pts.extend(voxels[curr])
                
                for dx in [-1, 0, 1]:
                    for dy in [-1, 0, 1]:
                        for dz in [-1, 0, 1]:
                            nb = (curr[0]+dx, curr[1]+dy, curr[2]+dz)
                            if nb in voxels and nb not in visited:
                                queue.append(nb)
            
            if len(cluster_pts) >= self.min_cluster_points:
                clusters.append(np.array(cluster_pts))
        
        boxes = []
        for cluster in clusters:
            min_pt = np.min(cluster, axis=0)
            max_pt = np.max(cluster, axis=0)
            
            height = max_pt[2] - min_pt[2]
            width_x = max_pt[0] - min_pt[0]
            width_y = max_pt[1] - min_pt[1]
            
            if height < self.min_cluster_height and \
               max_pt[2] < self.min_height_global + 0.3:
                continue
            if width_x > 5.0 and width_y > 5.0 and height < 0.3:
                continue
            
            m = self.safety_margin
            boxes.append((
                min_pt[0]-m, min_pt[1]-m, max(min_pt[2]-m, 0.1),
                max_pt[0]+m, max_pt[1]+m, max_pt[2]+m
            ))
        
        return boxes
    
    # ================================================================
    #  Cálculo del goal efectivo
    # ================================================================
    def compute_effective_goal(self, pos, v_user, v_magnitude):
        """
        - Joystick ACTIVO:  goal = pos + v_user * intention_horizon * magnitude
          → el RRT planifica HACIA la dirección del stick
        - Joystick INACTIVO: goal = goal_point real
          → comportamiento clásico
        """
        if v_user is not None and v_magnitude > 0.0:
            virtual_goal = pos + v_user * self.intention_horizon * v_magnitude
            # Mantener Z seguro
            virtual_goal[2] = max(0.5, virtual_goal[2])
            return virtual_goal
        else:
            return self.goal_point.copy()
    
    # ================================================================
    #  Límites expandidos
    # ================================================================
    def compute_limits(self, start, goal, v_user, v_magnitude):
        lim = np.array([
            [min(start[0], goal[0]) - 3, max(start[0], goal[0]) + 3],
            [min(start[1], goal[1]) - 3, max(start[1], goal[1]) + 3],
            [max(0.3, min(start[2], goal[2]) - 1),
             max(start[2], goal[2]) + 2]
        ])
        
        if v_user is not None and v_magnitude > 0.0:
            expand = self.intention_lim_expand * v_magnitude
            tip = start + v_user * expand
            for ax in range(3):
                if tip[ax] < lim[ax, 0]:
                    lim[ax, 0] = tip[ax] - 1.0
                if tip[ax] > lim[ax, 1]:
                    lim[ax, 1] = tip[ax] + 1.0
            lim[2, 0] = max(0.3, lim[2, 0])
        
        return lim
    
    # ================================================================
    #  RRT con intención lineal + goal virtual
    # ================================================================
    def run_rrt(self, start, goal, obstacles, v_user, v_magnitude):
        try:
            rrt = RrtPlanner(
                self.seeds_per_axis**3 * 3 + 2,
                self.seeds_per_axis, 'extVector')
            
            rrt.stepSize = self.step_size
            rrt.goalBias = self.goal_bias
            rrt.maxIterations = self.max_iterations
            
            rrt.intention_bias = self.intention_bias
            rrt.intention_horizon = self.intention_horizon
            rrt.intention_spread = self.intention_spread
            rrt.spread_compression = self.spread_compression
            rrt.SetIntention(v_user, v_magnitude)
            
            rrt.SetStartPoint(start)
            rrt.SetGoal(goal)  # ← ya es el goal virtual si joy activo
            
            lim = self.compute_limits(start, goal, v_user, v_magnitude)
            rrt.SetLim(lim)
            
            if obstacles:
                rrt.SetObstacle(self.boxes_to_obs(obstacles))
            else:
                rrt.SetObstacle(np.zeros((4, 3, 1)))
            
            rrt.GenerateObstacles()
            
            rrt._isCollisionFree = lambda p1, p2, n=20: \
                self.collision_free(p1, p2, obstacles, n)
            
            if rrt.Run() and len(rrt.smoothedPath) > 0:
                return rrt.smoothedPath
            return rrt.path if len(rrt.path) > 0 else None
        except Exception as e:
            self.get_logger().warn(f'RRT error: {e}')
            return None
    
    def boxes_to_obs(self, boxes):
        faces = []
        for b in boxes:
            x0, y0, z0, x1, y1, z1 = b
            faces.extend([
                np.array([[x1,y0,z0],[x1,y1,z0],[x1,y1,z1],[x1,y0,z1]]),
                np.array([[x0,y0,z0],[x0,y1,z0],[x0,y1,z1],[x0,y0,z1]]),
                np.array([[x0,y0,z0],[x1,y0,z0],[x1,y0,z1],[x0,y0,z1]]),
                np.array([[x0,y1,z0],[x1,y1,z0],[x1,y1,z1],[x0,y1,z1]]),
                np.array([[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]]),
                np.array([[x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0]]),
            ])
        obs = np.zeros((4, 3, len(faces)))
        for i, f in enumerate(faces):
            obs[:, :, i] = f
        return obs
    
    def collision_free(self, p1, p2, boxes, n=20):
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
    
    # ================================================================
    #  Timer callback principal
    # ================================================================
    def rrt_timer_callback(self):
        with self.data_lock:
            pos = self.current_position.copy() \
                if self.current_position is not None else None
            obs = self.obstacle_boxes.copy()
            v_user = self.v_user.copy() if self.v_user is not None else None
            v_mag = self.v_user_magnitude
        
        if pos is None:
            return
        
        # Calcular goal efectivo
        effective_goal = self.compute_effective_goal(pos, v_user, v_mag)
        self.last_effective_goal = effective_goal.copy()
        
        # Si no hay intención y ya llegamos al goal real, no hacer nada
        if v_user is None:
            dist = np.linalg.norm(pos - self.goal_point)
            if dist < 0.5:
                return
        
        # Publicar marker del goal virtual (amarillo)
        self.publish_virtual_goal_marker(effective_goal, v_user is not None)
        
        path = self.run_rrt(pos, effective_goal, obs, v_user, v_mag)
        
        if path is not None:
            self.path_count += 1
            self.publish_path(path)
            self.publish_markers(path, pos)
    
    # ================================================================
    #  Publicadores de visualización
    # ================================================================
    def publish_path(self, path):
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
        ma = MarkerArray()
        st = self.get_clock().now().to_msg()
        
        m = Marker()
        m.header.stamp, m.header.frame_id = st, 'world'
        m.ns, m.id, m.type, m.action = 'path', 0, Marker.LINE_STRIP, Marker.ADD
        m.scale.x = 0.15
        m.color.g, m.color.a = 1.0, 1.0
        for p in path:
            pt = Point()
            pt.x, pt.y, pt.z = float(p[0]), float(p[1]), float(p[2])
            m.points.append(pt)
        ma.markers.append(m)
        
        self.markers_pub.publish(ma)
    
    def publish_obstacle_markers(self, boxes):
        ma = MarkerArray()
        st = self.get_clock().now().to_msg()
        
        dm = Marker()
        dm.header.stamp, dm.header.frame_id = st, 'world'
        dm.action, dm.ns = Marker.DELETEALL, 'obs'
        ma.markers.append(dm)
        
        for i, b in enumerate(boxes):
            m = Marker()
            m.header.stamp, m.header.frame_id = st, 'world'
            m.ns, m.id = 'obs', i + 1
            m.type, m.action = Marker.CUBE, Marker.ADD
            m.pose.position.x = (b[0] + b[3]) / 2
            m.pose.position.y = (b[1] + b[4]) / 2
            m.pose.position.z = (b[2] + b[5]) / 2
            m.pose.orientation.w = 1.0
            m.scale.x = b[3] - b[0]
            m.scale.y = b[4] - b[1]
            m.scale.z = b[5] - b[2]
            m.color.r, m.color.a = 1.0, 0.5
            ma.markers.append(m)
        
        self.obstacles_pub.publish(ma)
    
    def publish_intention_marker(self):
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
        
        m.type = Marker.ARROW
        m.action = Marker.ADD
        
        p_start = Point()
        p_start.x, p_start.y, p_start.z = \
            float(pos[0]), float(pos[1]), float(pos[2])
        
        arrow_len = self.intention_horizon * mag
        tip = pos + v * arrow_len
        p_end = Point()
        p_end.x, p_end.y, p_end.z = \
            float(tip[0]), float(tip[1]), float(tip[2])
        
        m.points = [p_start, p_end]
        m.scale.x = 0.08
        m.scale.y = 0.16
        m.scale.z = 0.2
        m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 1.0, 0.9
        
        self.intention_pub.publish(m)
    
    def publish_virtual_goal_marker(self, goal, is_virtual):
        """
        Publica el goal efectivo:
          - Amarillo si es virtual (joystick activo)
          - Rojo si es el goal real (joystick inactivo)
        """
        m = Marker()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.ns, m.id = 'virtual_goal', 0
        m.type, m.action = Marker.SPHERE, Marker.ADD
        m.pose.position.x = float(goal[0])
        m.pose.position.y = float(goal[1])
        m.pose.position.z = float(goal[2])
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.4
        
        if is_virtual:
            # Amarillo = goal virtual (dirección del stick)
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 1.0, 0.0, 0.9
        else:
            # Rojo = goal real
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.0, 0.0, 0.7
        
        self.virtual_goal_pub.publish(m)
    
    def publish_goal_marker(self):
        """Goal real fijo (rojo, siempre visible)"""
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
        self.create_timer(1.0, lambda: self.goal_marker_pub.publish(m))


def main(args=None):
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
