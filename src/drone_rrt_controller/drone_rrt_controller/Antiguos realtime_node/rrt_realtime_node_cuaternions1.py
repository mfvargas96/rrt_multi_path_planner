#!/usr/bin/env python3
"""
RRT Realtime Node V5 - Compensación de Pitch y Roll
Corrige el problema de detección de obstáculos falsos cuando el drone se inclina.

El LIDAR está montado en el drone, cuando el drone hace pitch/roll,
el LIDAR se inclina y ve el suelo. Esta versión compensa esa inclinación.

Autor: Mario
Fecha: 2025
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped, Point
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray

import numpy as np
import struct
import time
from datetime import datetime
from threading import Lock

from drone_rrt_controller.rrt_planner import RrtPlanner


class RRTRealtimeNode(Node):
    
    def __init__(self):
        super().__init__('rrt_realtime_node')
        
        # ============================================================
        # PARÁMETROS
        # ============================================================
        self.declare_parameter('goal_x', 10.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_z', 1.5)
        self.declare_parameter('rrt_rate_ms', 100)
        self.declare_parameter('safety_margin', 0.5)
        self.declare_parameter('max_iterations', 1000)
        self.declare_parameter('step_size', 0.4)
        self.declare_parameter('goal_bias', 0.15)
        self.declare_parameter('seeds_per_axis', 5)
        self.declare_parameter('waypoints_file', '/tmp/rrt_waypoints.txt')
        
        # Parámetros de filtrado
        self.declare_parameter('min_distance_xy', 1.5)
        self.declare_parameter('max_distance_xy', 10.0)
        self.declare_parameter('min_height_global', 0.5)
        self.declare_parameter('min_cluster_points', 15)
        self.declare_parameter('min_cluster_height', 0.3)
        self.declare_parameter('voxel_size', 0.4)
        
        # NUEVO: Umbral máximo de inclinación para procesar LIDAR
        self.declare_parameter('max_tilt_angle', 0.3)  # ~17 grados
        
        # Obtener parámetros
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
        self.max_tilt_angle = self.get_parameter('max_tilt_angle').value
        
        self.goal_point = np.array([self.goal_x, self.goal_y, self.goal_z])
        
        # ============================================================
        # ESTADO
        # ============================================================
        self.current_position = None
        self.current_yaw = 0.0
        self.current_pitch = 0.0
        self.current_roll = 0.0
        self.obstacle_boxes = []
        self.last_path = None
        self.data_lock = Lock()
        self.path_count = 0
        
        # ============================================================
        # QoS
        # ============================================================
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # ============================================================
        # SUSCRIPTORES
        # ============================================================
        self.odom_sub = self.create_subscription(
            Odometry, '/simple_drone/odom', self.odom_callback, 10)
        
        self.lidar_sub = self.create_subscription(
            PointCloud2, '/simple_drone/velodyne_points', self.lidar_callback, sensor_qos)
        
        # ============================================================
        # PUBLICADORES
        # ============================================================
        self.path_pub = self.create_publisher(Path, '/rrt/path', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/rrt/markers', 10)
        self.goal_marker_pub = self.create_publisher(Marker, '/rrt/goal', 10)
        self.obstacles_pub = self.create_publisher(MarkerArray, '/rrt/obstacles', 10)
        
        # ============================================================
        # TIMER
        # ============================================================
        self.rrt_timer = self.create_timer(self.rrt_rate_ms / 1000.0, self.rrt_timer_callback)
        
        # ============================================================
        # INICIO
        # ============================================================
        self.get_logger().info('=' * 60)
        self.get_logger().info('🚁 RRT REALTIME NODE V5 - COMPENSACIÓN PITCH/ROLL')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'📍 Goal: [{self.goal_x}, {self.goal_y}, {self.goal_z}]')
        self.get_logger().info(f'🔄 Max tilt angle: {np.degrees(self.max_tilt_angle):.1f}°')
        self.get_logger().info('=' * 60)
        
        self.publish_goal_marker()
    
    def quaternion_to_euler(self, q):
        """
        Convierte quaternion a ángulos de Euler (roll, pitch, yaw)
        
        Args:
            q: Quaternion con atributos x, y, z, w
        
        Returns:
            roll, pitch, yaw en radianes
        """
        # Roll (rotación en X)
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = np.arctan2(sinr_cosp, cosr_cosp)
        
        # Pitch (rotación en Y)
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        if abs(sinp) >= 1:
            pitch = np.copysign(np.pi / 2, sinp)  # Gimbal lock
        else:
            pitch = np.arcsin(sinp)
        
        # Yaw (rotación en Z)
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = np.arctan2(siny_cosp, cosy_cosp)
        
        return roll, pitch, yaw
    
    def compensate_tilt(self, points, roll, pitch):
        """
        Compensa la inclinación del drone (pitch y roll) en los puntos LIDAR.
        Rota los puntos para "nivelar" virtualmente el drone.
        
        Args:
            points: Puntos LIDAR en frame local del drone (Nx3)
            roll: Ángulo de roll actual del drone (radianes)
            pitch: Ángulo de pitch actual del drone (radianes)
        
        Returns:
            Puntos compensados (como si el drone estuviera nivelado)
        """
        # Matriz de rotación para compensar ROLL (rotación inversa en X)
        cos_r = np.cos(-roll)
        sin_r = np.sin(-roll)
        R_roll = np.array([
            [1, 0, 0],
            [0, cos_r, -sin_r],
            [0, sin_r, cos_r]
        ])
        
        # Matriz de rotación para compensar PITCH (rotación inversa en Y)
        cos_p = np.cos(-pitch)
        sin_p = np.sin(-pitch)
        R_pitch = np.array([
            [cos_p, 0, sin_p],
            [0, 1, 0],
            [-sin_p, 0, cos_p]
        ])
        
        # Aplicar compensación: primero pitch, luego roll
        # Esto "nivela" los puntos como si el drone no estuviera inclinado
        R_compensation = R_roll @ R_pitch
        
        # Aplicar rotación a todos los puntos
        points_compensated = (R_compensation @ points.T).T
        
        return points_compensated
        
    def odom_callback(self, msg):
        """Callback de odometría - extrae posición Y orientación completa"""
        with self.data_lock:
            self.current_position = np.array([
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                msg.pose.pose.position.z
            ])
            
            # Extraer roll, pitch, yaw del quaternion
            q = msg.pose.pose.orientation
            self.current_roll, self.current_pitch, self.current_yaw = self.quaternion_to_euler(q)
    
    def lidar_callback(self, msg):
        """Callback de LIDAR con compensación de inclinación"""
        try:
            with self.data_lock:
                if self.current_position is None:
                    return
                drone_pos = self.current_position.copy()
                drone_yaw = self.current_yaw
                drone_pitch = self.current_pitch
                drone_roll = self.current_roll
                drone_z = drone_pos[2]
            
            # ============================================================
            # VERIFICAR SI EL DRONE ESTÁ MUY INCLINADO
            # ============================================================
            total_tilt = np.sqrt(drone_pitch**2 + drone_roll**2)
            
            if total_tilt > self.max_tilt_angle:
                # Drone muy inclinado, no procesar LIDAR para evitar falsos positivos
                self.get_logger().debug(
                    f'⚠️ Drone inclinado: pitch={np.degrees(drone_pitch):.1f}°, '
                    f'roll={np.degrees(drone_roll):.1f}° - Saltando frame',
                    throttle_duration_sec=1.0
                )
                return
            
            # Parsear nube de puntos
            points_local = self.pointcloud2_to_xyz(msg)
            
            if points_local is None or len(points_local) < 20:
                return
            
            # ============================================================
            # PASO 1: COMPENSAR INCLINACIÓN (PITCH Y ROLL)
            # ============================================================
            # Esto "nivela" los puntos como si el drone estuviera horizontal
            points_leveled = self.compensate_tilt(points_local, drone_roll, drone_pitch)
            
            # ============================================================
            # PASO 2: FILTRAR EN FRAME LOCAL NIVELADO
            # ============================================================
            dist_xy = np.sqrt(points_leveled[:, 0]**2 + points_leveled[:, 1]**2)
            
            # Filtro de distancia horizontal
            mask_distance = (dist_xy > self.min_distance_xy) & (dist_xy < self.max_distance_xy)
            
            # Filtro de altura LOCAL (ahora que está nivelado, Z es confiable)
            # Puntos debajo del LIDAR nivelado = suelo
            mask_height_local = (points_leveled[:, 2] > -0.3) & (points_leveled[:, 2] < 3.0)
            
            # Combinar filtros
            mask_local = mask_distance & mask_height_local
            points_filtered = points_leveled[mask_local]
            
            if len(points_filtered) < 20:
                with self.data_lock:
                    self.obstacle_boxes = []
                self.publish_obstacle_markers([])
                return
            
            # ============================================================
            # PASO 3: TRANSFORMAR A FRAME GLOBAL (SOLO YAW + TRASLACIÓN)
            # ============================================================
            # Ahora solo aplicamos YAW porque ya compensamos pitch/roll
            cos_yaw = np.cos(drone_yaw)
            sin_yaw = np.sin(drone_yaw)
            
            points_global = np.zeros_like(points_filtered)
            points_global[:, 0] = points_filtered[:, 0] * cos_yaw - points_filtered[:, 1] * sin_yaw + drone_pos[0]
            points_global[:, 1] = points_filtered[:, 0] * sin_yaw + points_filtered[:, 1] * cos_yaw + drone_pos[1]
            points_global[:, 2] = points_filtered[:, 2] + drone_pos[2]
            
            # ============================================================
            # PASO 4: FILTROS GLOBALES
            # ============================================================
            # Filtro de altura global (suelo absoluto)
            mask_above_ground = points_global[:, 2] > self.min_height_global
            
            # Filtro: no debajo del drone
            mask_not_below = points_global[:, 2] > (drone_z - 0.5)
            
            mask_global = mask_above_ground & mask_not_below
            points_final = points_global[mask_global]
            
            if len(points_final) < self.min_cluster_points:
                with self.data_lock:
                    self.obstacle_boxes = []
                self.publish_obstacle_markers([])
                return
            
            # ============================================================
            # PASO 5: DETECTAR OBSTÁCULOS
            # ============================================================
            obstacle_boxes = self.detect_real_obstacles(points_final, drone_pos)
            
            with self.data_lock:
                self.obstacle_boxes = obstacle_boxes
            
            self.publish_obstacle_markers(obstacle_boxes)
                    
        except Exception as e:
            self.get_logger().warn(f'Error LIDAR: {e}')
    
    def pointcloud2_to_xyz(self, cloud_msg):
        """Convierte PointCloud2 a array numpy"""
        points = []
        
        x_offset = y_offset = z_offset = None
        for field in cloud_msg.fields:
            if field.name == 'x':
                x_offset = field.offset
            elif field.name == 'y':
                y_offset = field.offset
            elif field.name == 'z':
                z_offset = field.offset
        
        if None in [x_offset, y_offset, z_offset]:
            return None
        
        point_step = cloud_msg.point_step
        data = cloud_msg.data
        
        for i in range(0, len(data), point_step):
            try:
                x = struct.unpack('f', data[i + x_offset:i + x_offset + 4])[0]
                y = struct.unpack('f', data[i + y_offset:i + y_offset + 4])[0]
                z = struct.unpack('f', data[i + z_offset:i + z_offset + 4])[0]
                
                if not (np.isnan(x) or np.isnan(y) or np.isnan(z)):
                    if not (np.isinf(x) or np.isinf(y) or np.isinf(z)):
                        points.append([x, y, z])
            except:
                continue
        
        return np.array(points) if len(points) > 0 else None
    
    def detect_real_obstacles(self, points, drone_pos):
        """Detecta SOLO obstáculos reales"""
        if len(points) < self.min_cluster_points:
            return []
        
        # Voxel grid clustering
        voxel_indices = np.floor(points / self.voxel_size).astype(int)
        
        unique_voxels = {}
        for i, voxel in enumerate(voxel_indices):
            key = tuple(voxel)
            if key not in unique_voxels:
                unique_voxels[key] = []
            unique_voxels[key].append(points[i])
        
        # Clustering BFS
        clusters = []
        visited = set()
        
        for voxel_key in unique_voxels.keys():
            if voxel_key in visited:
                continue
            
            cluster_points = []
            queue = [voxel_key]
            
            while queue:
                current = queue.pop(0)
                if current in visited or current not in unique_voxels:
                    continue
                    
                visited.add(current)
                cluster_points.extend(unique_voxels[current])
                
                for dx in [-1, 0, 1]:
                    for dy in [-1, 0, 1]:
                        for dz in [-1, 0, 1]:
                            if dx == 0 and dy == 0 and dz == 0:
                                continue
                            neighbor = (current[0] + dx, current[1] + dy, current[2] + dz)
                            if neighbor in unique_voxels and neighbor not in visited:
                                queue.append(neighbor)
            
            if len(cluster_points) >= self.min_cluster_points:
                clusters.append(np.array(cluster_points))
        
        # Filtrar y crear bounding boxes
        obstacle_boxes = []
        
        for cluster in clusters:
            min_pt = np.min(cluster, axis=0)
            max_pt = np.max(cluster, axis=0)
            
            width_x = max_pt[0] - min_pt[0]
            width_y = max_pt[1] - min_pt[1]
            height_z = max_pt[2] - min_pt[2]
            
            center_x = (min_pt[0] + max_pt[0]) / 2.0
            center_y = (min_pt[1] + max_pt[1]) / 2.0
            center_z = (min_pt[2] + max_pt[2]) / 2.0
            
            dist_to_drone = np.sqrt((center_x - drone_pos[0])**2 + (center_y - drone_pos[1])**2)
            
            # ============================================================
            # FILTROS ESTRICTOS
            # ============================================================
            
            # Muy cerca del drone
            if dist_to_drone < self.min_distance_xy:
                continue
            
            # Cluster muy plano (suelo)
            if height_z < self.min_cluster_height:
                continue
            
            # Cluster muy bajo
            if max_pt[2] < self.min_height_global + 0.2:
                continue
            
            # Cluster enorme y plano (suelo)
            if width_x > 4.0 and width_y > 4.0 and height_z < 0.5:
                continue
            
            # Debajo del drone
            if max_pt[2] < drone_pos[2] - 0.5:
                continue
            
            # Volumen muy pequeño
            volume = width_x * width_y * height_z
            if volume < 0.1:
                continue
            
            # ============================================================
            # OBSTÁCULO VÁLIDO
            # ============================================================
            margin = self.safety_margin
            
            box = (
                min_pt[0] - margin,
                min_pt[1] - margin,
                max(min_pt[2] - margin, 0.1),
                max_pt[0] + margin,
                max_pt[1] + margin,
                max_pt[2] + margin
            )
            
            obstacle_boxes.append(box)
            
            self.get_logger().info(
                f'📦 Obstáculo: pos=({center_x:.1f}, {center_y:.1f}, {center_z:.1f}), '
                f'size=({width_x:.1f}x{width_y:.1f}x{height_z:.1f})',
                throttle_duration_sec=2.0
            )
        
        return obstacle_boxes
    
    def run_rrt(self, start_point, goal_point, obstacle_boxes):
        """Ejecuta el algoritmo RRT"""
        try:
            treesMax = self.seeds_per_axis ** 3 * 3 + 2
            rrt = RrtPlanner(treesMax, self.seeds_per_axis, 'extVector')
            rrt.stepSize = self.step_size
            rrt.goalBias = self.goal_bias
            rrt.maxIterations = self.max_iterations
            
            rrt.SetStartPoint(start_point)
            rrt.SetGoal(goal_point)
            
            min_x = min(start_point[0], goal_point[0]) - 3.0
            max_x = max(start_point[0], goal_point[0]) + 3.0
            min_y = min(start_point[1], goal_point[1]) - 3.0
            max_y = max(start_point[1], goal_point[1]) + 3.0
            min_z = max(0.3, min(start_point[2], goal_point[2]) - 1.0)
            max_z = max(start_point[2], goal_point[2]) + 2.0
            
            rrt.SetLim(np.array([[min_x, max_x], [min_y, max_y], [min_z, max_z]]))
            
            if len(obstacle_boxes) > 0:
                rrt.SetObstacle(self.boxes_to_obstacles(obstacle_boxes))
            else:
                rrt.SetObstacle(np.zeros((4, 3, 1)))
            
            rrt.GenerateObstacles()
            rrt._isCollisionFree = lambda p1, p2, n=20: self.is_collision_free(p1, p2, obstacle_boxes, n)
            
            success = rrt.Run()
            
            if success and len(rrt.smoothedPath) > 0:
                return rrt.smoothedPath
            elif success and len(rrt.path) > 0:
                return rrt.path
            return None
                
        except Exception as e:
            self.get_logger().warn(f'Error RRT: {e}')
            return None
    
    def boxes_to_obstacles(self, boxes):
        """Convierte bounding boxes a formato de obstáculos"""
        if len(boxes) == 0:
            return np.zeros((4, 3, 1))
        
        all_faces = []
        for box in boxes:
            min_x, min_y, min_z, max_x, max_y, max_z = box
            faces = [
                np.array([[max_x, min_y, min_z], [max_x, max_y, min_z], [max_x, max_y, max_z], [max_x, min_y, max_z]]),
                np.array([[min_x, min_y, min_z], [min_x, max_y, min_z], [min_x, max_y, max_z], [min_x, min_y, max_z]]),
                np.array([[min_x, min_y, min_z], [max_x, min_y, min_z], [max_x, min_y, max_z], [min_x, min_y, max_z]]),
                np.array([[min_x, max_y, min_z], [max_x, max_y, min_z], [max_x, max_y, max_z], [min_x, max_y, max_z]]),
                np.array([[min_x, min_y, max_z], [max_x, min_y, max_z], [max_x, max_y, max_z], [min_x, max_y, max_z]]),
                np.array([[min_x, min_y, min_z], [max_x, min_y, min_z], [max_x, max_y, min_z], [min_x, max_y, min_z]]),
            ]
            all_faces.extend(faces)
        
        obstacles = np.zeros((4, 3, len(all_faces)))
        for i, face in enumerate(all_faces):
            obstacles[:, :, i] = face
        return obstacles
    
    def is_collision_free(self, point1, point2, obstacle_boxes, n_checks=20):
        """Verifica si el segmento está libre de colisiones"""
        if len(obstacle_boxes) == 0:
            return True
        
        for alpha in np.linspace(0, 1, n_checks):
            check_point = point1 + alpha * (point2 - point1)
            for box in obstacle_boxes:
                min_x, min_y, min_z, max_x, max_y, max_z = box
                if (min_x <= check_point[0] <= max_x and
                    min_y <= check_point[1] <= max_y and
                    min_z <= check_point[2] <= max_z):
                    return False
        return True
    
    def rrt_timer_callback(self):
        """Timer callback - ejecuta RRT cada 100ms"""
        with self.data_lock:
            position = self.current_position.copy() if self.current_position is not None else None
            obstacle_boxes = self.obstacle_boxes.copy() if self.obstacle_boxes else []
        
        if position is None:
            return
        
        dist_to_goal = np.linalg.norm(position - self.goal_point)
        
        if dist_to_goal < 0.5:
            self.get_logger().info('🎯 ¡GOAL ALCANZADO!', throttle_duration_sec=2.0)
            return
        
        start_time = time.time()
        path = self.run_rrt(position, self.goal_point, obstacle_boxes)
        elapsed = (time.time() - start_time) * 1000
        
        if path is not None and len(path) > 0:
            self.last_path = path
            self.path_count += 1
            
            self.publish_path(path)
            self.publish_markers(path, position)
            self.save_waypoints(path)
            
            if self.path_count % 10 == 0:
                self.get_logger().info(
                    f'✅ RRT #{self.path_count}: {len(path)} wp, '
                    f'{elapsed:.1f}ms, dist={dist_to_goal:.1f}m, obs={len(obstacle_boxes)}'
                )
    
    def publish_path(self, path):
        """Publica el path"""
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'world'
        
        for point in path:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = float(point[0])
            pose.pose.position.y = float(point[1])
            pose.pose.position.z = float(point[2])
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        
        self.path_pub.publish(path_msg)
    
    def publish_markers(self, path, drone_pos):
        """Publica markers para RViz"""
        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        
        # Path
        path_marker = Marker()
        path_marker.header.stamp = stamp
        path_marker.header.frame_id = 'world'
        path_marker.ns = 'rrt_path'
        path_marker.id = 0
        path_marker.type = Marker.LINE_STRIP
        path_marker.action = Marker.ADD
        path_marker.scale.x = 0.15
        path_marker.color.g = 1.0
        path_marker.color.a = 1.0
        
        for point in path:
            p = Point()
            p.x, p.y, p.z = float(point[0]), float(point[1]), float(point[2])
            path_marker.points.append(p)
        marker_array.markers.append(path_marker)
        
        # Waypoints
        wp_marker = Marker()
        wp_marker.header.stamp = stamp
        wp_marker.header.frame_id = 'world'
        wp_marker.ns = 'rrt_waypoints'
        wp_marker.id = 1
        wp_marker.type = Marker.SPHERE_LIST
        wp_marker.action = Marker.ADD
        wp_marker.scale.x = wp_marker.scale.y = wp_marker.scale.z = 0.25
        wp_marker.color.b = 1.0
        wp_marker.color.g = 0.5
        wp_marker.color.a = 1.0
        
        for point in path:
            p = Point()
            p.x, p.y, p.z = float(point[0]), float(point[1]), float(point[2])
            wp_marker.points.append(p)
        marker_array.markers.append(wp_marker)
        
        # Drone
        drone_marker = Marker()
        drone_marker.header.stamp = stamp
        drone_marker.header.frame_id = 'world'
        drone_marker.ns = 'drone'
        drone_marker.id = 2
        drone_marker.type = Marker.SPHERE
        drone_marker.action = Marker.ADD
        drone_marker.pose.position.x = float(drone_pos[0])
        drone_marker.pose.position.y = float(drone_pos[1])
        drone_marker.pose.position.z = float(drone_pos[2])
        drone_marker.scale.x = drone_marker.scale.y = drone_marker.scale.z = 0.4
        drone_marker.color.r = 1.0
        drone_marker.color.g = 0.5
        drone_marker.color.a = 1.0
        marker_array.markers.append(drone_marker)
        
        # Línea directa
        line_marker = Marker()
        line_marker.header.stamp = stamp
        line_marker.header.frame_id = 'world'
        line_marker.ns = 'direct'
        line_marker.id = 3
        line_marker.type = Marker.LINE_STRIP
        line_marker.action = Marker.ADD
        line_marker.scale.x = 0.05
        line_marker.color.r = 1.0
        line_marker.color.a = 0.5
        
        p1, p2 = Point(), Point()
        p1.x, p1.y, p1.z = float(drone_pos[0]), float(drone_pos[1]), float(drone_pos[2])
        p2.x, p2.y, p2.z = self.goal_x, self.goal_y, self.goal_z
        line_marker.points.extend([p1, p2])
        marker_array.markers.append(line_marker)
        
        self.markers_pub.publish(marker_array)
    
    def publish_obstacle_markers(self, obstacle_boxes):
        """Publica markers de obstáculos"""
        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        
        delete_marker = Marker()
        delete_marker.header.stamp = stamp
        delete_marker.header.frame_id = 'world'
        delete_marker.action = Marker.DELETEALL
        delete_marker.ns = 'obstacles'
        marker_array.markers.append(delete_marker)
        
        for i, box in enumerate(obstacle_boxes):
            min_x, min_y, min_z, max_x, max_y, max_z = box
            
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = 'world'
            marker.ns = 'obstacles'
            marker.id = i + 1
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            
            marker.pose.position.x = (min_x + max_x) / 2.0
            marker.pose.position.y = (min_y + max_y) / 2.0
            marker.pose.position.z = (min_z + max_z) / 2.0
            marker.pose.orientation.w = 1.0
            
            marker.scale.x = max_x - min_x
            marker.scale.y = max_y - min_y
            marker.scale.z = max_z - min_z
            
            marker.color.r = 1.0
            marker.color.a = 0.5
            
            marker_array.markers.append(marker)
        
        self.obstacles_pub.publish(marker_array)
    
    def publish_goal_marker(self):
        """Publica marker del goal"""
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = 'world'
        marker.ns = 'goal'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = self.goal_x
        marker.pose.position.y = self.goal_y
        marker.pose.position.z = self.goal_z
        marker.scale.x = marker.scale.y = marker.scale.z = 0.5
        marker.color.r = 1.0
        marker.color.a = 1.0
        
        self.create_timer(1.0, lambda: self.goal_marker_pub.publish(marker))
    
    def save_waypoints(self, path):
        """Guarda waypoints"""
        try:
            with open(self.waypoints_file, 'w') as f:
                f.write(f'# RRT Waypoints - {datetime.now()}\n')
                f.write(f'# Goal: [{self.goal_x}, {self.goal_y}, {self.goal_z}]\n')
                for point in path:
                    f.write(f'{point[0]:.4f}, {point[1]:.4f}, {point[2]:.4f}\n')
        except:
            pass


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
