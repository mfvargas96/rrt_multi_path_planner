#!/usr/bin/env python3
"""
RRT Realtime Node V2 - Con detección de obstáculos mejorada
Corrige el problema de que el path atraviesa obstáculos detectados por LIDAR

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
import os
from datetime import datetime
from threading import Lock

# Importar módulos del RRT
from drone_rrt_controller.rrt_planner import RrtPlanner


class RRTRealtimeNode(Node):
    """
    Nodo ROS2 que ejecuta RRT en tiempo real cada 100ms
    Versión 2: Detección de obstáculos mejorada directamente desde nube de puntos
    """
    
    def __init__(self):
        super().__init__('rrt_realtime_node')
        
        # ============================================================
        # DECLARAR PARÁMETROS
        # ============================================================
        self.declare_parameter('goal_x', 5.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_z', 1.5)
        self.declare_parameter('rrt_rate_ms', 100)
        self.declare_parameter('safety_margin', 0.5)
        self.declare_parameter('max_iterations', 1000)
        self.declare_parameter('step_size', 0.4)
        self.declare_parameter('goal_bias', 0.15)
        self.declare_parameter('seeds_per_axis', 5)
        self.declare_parameter('waypoints_file', '/tmp/rrt_waypoints.txt')
        self.declare_parameter('voxel_size', 0.3)  # Tamaño de voxel para clustering
        self.declare_parameter('min_cluster_points', 5)  # Mínimo puntos para considerar obstáculo
        self.declare_parameter('obstacle_inflation', 0.3)  # Inflación adicional de obstáculos
        
        # ============================================================
        # OBTENER PARÁMETROS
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
        self.voxel_size = self.get_parameter('voxel_size').value
        self.min_cluster_points = self.get_parameter('min_cluster_points').value
        self.obstacle_inflation = self.get_parameter('obstacle_inflation').value
        
        self.goal_point = np.array([self.goal_x, self.goal_y, self.goal_z])
        
        # ============================================================
        # ESTADO INTERNO
        # ============================================================
        self.current_position = None
        self.current_yaw = 0.0
        self.lidar_points_global = None  # Puntos ya transformados a frame global
        self.obstacle_boxes = []  # Lista de bounding boxes de obstáculos
        self.last_path = None
        self.data_lock = Lock()
        self.path_count = 0
        
        # ============================================================
        # QoS PARA SENSORES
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
            Odometry,
            '/simple_drone/odom',
            self.odom_callback,
            10
        )
        
        self.lidar_sub = self.create_subscription(
            PointCloud2,
            '/simple_drone/velodyne_points',
            self.lidar_callback,
            sensor_qos
        )
        
        # ============================================================
        # PUBLICADORES
        # ============================================================
        self.path_pub = self.create_publisher(Path, '/rrt/path', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/rrt/markers', 10)
        self.goal_marker_pub = self.create_publisher(Marker, '/rrt/goal', 10)
        self.obstacles_pub = self.create_publisher(MarkerArray, '/rrt/obstacles', 10)
        
        # ============================================================
        # TIMER PARA RRT
        # ============================================================
        timer_period = self.rrt_rate_ms / 1000.0
        self.rrt_timer = self.create_timer(timer_period, self.rrt_timer_callback)
        
        # ============================================================
        # INICIALIZACIÓN
        # ============================================================
        self.get_logger().info('=' * 60)
        self.get_logger().info('🚁 RRT REALTIME NODE V2 - DETECCIÓN MEJORADA')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'📍 Goal: [{self.goal_x:.2f}, {self.goal_y:.2f}, {self.goal_z:.2f}]')
        self.get_logger().info(f'⏱️  Rate: {self.rrt_rate_ms}ms')
        self.get_logger().info(f'🛡️  Safety margin: {self.safety_margin}m')
        self.get_logger().info(f'📦 Voxel size: {self.voxel_size}m')
        self.get_logger().info('=' * 60)
        
        self.publish_goal_marker()
        
    def odom_callback(self, msg):
        """Callback de odometría"""
        with self.data_lock:
            self.current_position = np.array([
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                msg.pose.pose.position.z
            ])
            
            q = msg.pose.pose.orientation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            self.current_yaw = np.arctan2(siny_cosp, cosy_cosp)
    
    def lidar_callback(self, msg):
        """Callback de LIDAR - procesa y transforma puntos a frame global"""
        try:
            # Obtener posición actual
            with self.data_lock:
                if self.current_position is None:
                    return
                drone_pos = self.current_position.copy()
                drone_yaw = self.current_yaw
            
            # Parsear nube de puntos
            points_local = self.pointcloud2_to_xyz(msg)
            
            if points_local is None or len(points_local) < 10:
                return
            
            # Transformar a frame global
            cos_yaw = np.cos(drone_yaw)
            sin_yaw = np.sin(drone_yaw)
            
            points_global = np.zeros_like(points_local)
            points_global[:, 0] = points_local[:, 0] * cos_yaw - points_local[:, 1] * sin_yaw + drone_pos[0]
            points_global[:, 1] = points_local[:, 0] * sin_yaw + points_local[:, 1] * cos_yaw + drone_pos[1]
            points_global[:, 2] = points_local[:, 2] + drone_pos[2]
            
            # Filtrar puntos válidos (no suelo, no muy lejos, no muy cerca)
            valid_mask = (
                (points_global[:, 2] > 0.2) &  # No suelo
                (points_global[:, 2] < 10.0) &  # No muy alto
                (np.linalg.norm(points_local[:, :2], axis=1) > 0.5) &  # No muy cerca del drone
                (np.linalg.norm(points_local[:, :2], axis=1) < 15.0)  # No muy lejos
            )
            
            points_filtered = points_global[valid_mask]
            
            if len(points_filtered) < 5:
                return
            
            # Detectar obstáculos usando clustering simple
            obstacle_boxes = self.detect_obstacles_clustering(points_filtered)
            
            with self.data_lock:
                self.lidar_points_global = points_filtered
                self.obstacle_boxes = obstacle_boxes
            
            # Publicar visualización de obstáculos detectados
            self.publish_obstacle_markers(obstacle_boxes)
                    
        except Exception as e:
            self.get_logger().warn(f'Error procesando LIDAR: {e}')
    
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
        
        if x_offset is None or y_offset is None or z_offset is None:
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
    
    def detect_obstacles_clustering(self, points):
        """
        Detecta obstáculos usando voxel grid clustering simple
        Retorna lista de bounding boxes: [(min_x, min_y, min_z, max_x, max_y, max_z), ...]
        """
        if len(points) < self.min_cluster_points:
            return []
        
        # Crear voxel grid
        voxel_size = self.voxel_size
        
        # Discretizar puntos a voxels
        voxel_indices = np.floor(points / voxel_size).astype(int)
        
        # Encontrar voxels únicos ocupados
        unique_voxels = {}
        for i, voxel in enumerate(voxel_indices):
            key = tuple(voxel)
            if key not in unique_voxels:
                unique_voxels[key] = []
            unique_voxels[key].append(points[i])
        
        # Clustering simple: agrupar voxels adyacentes
        clusters = []
        visited = set()
        
        for voxel_key in unique_voxels.keys():
            if voxel_key in visited:
                continue
            
            # BFS para encontrar cluster
            cluster_points = []
            queue = [voxel_key]
            
            while queue:
                current = queue.pop(0)
                if current in visited:
                    continue
                if current not in unique_voxels:
                    continue
                    
                visited.add(current)
                cluster_points.extend(unique_voxels[current])
                
                # Añadir vecinos (6-connectivity)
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
        
        # Convertir clusters a bounding boxes
        obstacle_boxes = []
        margin = self.safety_margin + self.obstacle_inflation
        
        for cluster in clusters:
            min_pt = np.min(cluster, axis=0) - margin
            max_pt = np.max(cluster, axis=0) + margin
            obstacle_boxes.append((min_pt[0], min_pt[1], min_pt[2], 
                                   max_pt[0], max_pt[1], max_pt[2]))
        
        return obstacle_boxes
    
    def run_rrt(self, start_point, goal_point, obstacle_boxes):
        """Ejecuta el algoritmo RRT con los bounding boxes como obstáculos"""
        try:
            treesMax = self.seeds_per_axis ** 3 * 3 + 2
            rrt = RrtPlanner(treesMax, self.seeds_per_axis, 'extVector')
            rrt.stepSize = self.step_size
            rrt.goalBias = self.goal_bias
            rrt.maxIterations = self.max_iterations
            
            rrt.SetStartPoint(start_point)
            rrt.SetGoal(goal_point)
            
            # Calcular límites del espacio de búsqueda
            min_x = min(start_point[0], goal_point[0]) - 3.0
            max_x = max(start_point[0], goal_point[0]) + 3.0
            min_y = min(start_point[1], goal_point[1]) - 3.0
            max_y = max(start_point[1], goal_point[1]) + 3.0
            min_z = max(0.2, min(start_point[2], goal_point[2]) - 1.0)
            max_z = max(start_point[2], goal_point[2]) + 1.0
            
            limits = np.array([
                [min_x, max_x],
                [min_y, max_y],
                [min_z, max_z]
            ])
            rrt.SetLim(limits)
            
            # Convertir bounding boxes a formato de obstáculos para el RRT
            if len(obstacle_boxes) > 0:
                obstacles = self.boxes_to_obstacles(obstacle_boxes)
                rrt.SetObstacle(obstacles)
            else:
                rrt.SetObstacle(np.zeros((4, 3, 1)))
            
            rrt.GenerateObstacles()
            
            # IMPORTANTE: Sobrescribir la función de colisión con nuestra versión
            rrt.obstaclesProcessed = []
            for box in obstacle_boxes:
                rrt.obstaclesProcessed.append(box)
            
            # Monkey-patch la función de colisión
            original_collision_free = rrt._isCollisionFree
            rrt._isCollisionFree = lambda p1, p2, n=20: self.is_collision_free(p1, p2, obstacle_boxes, n)
            
            success = rrt.Run()
            
            if success and len(rrt.smoothedPath) > 0:
                return rrt.smoothedPath
            elif success and len(rrt.path) > 0:
                return rrt.path
            else:
                return None
                
        except Exception as e:
            self.get_logger().warn(f'Error en RRT: {e}')
            import traceback
            traceback.print_exc()
            return None
    
    def boxes_to_obstacles(self, boxes):
        """Convierte lista de bounding boxes a formato de obstáculos del RRT"""
        if len(boxes) == 0:
            return np.zeros((4, 3, 1))
        
        # Crear 6 caras por cada caja (cubo)
        all_faces = []
        
        for box in boxes:
            min_x, min_y, min_z, max_x, max_y, max_z = box
            
            # Cara frontal (x = max_x)
            face1 = np.array([
                [max_x, min_y, min_z],
                [max_x, max_y, min_z],
                [max_x, max_y, max_z],
                [max_x, min_y, max_z]
            ])
            all_faces.append(face1)
            
            # Cara trasera (x = min_x)
            face2 = np.array([
                [min_x, min_y, min_z],
                [min_x, max_y, min_z],
                [min_x, max_y, max_z],
                [min_x, min_y, max_z]
            ])
            all_faces.append(face2)
            
            # Cara izquierda (y = min_y)
            face3 = np.array([
                [min_x, min_y, min_z],
                [max_x, min_y, min_z],
                [max_x, min_y, max_z],
                [min_x, min_y, max_z]
            ])
            all_faces.append(face3)
            
            # Cara derecha (y = max_y)
            face4 = np.array([
                [min_x, max_y, min_z],
                [max_x, max_y, min_z],
                [max_x, max_y, max_z],
                [min_x, max_y, max_z]
            ])
            all_faces.append(face4)
            
            # Cara superior (z = max_z)
            face5 = np.array([
                [min_x, min_y, max_z],
                [max_x, min_y, max_z],
                [max_x, max_y, max_z],
                [min_x, max_y, max_z]
            ])
            all_faces.append(face5)
            
            # Cara inferior (z = min_z)
            face6 = np.array([
                [min_x, min_y, min_z],
                [max_x, min_y, min_z],
                [max_x, max_y, min_z],
                [min_x, max_y, min_z]
            ])
            all_faces.append(face6)
        
        # Convertir a formato (4, 3, N)
        obstacles = np.zeros((4, 3, len(all_faces)))
        for i, face in enumerate(all_faces):
            obstacles[:, :, i] = face
        
        return obstacles
    
    def is_collision_free(self, point1, point2, obstacle_boxes, n_checks=20):
        """
        Verifica si el segmento entre point1 y point2 está libre de colisiones
        usando bounding boxes directamente
        """
        if len(obstacle_boxes) == 0:
            return True
        
        # Verificar puntos a lo largo del segmento
        for alpha in np.linspace(0, 1, n_checks):
            check_point = point1 + alpha * (point2 - point1)
            
            for box in obstacle_boxes:
                min_x, min_y, min_z, max_x, max_y, max_z = box
                
                # Verificar si el punto está dentro del bounding box
                if (min_x <= check_point[0] <= max_x and
                    min_y <= check_point[1] <= max_y and
                    min_z <= check_point[2] <= max_z):
                    return False  # Colisión detectada
        
        return True  # Sin colisión
    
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
        
        # Ejecutar RRT con bounding boxes como obstáculos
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
                    f'✅ RRT #{self.path_count}: {len(path)} waypoints, '
                    f'{elapsed:.1f}ms, dist={dist_to_goal:.2f}m, '
                    f'obstacles={len(obstacle_boxes)}'
                )
        else:
            self.get_logger().warn(
                f'⚠️ No path found ({elapsed:.1f}ms, obstacles={len(obstacle_boxes)})', 
                throttle_duration_sec=1.0
            )
    
    def publish_path(self, path):
        """Publica el path en /rrt/path"""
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
        """Publica markers para visualización en RViz"""
        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        
        # Marker 0: Path como línea
        path_marker = Marker()
        path_marker.header.stamp = stamp
        path_marker.header.frame_id = 'world'
        path_marker.ns = 'rrt_path'
        path_marker.id = 0
        path_marker.type = Marker.LINE_STRIP
        path_marker.action = Marker.ADD
        path_marker.scale.x = 0.15
        path_marker.color.r = 0.0
        path_marker.color.g = 1.0
        path_marker.color.b = 0.0
        path_marker.color.a = 1.0
        
        for point in path:
            p = Point()
            p.x = float(point[0])
            p.y = float(point[1])
            p.z = float(point[2])
            path_marker.points.append(p)
        
        marker_array.markers.append(path_marker)
        
        # Marker 1: Waypoints
        waypoints_marker = Marker()
        waypoints_marker.header.stamp = stamp
        waypoints_marker.header.frame_id = 'world'
        waypoints_marker.ns = 'rrt_waypoints'
        waypoints_marker.id = 1
        waypoints_marker.type = Marker.SPHERE_LIST
        waypoints_marker.action = Marker.ADD
        waypoints_marker.scale.x = 0.25
        waypoints_marker.scale.y = 0.25
        waypoints_marker.scale.z = 0.25
        waypoints_marker.color.r = 0.0
        waypoints_marker.color.g = 0.5
        waypoints_marker.color.b = 1.0
        waypoints_marker.color.a = 1.0
        
        for point in path:
            p = Point()
            p.x = float(point[0])
            p.y = float(point[1])
            p.z = float(point[2])
            waypoints_marker.points.append(p)
        
        marker_array.markers.append(waypoints_marker)
        
        # Marker 2: Posición del drone
        drone_marker = Marker()
        drone_marker.header.stamp = stamp
        drone_marker.header.frame_id = 'world'
        drone_marker.ns = 'drone_position'
        drone_marker.id = 2
        drone_marker.type = Marker.SPHERE
        drone_marker.action = Marker.ADD
        drone_marker.pose.position.x = float(drone_pos[0])
        drone_marker.pose.position.y = float(drone_pos[1])
        drone_marker.pose.position.z = float(drone_pos[2])
        drone_marker.scale.x = 0.4
        drone_marker.scale.y = 0.4
        drone_marker.scale.z = 0.4
        drone_marker.color.r = 1.0
        drone_marker.color.g = 0.5
        drone_marker.color.b = 0.0
        drone_marker.color.a = 1.0
        
        marker_array.markers.append(drone_marker)
        
        # Marker 3: Línea directa al goal
        direct_marker = Marker()
        direct_marker.header.stamp = stamp
        direct_marker.header.frame_id = 'world'
        direct_marker.ns = 'direct_line'
        direct_marker.id = 3
        direct_marker.type = Marker.LINE_STRIP
        direct_marker.action = Marker.ADD
        direct_marker.scale.x = 0.05
        direct_marker.color.r = 1.0
        direct_marker.color.g = 0.0
        direct_marker.color.b = 0.0
        direct_marker.color.a = 0.5
        
        p1 = Point()
        p1.x = float(drone_pos[0])
        p1.y = float(drone_pos[1])
        p1.z = float(drone_pos[2])
        direct_marker.points.append(p1)
        
        p2 = Point()
        p2.x = float(self.goal_point[0])
        p2.y = float(self.goal_point[1])
        p2.z = float(self.goal_point[2])
        direct_marker.points.append(p2)
        
        marker_array.markers.append(direct_marker)
        
        self.markers_pub.publish(marker_array)
    
    def publish_obstacle_markers(self, obstacle_boxes):
        """Publica markers de los obstáculos detectados"""
        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        
        # Primero eliminar markers anteriores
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
            
            # Posición (centro del cubo)
            marker.pose.position.x = (min_x + max_x) / 2.0
            marker.pose.position.y = (min_y + max_y) / 2.0
            marker.pose.position.z = (min_z + max_z) / 2.0
            marker.pose.orientation.w = 1.0
            
            # Escala (tamaño del cubo)
            marker.scale.x = max_x - min_x
            marker.scale.y = max_y - min_y
            marker.scale.z = max_z - min_z
            
            # Color rojo semi-transparente
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 0.4
            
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
        marker.scale.x = 0.5
        marker.scale.y = 0.5
        marker.scale.z = 0.5
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        
        self.create_timer(1.0, lambda: self.goal_marker_pub.publish(marker))
    
    def save_waypoints(self, path):
        """Guarda waypoints en archivo"""
        try:
            timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
            
            with open(self.waypoints_file, 'w') as f:
                f.write(f'# RRT Waypoints - {timestamp}\n')
                f.write(f'# Goal: [{self.goal_x}, {self.goal_y}, {self.goal_z}]\n')
                f.write(f'# Num waypoints: {len(path)}\n')
                f.write('# Format: x, y, z\n')
                f.write('#' + '='*50 + '\n')
                
                for point in path:
                    f.write(f'{point[0]:.4f}, {point[1]:.4f}, {point[2]:.4f}\n')
                    
        except Exception as e:
            self.get_logger().warn(f'Error guardando waypoints: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = RRTRealtimeNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Nodo detenido por usuario')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
