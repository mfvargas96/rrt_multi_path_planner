#!/usr/bin/env python3
"""
RRT Realtime Node V8 - SOLO intención de movimiento
Basado en rrt_realtime_node_SI_VALE.py
El RRT genera paths SOLO en la dirección de intención del usuario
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
from collections import deque
from threading import Lock

from drone_rrt_controller.rrt_planner import RrtPlanner


class RRTRealtimeNode(Node):
    
    def __init__(self):
        super().__init__('rrt_realtime_node')
        
        # Parámetros
        self.declare_parameter('goal_x', 10.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_z', 1.5)
        self.declare_parameter('rrt_rate_ms', 50)
        self.declare_parameter('safety_margin', 0.5)
        self.declare_parameter('max_iterations', 500)
        self.declare_parameter('step_size', 0.4)
        self.declare_parameter('goal_bias', 0.15)
        self.declare_parameter('seeds_per_axis', 5)
        self.declare_parameter('waypoints_file', '/tmp/rrt_waypoints.txt')
        
        # Filtrado
        self.declare_parameter('min_distance_xy', 0.8)
        self.declare_parameter('max_distance_xy', 12.0)
        self.declare_parameter('min_height_global', 0.3)
        self.declare_parameter('min_cluster_points', 8)
        self.declare_parameter('min_cluster_height', 0.2)
        self.declare_parameter('voxel_size', 0.3)
        
        # Umbral de inclinación (5° - más permisivo para detectar obstáculos)
        self.max_tilt_rad = np.radians(1.0)
        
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
        
        self.goal_point = np.array([self.goal_x, self.goal_y, self.goal_z])
        
        # Estado
        self.current_position = None
        self.current_yaw = 0.0
        self.current_pitch = 0.0
        self.current_roll = 0.0
        self.obstacle_boxes = []
        self.data_lock = Lock()
        self.path_count = 0
        
        # INTENCIÓN: Historial de últimas 10 posiciones
        self.position_history = deque(maxlen=10)
        self.intention_vector = np.array([0.0, 0.0, 0.0])
        
        # QoS
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Suscriptores
        self.odom_sub = self.create_subscription(
            Odometry, '/simple_drone/odom', self.odom_callback, 10)
        self.lidar_sub = self.create_subscription(
            PointCloud2, '/simple_drone/velodyne_points', self.lidar_callback, sensor_qos)
        
        # Publicadores
        self.path_pub = self.create_publisher(Path, '/rrt/path', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/rrt/markers', 10)
        self.goal_marker_pub = self.create_publisher(Marker, '/rrt/goal', 10)
        self.obstacles_pub = self.create_publisher(MarkerArray, '/rrt/obstacles', 10)
        self.intention_pub = self.create_publisher(Marker, '/rrt/intention', 10)
        
        # Timers
        self.rrt_timer = self.create_timer(self.rrt_rate_ms / 1000.0, self.rrt_timer_callback)
        self.intention_timer = self.create_timer(0.1, self.intention_timer_callback)  # 10Hz
        
        self.get_logger().info('=' * 60)
        self.get_logger().info('🚁 RRT V8 - SOLO INTENCIÓN DE MOVIMIENTO')
        self.get_logger().info(f'📍 Goal: [{self.goal_x}, {self.goal_y}, {self.goal_z}]')
        self.get_logger().info('=' * 60)
        
        self.publish_goal_marker()
    
    def quaternion_to_euler(self, q):
        """Quaternion a Euler (roll, pitch, yaw)"""
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x**2 + q.y**2)
        roll = np.arctan2(sinr_cosp, cosr_cosp)
        
        sinp = np.clip(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0)
        pitch = np.arcsin(sinp)
        
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y**2 + q.z**2)
        yaw = np.arctan2(siny_cosp, cosy_cosp)
        
        return roll, pitch, yaw
    
    def calculate_intention(self):
        """Calcula vector de intención desde las últimas 10 posiciones"""
        if len(self.position_history) < 2:
            return np.array([0.0, 0.0, 0.0])
        
        # Vector desde posición más antigua a la actual
        oldest = self.position_history[0]
        newest = self.position_history[-1]
        
        intention = newest - oldest
        norm = np.linalg.norm(intention)
        
        # Solo si hay movimiento significativo (> 5cm)
        if norm > 0.05:
            return intention / norm  # Normalizado
        return np.array([0.0, 0.0, 0.0])
    
    def odom_callback(self, msg):
        with self.data_lock:
            self.current_position = np.array([
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                msg.pose.pose.position.z
            ])
            q = msg.pose.pose.orientation
            self.current_roll, self.current_pitch, self.current_yaw = self.quaternion_to_euler(q)
            
            # Agregar al historial
            self.position_history.append(self.current_position.copy())
            
            # Calcular intención
            self.intention_vector = self.calculate_intention()
    
    def intention_timer_callback(self):
        """Publica flecha de intención SIEMPRE (20Hz)"""
        with self.data_lock:
            if self.current_position is None:
                return
            pos = self.current_position.copy()
            intention = self.intention_vector.copy()
        
        m = Marker()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.ns, m.id = 'intention', 0
        m.type = Marker.ARROW
        m.action = Marker.ADD
        
        # Inicio: posición del drone
        p1 = Point()
        p1.x, p1.y, p1.z = float(pos[0]), float(pos[1]), float(pos[2])
        
        # Fin: 2m en dirección de intención
        scale = 2.0
        p2 = Point()
        p2.x = float(pos[0] + intention[0] * scale)
        p2.y = float(pos[1] + intention[1] * scale)
        p2.z = float(pos[2] + intention[2] * scale)
        
        m.points = [p1, p2]
        m.scale.x = 0.15  # Grosor cuerpo
        m.scale.y = 0.3   # Grosor punta
        m.scale.z = 0.0
        
        # Cyan
        m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 1.0, 1.0
        
        self.intention_pub.publish(m)
    
    def lidar_callback(self, msg):
        try:
            with self.data_lock:
                if self.current_position is None:
                    return
                drone_pos = self.current_position.copy()
                drone_yaw = self.current_yaw
                drone_pitch = self.current_pitch
                drone_roll = self.current_roll
            
            # Ignorar si inclinación > umbral
            if abs(drone_pitch) > self.max_tilt_rad or abs(drone_roll) > self.max_tilt_rad:
                return
            
            points_local = self.pointcloud2_to_xyz(msg)
            if points_local is None or len(points_local) < 10:
                return
            
            # Filtro distancia
            dist_xy = np.sqrt(points_local[:, 0]**2 + points_local[:, 1]**2)
            mask = (dist_xy > self.min_distance_xy) & (dist_xy < self.max_distance_xy)
            points_filtered = points_local[mask]
            
            if len(points_filtered) < 10:
                return
            
            # Transformar a global (solo YAW)
            cy, sy = np.cos(drone_yaw), np.sin(drone_yaw)
            points_global = np.zeros_like(points_filtered)
            points_global[:, 0] = points_filtered[:, 0] * cy - points_filtered[:, 1] * sy + drone_pos[0]
            points_global[:, 1] = points_filtered[:, 0] * sy + points_filtered[:, 1] * cy + drone_pos[1]
            points_global[:, 2] = points_filtered[:, 2] + drone_pos[2]
            
            # Filtro suelo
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
            self.get_logger().warn(f'Error: {e}')
    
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
            
            if height < self.min_cluster_height and max_pt[2] < self.min_height_global + 0.3:
                continue
            if width_x > 5.0 and width_y > 5.0 and height < 0.3:
                continue
            
            m = self.safety_margin
            boxes.append((
                min_pt[0]-m, min_pt[1]-m, max(min_pt[2]-m, 0.1),
                max_pt[0]+m, max_pt[1]+m, max_pt[2]+m
            ))
        
        return boxes
    
    def sample_only_intention(self, start, intention, limits):
        """
        Samplea SOLO en la dirección de intención.
        100% de los puntos van hacia donde el usuario se mueve.
        """
        if np.linalg.norm(intention) < 0.01:
            # Sin intención clara, samplear en línea recta adelante
            intention = np.array([1.0, 0.0, 0.0])
        
        # Distancia aleatoria entre 0.5 y 5 metros en dirección de intención
        distance = np.random.uniform(0.5, 5.0)
        
        # Pequeña variación perpendicular para explorar alternativas
        # Crear vectores perpendiculares a la intención
        if abs(intention[2]) < 0.9:
            perp1 = np.cross(intention, np.array([0, 0, 1]))
        else:
            perp1 = np.cross(intention, np.array([1, 0, 0]))
        perp1 = perp1 / np.linalg.norm(perp1)
        perp2 = np.cross(intention, perp1)
        
        # Variación pequeña perpendicular (máx 0.5m)
        var1 = np.random.uniform(-0.5, 0.5)
        var2 = np.random.uniform(-0.5, 0.5)
        
        # Punto sampleado
        point = start + intention * distance + perp1 * var1 + perp2 * var2
        
        # Clamp a límites
        point[0] = np.clip(point[0], limits[0, 0], limits[0, 1])
        point[1] = np.clip(point[1], limits[1, 0], limits[1, 1])
        point[2] = np.clip(point[2], limits[2, 0], limits[2, 1])
        
        return point
    
    def run_rrt(self, start, goal, obstacles, intention):
        """RRT con sampling SOLO en dirección de intención"""
        try:
            rrt = RrtPlanner(self.seeds_per_axis**3*3+2, self.seeds_per_axis, 'extVector')
            rrt.stepSize = self.step_size
            rrt.goalBias = 0.0  # SIN goal bias, solo intención
            rrt.maxIterations = self.max_iterations
            
            rrt.SetStartPoint(start)
            rrt.SetGoal(goal)
            
            lim = np.array([
                [min(start[0], goal[0])-5, max(start[0], goal[0])+5],
                [min(start[1], goal[1])-5, max(start[1], goal[1])+5],
                [max(0.3, min(start[2], goal[2])-2), max(start[2], goal[2])+3]
            ])
            rrt.SetLim(lim)
            
            if obstacles:
                rrt.SetObstacle(self.boxes_to_obs(obstacles))
            else:
                rrt.SetObstacle(np.zeros((4,3,1)))
            
            rrt.GenerateObstacles()
            rrt._isCollisionFree = lambda p1, p2, n=20: self.collision_free(p1, p2, obstacles, n)
            
            # Sobrescribir sampling: SOLO intención
            rrt._samplePoint = lambda: self.sample_only_intention(start, intention, lim)
            
            if rrt.Run() and len(rrt.smoothedPath) > 0:
                return rrt.smoothedPath
            return rrt.path if len(rrt.path) > 0 else None
        except:
            return None
    
    def boxes_to_obs(self, boxes):
        faces = []
        for b in boxes:
            x0,y0,z0,x1,y1,z1 = b
            faces.extend([
                np.array([[x1,y0,z0],[x1,y1,z0],[x1,y1,z1],[x1,y0,z1]]),
                np.array([[x0,y0,z0],[x0,y1,z0],[x0,y1,z1],[x0,y0,z1]]),
                np.array([[x0,y0,z0],[x1,y0,z0],[x1,y0,z1],[x0,y0,z1]]),
                np.array([[x0,y1,z0],[x1,y1,z0],[x1,y1,z1],[x0,y1,z1]]),
                np.array([[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]]),
                np.array([[x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0]]),
            ])
        obs = np.zeros((4,3,len(faces)))
        for i,f in enumerate(faces):
            obs[:,:,i] = f
        return obs
    
    def collision_free(self, p1, p2, boxes, n=20):
        if not boxes:
            return True
        for a in np.linspace(0, 1, n):
            p = p1 + a * (p2 - p1)
            for b in boxes:
                if b[0]<=p[0]<=b[3] and b[1]<=p[1]<=b[4] and b[2]<=p[2]<=b[5]:
                    return False
        return True
    
    def rrt_timer_callback(self):
        with self.data_lock:
            pos = self.current_position.copy() if self.current_position is not None else None
            obs = self.obstacle_boxes.copy()
            intention = self.intention_vector.copy()
        
        if pos is None:
            return
        
        dist = np.linalg.norm(pos - self.goal_point)
        if dist < 0.5:
            return
        
        path = self.run_rrt(pos, self.goal_point, obs, intention)
        
        if path is not None:
            self.path_count += 1
            self.publish_path(path)
            self.publish_markers(path, pos)
    
    def publish_path(self, path):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        for p in path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(p[0]), float(p[1]), float(p[2])
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)
    
    def publish_markers(self, path, drone_pos):
        ma = MarkerArray()
        st = self.get_clock().now().to_msg()
        
        m = Marker()
        m.header.stamp, m.header.frame_id = st, 'world'
        m.ns, m.id, m.type, m.action = 'path', 0, Marker.LINE_STRIP, Marker.ADD
        m.scale.x, m.color.g, m.color.a = 0.15, 1.0, 1.0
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
            m.ns, m.id, m.type, m.action = 'obs', i+1, Marker.CUBE, Marker.ADD
            m.pose.position.x = (b[0]+b[3])/2
            m.pose.position.y = (b[1]+b[4])/2
            m.pose.position.z = (b[2]+b[5])/2
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = b[3]-b[0], b[4]-b[1], b[5]-b[2]
            m.color.r, m.color.a = 1.0, 0.5
            ma.markers.append(m)
        
        self.obstacles_pub.publish(ma)
    
    def publish_goal_marker(self):
        m = Marker()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), 'world'
        m.ns, m.id, m.type, m.action = 'goal', 0, Marker.SPHERE, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = self.goal_x, self.goal_y, self.goal_z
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
