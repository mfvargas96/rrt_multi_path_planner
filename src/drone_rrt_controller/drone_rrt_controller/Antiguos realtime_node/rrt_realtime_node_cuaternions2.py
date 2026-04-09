#!/usr/bin/env python3
"""
RRT Realtime Node V6 - Menos estricto, pero filtra suelo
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
"""***************************************"""
#from geometry_msgs.msg import Vector3
"""***************************************"""

class RRTRealtimeNode(Node):
    
    def __init__(self):
        super().__init__('rrt_realtime_node')
        
        # Parámetros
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
        
        # Filtrado MENOS estricto
        self.declare_parameter('min_distance_xy', 0.8)      # Reducido de 1.5
        self.declare_parameter('max_distance_xy', 12.0)
        self.declare_parameter('min_height_global', 0.3)    # Filtro de suelo
        self.declare_parameter('min_cluster_points', 8)     # Reducido de 15
        self.declare_parameter('min_cluster_height', 0.2)   # Reducido de 0.3
        self.declare_parameter('voxel_size', 0.3)           # Reducido de 0.4
        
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
        self.last_path = None
        self.data_lock = Lock()
        self.path_count = 0
        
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
        
	# Para leer los angulos de euler
	#self.euler_pub = self.create_publisher(Vector3, '/drone/euler_angles', 10)
        
        # Timer
        self.rrt_timer = self.create_timer(self.rrt_rate_ms / 1000.0, self.rrt_timer_callback)
        
        self.get_logger().info('=' * 60)
        self.get_logger().info('🚁 RRT REALTIME NODE V6 - MENOS ESTRICTO')
        self.get_logger().info(f'📍 Goal: [{self.goal_x}, {self.goal_y}, {self.goal_z}]')
        self.get_logger().info('=' * 60)
        
        self.publish_goal_marker()
    
    def quaternion_to_euler(self, q):
        """
        Convierte quaternion a Euler (roll, pitch, yaw)
        Fórmula estándar ZYX
        """
        # Roll (X)
        sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1.0 - 2.0 * (q.x**2 + q.y**2)
        roll = np.arctan2(sinr_cosp, cosr_cosp)
        
        # Pitch (Y)
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        sinp = np.clip(sinp, -1.0, 1.0)  # Evitar errores numéricos
        pitch = np.arcsin(sinp)
        
        # Yaw (Z)
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y**2 + q.z**2)
        yaw = np.arctan2(siny_cosp, cosy_cosp)
        
        return roll, pitch, yaw
    
    def compensate_tilt(self, points, roll, pitch):
        """Compensa inclinación del drone"""
        # Rotación inversa Roll (X)
        cr, sr = np.cos(-roll), np.sin(-roll)
        R_roll = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        
        # Rotación inversa Pitch (Y)
        cp, sp = np.cos(-pitch), np.sin(-pitch)
        R_pitch = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        
        # Aplicar: primero pitch, luego roll
        R = R_roll @ R_pitch
        return (R @ points.T).T
    
    def odom_callback(self, msg):
        with self.data_lock:
            self.current_position = np.array([
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                msg.pose.pose.position.z
            ])
            q = msg.pose.pose.orientation
            self.current_roll, self.current_pitch, self.current_yaw = self.quaternion_to_euler(q)

	#euler_msg = Vector3()
	#euler_msg.x = self.current_roll
	#euler_msg.y = self.current_pitch
	#euler_msg.z = self.current_yaw
	#self.euler_pub.publish(euler_msg)

    
    def lidar_callback(self, msg):
        try:
            with self.data_lock:
                if self.current_position is None:
                    return
                drone_pos = self.current_position.copy()
                drone_yaw = self.current_yaw
                drone_pitch = self.current_pitch
                drone_roll = self.current_roll
                drone_z = drone_pos[2]
            
            points_local = self.pointcloud2_to_xyz(msg)
            if points_local is None or len(points_local) < 10:
                return
            
            # Compensar inclinación
            points_leveled = self.compensate_tilt(points_local, drone_roll, drone_pitch)
            
            # Filtro distancia horizontal (menos estricto)
            dist_xy = np.sqrt(points_leveled[:, 0]**2 + points_leveled[:, 1]**2)
            mask = (dist_xy > self.min_distance_xy) & (dist_xy < self.max_distance_xy)
            points_filtered = points_leveled[mask]
            
            if len(points_filtered) < 10:
                return
            
            # Transformar a global (solo YAW)
            cy, sy = np.cos(drone_yaw), np.sin(drone_yaw)
            points_global = np.zeros_like(points_filtered)
            points_global[:, 0] = points_filtered[:, 0] * cy - points_filtered[:, 1] * sy + drone_pos[0]
            points_global[:, 1] = points_filtered[:, 0] * sy + points_filtered[:, 1] * cy + drone_pos[1]
            points_global[:, 2] = points_filtered[:, 2] + drone_pos[2]
            
            # FILTRO SUELO: Solo eliminar puntos muy bajos
            mask_not_ground = points_global[:, 2] > self.min_height_global
            points_final = points_global[mask_not_ground]
            
            if len(points_final) < self.min_cluster_points:
                with self.data_lock:
                    self.obstacle_boxes = []
                self.publish_obstacle_markers([])
                return
            
            # Detectar obstáculos
            obstacle_boxes = self.detect_obstacles(points_final, drone_pos)
            
            with self.data_lock:
                self.obstacle_boxes = obstacle_boxes
            
            self.publish_obstacle_markers(obstacle_boxes)
                    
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
    
    def detect_obstacles(self, points, drone_pos):
        """Detecta obstáculos - menos estricto pero filtra suelo"""
        if len(points) < self.min_cluster_points:
            return []
        
        # Voxel clustering
        voxel_idx = np.floor(points / self.voxel_size).astype(int)
        voxels = {}
        for i, v in enumerate(voxel_idx):
            key = tuple(v)
            if key not in voxels:
                voxels[key] = []
            voxels[key].append(points[i])
        
        # BFS clustering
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
        
        # Crear bounding boxes
        boxes = []
        for cluster in clusters:
            min_pt = np.min(cluster, axis=0)
            max_pt = np.max(cluster, axis=0)
            
            height = max_pt[2] - min_pt[2]
            width_x = max_pt[0] - min_pt[0]
            width_y = max_pt[1] - min_pt[1]
            
            # ÚNICO FILTRO: No suelo (cluster plano y bajo)
            if height < self.min_cluster_height and max_pt[2] < self.min_height_global + 0.3:
                continue  # Es suelo
            
            # ÚNICO FILTRO: Cluster enorme plano = suelo
            if width_x > 5.0 and width_y > 5.0 and height < 0.3:
                continue  # Es suelo
            
            # Todo lo demás es obstáculo válido
            m = self.safety_margin
            box = (
                min_pt[0] - m, min_pt[1] - m, max(min_pt[2] - m, 0.1),
                max_pt[0] + m, max_pt[1] + m, max_pt[2] + m
            )
            boxes.append(box)
        
        return boxes
    
    def run_rrt(self, start, goal, obstacles):
        try:
            rrt = RrtPlanner(self.seeds_per_axis**3*3+2, self.seeds_per_axis, 'extVector')
            rrt.stepSize = self.step_size
            rrt.goalBias = self.goal_bias
            rrt.maxIterations = self.max_iterations
            
            rrt.SetStartPoint(start)
            rrt.SetGoal(goal)
            
            lim = np.array([
                [min(start[0], goal[0])-3, max(start[0], goal[0])+3],
                [min(start[1], goal[1])-3, max(start[1], goal[1])+3],
                [max(0.3, min(start[2], goal[2])-1), max(start[2], goal[2])+2]
            ])
            rrt.SetLim(lim)
            
            if obstacles:
                rrt.SetObstacle(self.boxes_to_obs(obstacles))
            else:
                rrt.SetObstacle(np.zeros((4,3,1)))
            
            rrt.GenerateObstacles()
            rrt._isCollisionFree = lambda p1, p2, n=20: self.collision_free(p1, p2, obstacles, n)
            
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
        
        if pos is None:
            return
        
        dist = np.linalg.norm(pos - self.goal_point)
        if dist < 0.5:
            return
        
        path = self.run_rrt(pos, self.goal_point, obs)
        
        if path is not None:
            self.path_count += 1
            self.publish_path(path)
            self.publish_markers(path, pos)
            if self.path_count % 10 == 0:
                self.get_logger().info(f'✅ RRT #{self.path_count}: {len(path)} wp, obs={len(obs)}')
    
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
        
        # Path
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
