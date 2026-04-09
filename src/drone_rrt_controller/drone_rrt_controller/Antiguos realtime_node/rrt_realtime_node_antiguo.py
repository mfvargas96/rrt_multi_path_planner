#!/usr/bin/env python3
"""
RRT Realtime Node V8 - Intent-Aware
- Suscripción a /joy para calcular v_user (vector de intención)
- RRT sesgado: 40% de muestras en dirección del joystick
- Flecha cyan en RViz mostrando la intención actual
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PoseStamped, Point, Vector3
from sensor_msgs.msg import PointCloud2, Joy
from visualization_msgs.msg import Marker, MarkerArray

import numpy as np
import struct
from threading import Lock

from drone_rrt_controller.rrt_planner import RrtPlanner


class RRTRealtimeNode(Node):

    def __init__(self):
        super().__init__('rrt_realtime_node')

        # Parámetros RRT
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

        # Parámetros de intención
        self.declare_parameter('intention_bias', 0.40)   # fracción de muestras sesgadas
        self.declare_parameter('intention_horizon', 4.0) # metros hacia adelante para sesgo
        self.declare_parameter('intention_spread', 0.8)  # ruido gaussiano en el sesgo
        self.declare_parameter('joy_deadband', 0.05)     # ignorar movimientos muy pequeños del joystick

        # Parámetros Futaba T10J (ejes ajustables)
        # axes[1] = elevador (adelante/atrás), axes[0] = alerón (izquierda/derecha)
        # axes[2] = throttle (arriba/abajo)
        self.declare_parameter('joy_axis_forward', 1)
        self.declare_parameter('joy_axis_lateral', 0)
        self.declare_parameter('joy_axis_vertical', 2)
        self.declare_parameter('joy_invert_lateral', True)   # Futaba: derecha = valor negativo

        # Filtrado LIDAR
        self.declare_parameter('min_distance_xy', 0.8)
        self.declare_parameter('max_distance_xy', 12.0)
        self.declare_parameter('min_height_global', 0.3)
        self.declare_parameter('min_cluster_points', 8)
        self.declare_parameter('min_cluster_height', 0.2)
        self.declare_parameter('voxel_size', 0.3)

        self.max_tilt_rad = np.radians(1.0)

        # Leer parámetros
        self.goal_x   = self.get_parameter('goal_x').value
        self.goal_y   = self.get_parameter('goal_y').value
        self.goal_z   = self.get_parameter('goal_z').value
        self.rrt_rate_ms    = self.get_parameter('rrt_rate_ms').value
        self.safety_margin  = self.get_parameter('safety_margin').value
        self.max_iterations = self.get_parameter('max_iterations').value
        self.step_size      = self.get_parameter('step_size').value
        self.goal_bias      = self.get_parameter('goal_bias').value
        self.seeds_per_axis = self.get_parameter('seeds_per_axis').value
        self.waypoints_file = self.get_parameter('waypoints_file').value

        self.intention_bias    = self.get_parameter('intention_bias').value
        self.intention_horizon = self.get_parameter('intention_horizon').value
        self.intention_spread  = self.get_parameter('intention_spread').value
        self.joy_deadband      = self.get_parameter('joy_deadband').value

        self.joy_axis_fwd  = self.get_parameter('joy_axis_forward').value
        self.joy_axis_lat  = self.get_parameter('joy_axis_lateral').value
        self.joy_axis_vert = self.get_parameter('joy_axis_vertical').value
        self.joy_inv_lat   = self.get_parameter('joy_invert_lateral').value

        self.min_distance_xy    = self.get_parameter('min_distance_xy').value
        self.max_distance_xy    = self.get_parameter('max_distance_xy').value
        self.min_height_global  = self.get_parameter('min_height_global').value
        self.min_cluster_points = self.get_parameter('min_cluster_points').value
        self.min_cluster_height = self.get_parameter('min_cluster_height').value
        self.voxel_size         = self.get_parameter('voxel_size').value

        self.goal_point = np.array([self.goal_x, self.goal_y, self.goal_z])

        # Estado del dron
        self.current_position = None
        self.current_yaw   = 0.0
        self.current_pitch = 0.0
        self.current_roll  = 0.0
        self.obstacle_boxes = []
        self.data_lock = Lock()
        self.path_count = 0

        # Vector de intención en frame mundo (3D), None = sin entrada joystick
        self.v_user = None

        # QoS
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Suscriptores
        self.odom_sub  = self.create_subscription(
            Odometry,    '/simple_drone/odom',             self.odom_callback,  10)
        self.lidar_sub = self.create_subscription(
            PointCloud2, '/simple_drone/velodyne_points',  self.lidar_callback, sensor_qos)
        self.joy_sub   = self.create_subscription(
            Joy,         '/joy',                           self.joy_callback,   10)

        # Publicadores
        self.path_pub        = self.create_publisher(Path,        '/rrt/path',      10)
        self.markers_pub     = self.create_publisher(MarkerArray, '/rrt/markers',   10)
        self.goal_marker_pub = self.create_publisher(Marker,      '/rrt/goal',      10)
        self.obstacles_pub   = self.create_publisher(MarkerArray, '/rrt/obstacles', 10)
        self.intention_pub   = self.create_publisher(Marker,      '/rrt/intention', 10)  # flecha cyan

        # Timer principal
        self.rrt_timer = self.create_timer(self.rrt_rate_ms / 1000.0, self.rrt_timer_callback)

        self.get_logger().info('=' * 60)
        self.get_logger().info('🚁 RRT V8 - INTENT-AWARE (joystick → /joy)')
        self.get_logger().info(f'   intentionBias={self.intention_bias}  '
                               f'horizon={self.intention_horizon}m  '
                               f'spread={self.intention_spread}m')
        self.get_logger().info(f'📍 Goal: [{self.goal_x}, {self.goal_y}, {self.goal_z}]')
        self.get_logger().info('=' * 60)

        self.publish_goal_marker()

    # ─────────────────────────── CALLBACKS ───────────────────────────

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
        Convierte ejes del joystick en vector de intención en frame mundo.

        Ejes Futaba T10J (por defecto):
          axes[1] → adelante/atrás  (positivo = adelante)
          axes[0] → izquierda/derecha (positivo = izquierda en Futaba)
          axes[2] → throttle (vertical)

        El vector resultante se rota por el yaw actual del dron para
        transformarlo al frame mundo.
        """
        axes = msg.axes
        n = len(axes)

        raw_fwd  = axes[self.joy_axis_fwd]  if self.joy_axis_fwd  < n else 0.0
        raw_lat  = axes[self.joy_axis_lat]  if self.joy_axis_lat  < n else 0.0
        raw_vert = axes[self.joy_axis_vert] if self.joy_axis_vert < n else 0.0

        if self.joy_inv_lat:
            raw_lat = -raw_lat

        # Aplicar deadband
        if abs(raw_fwd)  < self.joy_deadband: raw_fwd  = 0.0
        if abs(raw_lat)  < self.joy_deadband: raw_lat  = 0.0
        if abs(raw_vert) < self.joy_deadband: raw_vert = 0.0

        # Si no hay movimiento apreciable, sin intención
        mag_horiz = np.sqrt(raw_fwd**2 + raw_lat**2)
        if mag_horiz < self.joy_deadband and abs(raw_vert) < self.joy_deadband:
            with self.data_lock:
                self.v_user = None
            return

        # Rotar componente horizontal por yaw del dron → frame mundo
        with self.data_lock:
            yaw = self.current_yaw

        cy, sy = np.cos(yaw), np.sin(yaw)
        wx =  raw_fwd * cy - raw_lat * sy
        wy =  raw_fwd * sy + raw_lat * cy
        wz =  raw_vert

        v = np.array([wx, wy, wz], dtype=float)
        norm = np.linalg.norm(v)
        if norm > 1e-6:
            v = v / norm  # unitario

        with self.data_lock:
            self.v_user = v

    def lidar_callback(self, msg):
        try:
            with self.data_lock:
                if self.current_position is None:
                    return
                drone_pos   = self.current_position.copy()
                drone_yaw   = self.current_yaw
                drone_pitch = self.current_pitch
                drone_roll  = self.current_roll

            if abs(drone_pitch) > self.max_tilt_rad or abs(drone_roll) > self.max_tilt_rad:
                return

            points_local = self.pointcloud2_to_xyz(msg)
            if points_local is None or len(points_local) < 10:
                return

            dist_xy = np.sqrt(points_local[:, 0]**2 + points_local[:, 1]**2)
            mask = (dist_xy > self.min_distance_xy) & (dist_xy < self.max_distance_xy)
            points_filtered = points_local[mask]

            if len(points_filtered) < 10:
                return

            cy, sy = np.cos(drone_yaw), np.sin(drone_yaw)
            points_global = np.zeros_like(points_filtered)
            points_global[:, 0] = points_filtered[:, 0]*cy - points_filtered[:, 1]*sy + drone_pos[0]
            points_global[:, 1] = points_filtered[:, 0]*sy + points_filtered[:, 1]*cy + drone_pos[1]
            points_global[:, 2] = points_filtered[:, 2] + drone_pos[2]

            mask_ground   = points_global[:, 2] > self.min_height_global
            points_final  = points_global[mask_ground]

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
            self.get_logger().warn(f'lidar_callback error: {e}')

    # ─────────────────────────── LIDAR ───────────────────────────────

    def pointcloud2_to_xyz(self, cloud_msg):
        points = []
        x_off = y_off = z_off = None
        for f in cloud_msg.fields:
            if   f.name == 'x': x_off = f.offset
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
            except Exception:
                continue

        return np.array(points) if points else None

    def detect_obstacles(self, points):
        voxel_idx = np.floor(points / self.voxel_size).astype(int)
        voxels = {}
        for i, v in enumerate(voxel_idx):
            key = tuple(v)
            if key not in voxels:
                voxels[key] = []
            voxels[key].append(points[i])

        clusters = []
        visited  = set()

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
            min_pt  = np.min(cluster, axis=0)
            max_pt  = np.max(cluster, axis=0)
            height  = max_pt[2] - min_pt[2]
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

    # ─────────────────────────── RRT ─────────────────────────────────

    def run_rrt(self, start, goal, obstacles, v_user):
        try:
            rrt = RrtPlanner(self.seeds_per_axis**3*3+2, self.seeds_per_axis, 'extVector')
            rrt.stepSize      = self.step_size
            rrt.goalBias      = self.goal_bias
            rrt.maxIterations = self.max_iterations

            # ── Intent-Aware params ──
            rrt.intentionBias    = self.intention_bias
            rrt.intentionHorizon = self.intention_horizon
            rrt.intentionSpread  = self.intention_spread
            rrt.v_user           = v_user  # None si joystick inactivo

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
                rrt.SetObstacle(np.zeros((4, 3, 1)))

            rrt.GenerateObstacles()
            rrt._isCollisionFree = lambda p1, p2, n=20: \
                self.collision_free(p1, p2, obstacles, n)

            if rrt.Run() and len(rrt.smoothedPath) > 0:
                return rrt.smoothedPath
            return rrt.path if rrt.path is not None and len(rrt.path) > 0 else None

        except Exception as e:
            self.get_logger().warn(f'run_rrt error: {e}')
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
                if b[0]<=p[0]<=b[3] and b[1]<=p[1]<=b[4] and b[2]<=p[2]<=b[5]:
                    return False
        return True

    # ─────────────────────────── TIMER ───────────────────────────────

    def rrt_timer_callback(self):
        with self.data_lock:
            pos    = self.current_position.copy() if self.current_position is not None else None
            obs    = self.obstacle_boxes.copy()
            v_user = self.v_user.copy() if self.v_user is not None else None

        if pos is None:
            return

        dist = np.linalg.norm(pos - self.goal_point)
        if dist < 0.5:
            return

        # Publicar flecha de intención (siempre, aunque sea vacía)
        self.publish_intention_marker(pos, v_user)

        path = self.run_rrt(pos, self.goal_point, obs, v_user)

        if path is not None:
            self.path_count += 1
            self.publish_path(path)
            self.publish_markers(path)

    # ─────────────────────────── PUBLISHERS ──────────────────────────

    def publish_path(self, path):
        msg = Path()
        msg.header.stamp    = self.get_clock().now().to_msg()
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

    def publish_markers(self, path):
        ma = MarkerArray()
        st = self.get_clock().now().to_msg()

        m = Marker()
        m.header.stamp    = st
        m.header.frame_id = 'world'
        m.ns, m.id   = 'path', 0
        m.type       = Marker.LINE_STRIP
        m.action     = Marker.ADD
        m.scale.x    = 0.15
        m.color.g    = 1.0
        m.color.a    = 1.0
        for p in path:
            pt = Point()
            pt.x, pt.y, pt.z = float(p[0]), float(p[1]), float(p[2])
            m.points.append(pt)
        ma.markers.append(m)
        self.markers_pub.publish(ma)

    def publish_intention_marker(self, drone_pos, v_user):
        """
        Publica una flecha cyan en la posición del dron indicando v_user.
        Si v_user es None (joystick inactivo), la flecha desaparece.
        """
        m = Marker()
        m.header.stamp    = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.ns     = 'intention'
        m.id     = 0
        m.type   = Marker.ARROW
        m.action = Marker.ADD if v_user is not None else Marker.DELETE

        if v_user is not None:
            scale = 2.0  # longitud de la flecha en metros
            tail = drone_pos
            tip  = drone_pos + v_user * scale

            pt_tail = Point(); pt_tail.x, pt_tail.y, pt_tail.z = float(tail[0]), float(tail[1]), float(tail[2])
            pt_tip  = Point(); pt_tip.x,  pt_tip.y,  pt_tip.z  = float(tip[0]),  float(tip[1]),  float(tip[2])
            m.points = [pt_tail, pt_tip]

            m.scale.x = 0.12   # diámetro del tallo
            m.scale.y = 0.22   # diámetro de la cabeza
            m.scale.z = 0.0

            # Cyan
            m.color.r = 0.0
            m.color.g = 1.0
            m.color.b = 1.0
            m.color.a = 1.0

        self.intention_pub.publish(m)

    def publish_obstacle_markers(self, boxes):
        ma = MarkerArray()
        st = self.get_clock().now().to_msg()

        dm = Marker()
        dm.header.stamp    = st
        dm.header.frame_id = 'world'
        dm.action = Marker.DELETEALL
        dm.ns     = 'obs'
        ma.markers.append(dm)

        for i, b in enumerate(boxes):
            m = Marker()
            m.header.stamp    = st
            m.header.frame_id = 'world'
            m.ns, m.id = 'obs', i + 1
            m.type   = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = (b[0]+b[3]) / 2
            m.pose.position.y = (b[1]+b[4]) / 2
            m.pose.position.z = (b[2]+b[5]) / 2
            m.pose.orientation.w = 1.0
            m.scale.x = b[3] - b[0]
            m.scale.y = b[4] - b[1]
            m.scale.z = b[5] - b[2]
            m.color.r = 1.0
            m.color.a = 0.5
            ma.markers.append(m)

        self.obstacles_pub.publish(ma)

    def publish_goal_marker(self):
        m = Marker()
        m.header.frame_id = 'world'
        m.ns, m.id = 'goal', 0
        m.type   = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = self.goal_x
        m.pose.position.y = self.goal_y
        m.pose.position.z = self.goal_z
        m.scale.x = m.scale.y = m.scale.z = 0.5
        m.color.r = 1.0
        m.color.a = 1.0
        self.create_timer(1.0, lambda: (
            m.__setattr__('header', type(m.header)()) or
            setattr(m.header, 'stamp', self.get_clock().now().to_msg()) or
            setattr(m.header, 'frame_id', 'world') or
            self.goal_marker_pub.publish(m)
        ))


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
