#!/usr/bin/env python3
"""
Nodo ROS2 para control de dron usando RRT
Suscribe a: /simple_drone/odom (nav_msgs/Odometry)
Publica a: /simple_drone/cmd_vel (geometry_msgs/Twist)
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
import numpy as np
import pickle
import os
from ament_index_python.packages import get_package_share_directory

# Importar módulos propios
from .rrt_planner import RrtPlanner
from .funciones_laser import noProfundidad, segmentadorPlanos, bordesPlanos
from .funciones_obstaculos import generadorObstaculos, bordesConSeguros
from .funciones_rrt import limRRT, velocityPath
from . import config


class RRTControllerNode(Node):
    """
    Nodo controlador que usa RRT para planificar trayectorias
    y controlar el dron
    """
    
    def __init__(self):
        super().__init__('rrt_controller')
        
        # Declarar parámetros
        self.declare_parameter('use_lidar', True)
        self.declare_parameter('lidar_topic', '/scan')
        self.declare_parameter('data_file', 'ventana1.pkl')
        self.declare_parameter('goal_x', 5.0)
        self.declare_parameter('goal_y', 2.5)
        self.declare_parameter('goal_z', 1.0)
        self.declare_parameter('control_frequency', 10.0)
        
        # Obtener parámetros
        self.use_lidar = self.get_parameter('use_lidar').value
        self.data_file = self.get_parameter('data_file').value
        self.goal_position = np.array([
            self.get_parameter('goal_x').value,
            self.get_parameter('goal_y').value,
            self.get_parameter('goal_z').value
        ])
        control_freq = self.get_parameter('control_frequency').value
        
        # Variables de estado
        self.current_pose = None
        self.current_velocity = None
        self.path_computed = False
        self.current_path = None
        self.current_path_index = 0
        self.obstacles_processed = False
        
        # Suscriptor a odometría del dron
        self.odom_sub = self.create_subscription(
            Odometry,
            '/simple_drone/odom',
            self.odom_callback,
            10
        )
        
        # Publicador de comandos de velocidad
        self.cmd_pub = self.create_publisher(
            Twist,
            '/simple_drone/cmd_vel',
            10
        )
        
        # Publicadores de visualización
        self.path_pub = self.create_publisher(Path, '/rrt_path', 10)
        self.obstacles_pub = self.create_publisher(MarkerArray, '/obstacles', 10)
        self.goal_pub = self.create_publisher(Marker, '/goal_marker', 10)
        
        # Timer para control
        self.control_timer = self.create_timer(
            1.0 / control_freq,
            self.control_loop
        )
        
        # Cargar datos de obstáculos
        self.load_obstacle_data()
        
        self.get_logger().info('✓ Nodo RRT Controller iniciado')
        self.get_logger().info(f'  - Objetivo: [{self.goal_position[0]:.2f}, {self.goal_position[1]:.2f}, {self.goal_position[2]:.2f}]')
        self.get_logger().info(f'  - Archivo de datos: {self.data_file}')
        
    def load_obstacle_data(self):
        """Carga datos de obstáculos desde archivo pickle"""
        try:
            # Buscar archivo en el directorio del paquete
            pkg_dir = os.path.dirname(__file__)
            file_path = os.path.join(pkg_dir, self.data_file)
            
            if not os.path.exists(file_path):
                self.get_logger().error(f'No se encuentra el archivo: {file_path}')
                return
            
            with open(file_path, 'rb') as f:
                data = pickle.load(f)
            
            if 'obstaculos_directos' in data:
                # Datos de cubo directo
                self.obstacles_seg = data['obstaculos_directos']
                self.get_logger().info('✓ Obstáculos cargados (cubo directo)')
            else:
                # Procesar datos LIDAR
                ptoXdep = data['ptoXdep']
                ptoYdep = data['ptoYdep']
                ptoZdep = data['ptoZdep']
                
                umbrals = config.get_umbrales_array()
                
                ptoXdep, ptoYdep, ptoZdep = noProfundidad(ptoXdep, ptoYdep, ptoZdep)
                segmentosIndx = segmentadorPlanos(ptoXdep, ptoYdep, ptoZdep, umbrals, 0)
                bordes, bordesIndx = bordesPlanos(ptoXdep, ptoYdep, ptoZdep, segmentosIndx, umbrals[2])
                bordesSeg = bordesConSeguros(bordes, margen_seguridad=config.MARGENES_SEGURIDAD['margen_general'])
                self.obstacles_seg = generadorObstaculos(bordesSeg)
                
                self.get_logger().info(f'✓ Obstáculos procesados desde LIDAR: {self.obstacles_seg.shape[2]} obstáculos')
            
            self.obstacles_processed = True
            self.publish_obstacles_markers()
            
        except Exception as e:
            self.get_logger().error(f'Error cargando datos: {str(e)}')
            import traceback
            self.get_logger().error(traceback.format_exc())
    
    def odom_callback(self, msg):
        """Callback para odometría del dron"""
        # Extraer posición
        self.current_pose = np.array([
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z
        ])
        
        # Extraer velocidad
        self.current_velocity = np.array([
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.linear.z
        ])
        
        # Si no hemos computado el camino y tenemos obstáculos, hacerlo ahora
        if not self.path_computed and self.obstacles_processed and self.current_pose is not None:
            self.compute_rrt_path()
    
    def compute_rrt_path(self):
        """Computa el camino usando RRT"""
        try:
            self.get_logger().info('🔄 Computando camino RRT...')
            
            # Configurar RRT
            rrt = RrtPlanner(
                config.RRT_CONFIG['treesMax'],
                config.RRT_CONFIG['seedsPerAxis'],
                'extVector'
            )
            rrt.stepSize = config.RRT_CONFIG['stepSize']
            rrt.goalBias = config.RRT_CONFIG['goalBias']
            rrt.maxIterations = config.RRT_CONFIG['maxIterations']
            
            # Establecer inicio y objetivo
            rrt.SetStartPoint(self.current_pose)
            rrt.SetGoal(self.goal_position)
            
            # Configurar límites del espacio de búsqueda
            rangeX = [self.current_pose[0] - 1, self.goal_position[0] + 1]
            rangeY = [min(self.current_pose[1], self.goal_position[1]) - 1, 
                     max(self.current_pose[1], self.goal_position[1]) + 1]
            rangeZ = [0, 3]
            
            rrt.SetLim(np.array([rangeX, rangeY, rangeZ]))
            
            # Configurar obstáculos
            rrt.SetObstacle(self.obstacles_seg)
            rrt.GenerateObstacles()
            
            # Ejecutar RRT
            success = rrt.Run()
            
            if success:
                self.current_path = rrt.smoothedPath
                self.current_path_index = 0
                self.path_computed = True
                
                self.get_logger().info(f'✅ Camino encontrado con {len(self.current_path)} puntos')
                
                # Publicar camino para visualización
                self.publish_path()
                self.publish_goal_marker()
                
            else:
                self.get_logger().warn('⚠ No se encontró camino válido')
                
        except Exception as e:
            self.get_logger().error(f'Error en RRT: {str(e)}')
            import traceback
            self.get_logger().error(traceback.format_exc())
    
    def control_loop(self):
        """Loop principal de control"""
        if not self.path_computed or self.current_path is None:
            return
        
        if self.current_pose is None:
            return
        
        # Verificar si llegamos al objetivo final
        dist_to_goal = np.linalg.norm(self.current_pose - self.goal_position)
        if dist_to_goal < 0.2:
            self.get_logger().info('✅ ¡Objetivo alcanzado!')
            self.stop_drone()
            return
        
        # Obtener siguiente waypoint
        if self.current_path_index >= len(self.current_path):
            self.get_logger().info('✅ Camino completado')
            self.stop_drone()
            return
        
        target_point = self.current_path[self.current_path_index]
        
        # Calcular distancia al waypoint actual
        dist_to_waypoint = np.linalg.norm(self.current_pose - target_point)
        
        # Si estamos cerca del waypoint, pasar al siguiente
        if dist_to_waypoint < 0.3:
            self.current_path_index += 1
            if self.current_path_index < len(self.current_path):
                self.get_logger().info(f'→ Waypoint {self.current_path_index}/{len(self.current_path)}')
            return
        
        # Calcular comando de velocidad
        cmd = self.compute_velocity_command(target_point)
        self.cmd_pub.publish(cmd)
    
    def compute_velocity_command(self, target_point):
        """Calcula comando de velocidad hacia el punto objetivo"""
        cmd = Twist()
        
        # Vector hacia el objetivo
        direction = target_point - self.current_pose
        distance = np.linalg.norm(direction)
        
        if distance > 0.01:
            direction = direction / distance
        
        # Velocidad proporcional a la distancia (con saturación)
        max_vel = 0.5  # m/s
        vel_gain = 0.8
        
        desired_vel = direction * vel_gain * min(distance, 1.0)
        desired_vel = np.clip(desired_vel, -max_vel, max_vel)
        
        cmd.linear.x = float(desired_vel[0])
        cmd.linear.y = float(desired_vel[1])
        cmd.linear.z = float(desired_vel[2])
        
        return cmd
    
    def stop_drone(self):
        """Detiene el dron"""
        cmd = Twist()
        self.cmd_pub.publish(cmd)
    
    def publish_path(self):
        """Publica el camino para visualización en RViz"""
        path_msg = Path()
        path_msg.header.frame_id = 'world'
        path_msg.header.stamp = self.get_clock().now().to_msg()
        
        for point in self.current_path:
            pose = PoseStamped()
            pose.header.frame_id = 'world'
            pose.pose.position.x = float(point[0])
            pose.pose.position.y = float(point[1])
            pose.pose.position.z = float(point[2])
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        
        self.path_pub.publish(path_msg)
    
    def publish_obstacles_markers(self):
        """Publica marcadores de obstáculos para RViz"""
        marker_array = MarkerArray()
        
        if self.obstacles_seg.ndim == 3:
            n_obstacles = self.obstacles_seg.shape[2]
        else:
            n_obstacles = 1
        
        for i in range(n_obstacles):
            marker = Marker()
            marker.header.frame_id = 'world'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'obstacles'
            marker.id = i
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            
            # Calcular centro y tamaño del obstáculo
            if self.obstacles_seg.ndim == 3:
                vertices = self.obstacles_seg[:, :, i]
            else:
                vertices = self.obstacles_seg
            
            center = np.mean(vertices, axis=0)
            size = np.max(vertices, axis=0) - np.min(vertices, axis=0)
            
            marker.pose.position.x = float(center[0])
            marker.pose.position.y = float(center[1])
            marker.pose.position.z = float(center[2])
            marker.pose.orientation.w = 1.0
            
            marker.scale.x = float(max(size[0], 0.1))
            marker.scale.y = float(max(size[1], 0.1))
            marker.scale.z = float(max(size[2], 0.1))
            
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 1.0
            marker.color.a = 0.5
            
            marker_array.markers.append(marker)
        
        self.obstacles_pub.publish(marker_array)
    
    def publish_goal_marker(self):
        """Publica marcador del objetivo"""
        marker = Marker()
        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'goal'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        
        marker.pose.position.x = float(self.goal_position[0])
        marker.pose.position.y = float(self.goal_position[1])
        marker.pose.position.z = float(self.goal_position[2])
        marker.pose.orientation.w = 1.0
        
        marker.scale.x = 0.3
        marker.scale.y = 0.3
        marker.scale.z = 0.3
        
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        
        self.goal_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = RRTControllerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
