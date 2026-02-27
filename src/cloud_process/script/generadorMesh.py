#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, Vector3, TransformStamped
from std_msgs.msg import Header, ColorRGBA
from tf2_ros import StaticTransformBroadcaster
import sensor_msgs_py.point_cloud2 as pc2

import numpy as np
import open3d as o3d
import trimesh
import math

class HapticSimulationNode(Node):
    def __init__(self):
        super().__init__('haptic_simulation_node')

        # --- PARÁMETROS FÍSICOS (TUNING) ---
        self.d_gel = 0.15   # 15 cm de zona Gelatina
        self.d_jam = 0.05   # 5 cm de zona Mermelada
        
        self.k_gel = 50.0   # Rigidez suave
        self.b_gel = 5.0    # Viscosidad baja
        
        self.k_jam = 300.0  # Rigidez media
        self.b_jam = 50.0   # Viscosidad ALTA (pegajoso)
        
        self.k_stone = 3000.0 # Rigidez MUY alta (Piedra)

        # --- PUBLISHERS ---
        self.pub_cloud = self.create_publisher(PointCloud2, '/sim/lidar_points', 10)
        self.pub_mesh = self.create_publisher(Marker, '/sim/reconstructed_mesh', 10)
        self.pub_force = self.create_publisher(Marker, '/haptics/force_vector', 10)
        self.pub_falcon = self.create_publisher(Marker, '/haptics/falcon_probe', 10)

        # TF Broadcaster (Para calmar a RViz)
        self.tf_broadcaster = StaticTransformBroadcaster(self)
        self.publish_tf_map_world()

        # --- ESTADO INTERNO ---
        self.mesh_trimesh = None    # Objeto para cálculos físicos
        self.mesh_open3d = None     # Objeto para generación
        self.falcon_pos = np.array([2.0, 0.0, 0.0]) # Posición inicial del Falcon
        self.time_counter = 0.0

        # --- TIMERS ---
        # 1. Bucle Lento (Meshing): 2 Hz (En la vida real sería cuando llegue nueva nube)
        self.create_timer(0.5, self.loop_meshing)
        
        # 2. Bucle Rápido (Haptics): 50 Hz (Para visualización fluida aquí)
        # En tu robot real esto iría a 1000Hz en C++ o script optimizado
        self.create_timer(0.02, self.loop_haptics)

        self.get_logger().info("Haptic Simulation Node Started - Gelatin/Jam/Stone Model Ready")

    def publish_tf_map_world(self):
        """Publica TF estático para que RViz funcione 'out of the box'"""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "map"
        t.child_frame_id = "world"
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

    # =========================================================================
    # LÓGICA DE SIMULACIÓN Y MALLADO (Lento)
    # =========================================================================
    def loop_meshing(self):
        # 1. Generar Nube de Puntos (Simula LiDAR parcial)
        points = self.generate_partial_sphere_points()
        
        # Publicar Nube cruda
        header = Header(frame_id="world")
        header.stamp = self.get_clock().now().to_msg()
        self.pub_cloud.publish(pc2.create_cloud_xyz32(header, points))

        # 2. Reconstrucción Sólida (Convex Hull)
        self.reconstruct_solid_mesh(points)
        
        # 3. Publicar Mesh Visual
        if self.mesh_open3d is not None:
            self.publish_visual_mesh(header)

    def generate_partial_sphere_points(self):
        """Genera puntos de media esfera (simulando vista frontal)"""
        center = np.array([1.0, 0.0, 0.0]) # Objeto a 1 metro
        radius = 0.5
        points = []
        num_points = 1500
        
        for _ in range(num_points):
            # Solo generamos la cara frontal (aprox)
            theta = np.random.uniform(0, 2*np.pi)
            phi = np.random.uniform(0, np.pi/2.5) # No llega a la mitad para que sea "parcial"
            
            x = center[0] + radius * np.cos(phi) # Eje X apunta al robot
            y = center[1] + radius * np.sin(phi) * np.cos(theta)
            z = center[2] + radius * np.sin(phi) * np.sin(theta)
            
            # Ruido
            noise = np.random.normal(0, 0.01, 3)
            points.append([x+noise[0], y+noise[1], z+noise[2]])
            
        return np.array(points)

    def reconstruct_solid_mesh(self, points):
        """De Nube -> Open3D -> Trimesh (Física)"""
        if len(points) < 10: return

        # Open3D pipeline
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        pcd = pcd.voxel_down_sample(voxel_size=0.03) # Limpieza

        # Convex Hull para asegurar SÓLIDO CERRADO
        hull_mesh, _ = pcd.compute_convex_hull()
        hull_mesh.orient_triangles()
        self.mesh_open3d = hull_mesh # Guardar para visualización

        # Convertir a Trimesh para cálculos físicos rápidos
        # Trimesh es excelente detectando distancias con signo (dentro/fuera)
        v = np.asarray(hull_mesh.vertices)
        f = np.asarray(hull_mesh.triangles)
        self.mesh_trimesh = trimesh.Trimesh(vertices=v, faces=f)

    # =========================================================================
    # LÓGICA HÁPTICA (Rápido)
    # =========================================================================
    def loop_haptics(self):
        if self.mesh_trimesh is None: return

        # 1. Simular Movimiento del Falcon (Senoide entrando y saliendo)
        # Se mueve entre x=0.2 y x=1.2 (El objeto está en 1.0 con radio 0.5 -> superfice en 0.5)
        # La superficie del Convex Hull variará, pero el centro está en 1.0.
        self.time_counter += 0.02
        sim_x = 0.6 + 0.6 * math.sin(self.time_counter * 2.0) 
        self.falcon_pos = np.array([sim_x, 0.0, 0.0])

        # 2. Calcular Fuerza (El núcleo del problema)
        force_vector, color_status = self.calculate_impedance_force(self.falcon_pos)

        # 3. Visualizar
        self.publish_falcon_marker(self.falcon_pos, color_status)
        self.publish_force_vector(self.falcon_pos, force_vector)

    def calculate_impedance_force(self, position):
        """
        Calcula la fuerza basada en distancia a la malla.
        Retorna: (Vector Fuerza, Color para visualización)
        """
        # Trimesh Nearest Query
        # Encontramos el punto más cercano en la superficie
        closest_points, distances, triangle_id = self.mesh_trimesh.nearest.on_surface([position])
        
        closest_point = closest_points[0]
        dist = distances[0] # Distancia absoluta
        
        # Determinar si estamos DENTRO o FUERA
        # trimesh.proximity.signed_distance es costoso, usamos una heurística rápida:
        # Vector Normal desde superficie hacia Falcon
        normal_vec = position - closest_point
        dist_check = np.linalg.norm(normal_vec)
        
        if dist_check > 1e-6:
            normal_dir = normal_vec / dist_check
        else:
            normal_dir = np.array([1.0, 0.0, 0.0])

        # Verificamos si la normal del triángulo apunta hacia el Falcon o no
        # (Convex Hull siempre tiene normales hacia afuera)
        mesh_normal = self.mesh_trimesh.face_normals[triangle_id[0]]
        alignment = np.dot(normal_dir, mesh_normal)
        
        is_inside = alignment < 0 # Si el vector al falcon va opuesto a la normal de superficie

        # Corregir signo de distancia
        signed_dist = -dist if is_inside else dist

        # --- MÁQUINA DE ESTADOS HÁPTICA ---
        force = np.array([0.0, 0.0, 0.0])
        color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0) # Verde (Aire)

        # Velocidad simulada (para amortiguamiento)
        velocity = np.array([math.cos(self.time_counter * 2.0), 0.0, 0.0]) * 10.0 # Derivada aprox
        vel_projection = np.dot(velocity, -mesh_normal) # Vel hacia la pared

        if signed_dist > self.d_gel:
            # AIRE
            force = np.array([0., 0., 0.])
            color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0) # Verde

        elif self.d_jam < signed_dist <= self.d_gel:
            # GELATINA
            penetration = self.d_gel - signed_dist
            f_mag = (self.k_gel * penetration) - (self.b_gel * vel_projection)
            force = mesh_normal * max(0, f_mag)
            color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0) # Amarillo

        elif 0 < signed_dist <= self.d_jam:
            # MERMELADA
            # Pre-carga de gelatina
            f_base = self.k_gel * (self.d_gel - self.d_jam)
            penetration = self.d_jam - signed_dist
            f_mag = f_base + (self.k_jam * penetration) - (self.b_jam * vel_projection)
            force = mesh_normal * max(0, f_mag)
            color = ColorRGBA(r=1.0, g=0.5, b=0.0, a=1.0) # Naranja

        else: # signed_dist <= 0 (DENTRO)
            # PIEDRA
            f_base = (self.k_gel * (self.d_gel - self.d_jam)) + (self.k_jam * self.d_jam)
            penetration = abs(signed_dist)
            f_mag = f_base + (self.k_stone * penetration)
            force = mesh_normal * f_mag
            color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0) # Rojo Alerta

        return force, color

    # =========================================================================
    # UTILIDADES DE VISUALIZACIÓN
    # =========================================================================
    def publish_visual_mesh(self, header):
        marker = Marker()
        marker.header = header
        marker.ns = "mesh"
        marker.id = 0
        marker.type = Marker.TRIANGLE_LIST
        marker.action = Marker.ADD
        marker.scale = Vector3(x=1.0, y=1.0, z=1.0)
        marker.color = ColorRGBA(r=0.0, g=1.0, b=1.0, a=0.4) # Cian transparente

        v = np.asarray(self.mesh_open3d.vertices)
        t = np.asarray(self.mesh_open3d.triangles)
        # Flatten para Marker
        flat_v = v[t].reshape(-1, 3)
        marker.points = [Point(x=p[0], y=p[1], z=p[2]) for p in flat_v]
        
        self.pub_mesh.publish(marker)

    def publish_falcon_marker(self, pos, color):
        marker = Marker()
        marker.header.frame_id = "world"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "falcon"
        marker.id = 1
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.scale = Vector3(x=0.05, y=0.05, z=0.05) # 5cm probe
        marker.color = color
        marker.pose.position = Point(x=pos[0], y=pos[1], z=pos[2])
        self.pub_falcon.publish(marker)

    def publish_force_vector(self, pos, force):
        marker = Marker()
        marker.header.frame_id = "world"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "force"
        marker.id = 2
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        
        # Grosor de la flecha
        marker.scale = Vector3(x=0.02, y=0.04, z=0.0) 
        marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0) # Fuerza Roja

        start = Point(x=pos[0], y=pos[1], z=pos[2])
        
        # Escalamos visualmente la fuerza para que no sea gigante en pantalla
        # 1 Newton = 0.05 metros visuales
        viz_scale = 0.01 
        end = Point(x=pos[0] + force[0]*viz_scale, 
                    y=pos[1] + force[1]*viz_scale, 
                    z=pos[2] + force[2]*viz_scale)
        
        marker.points = [start, end]
        self.pub_force.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = HapticSimulationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()