#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool # <--- Nuevo mensaje para el botón
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

class XboxAbsoluteNode(Node):
    def __init__(self):
        super().__init__('xbox_absolute_node')

        # --- PARÁMETROS ---
        # workspace_limit: Define qué tan lejos llega la posición cuando el stick está al tope.
        # 0.1 significa que stick a fondo = 10cm (0.1m). Ajusta esto a tu gusto.
        self.declare_parameter('workspace_limit', 0.1) 
        self.declare_parameter('frame_id', 'world') 
        self.declare_parameter('deadzone', 0.1) 

        self.workspace_limit = self.get_parameter('workspace_limit').value
        self.frame_id = self.get_parameter('frame_id').value
        self.deadzone = self.get_parameter('deadzone').value

        # --- QoS ---
        self.qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # --- SUSCRIPTOR JOY ---
        self.sub_joy = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10
        )

        # --- PUBLICADORES ---
        # 1. Posición del End Effector
        self.pub_pose = self.create_publisher(
            PoseStamped,
            '/fd/ee_pose', 
            self.qos
        )
        
        # 2. Estado del Botón (Mode Switch)
        self.pub_mode = self.create_publisher(
            Bool,
            '/fd/button_state',
            self.qos
        )

        # Timer a 50Hz
        self.timer = self.create_timer(0.02, self.control_loop)

        # Estado interno
        self.joy_axes = [0.0] * 6
        self.joy_buttons = [0] * 12 # Array seguro por si faltan botones
        self.joy_active = False

        self.get_logger().info("Xbox Absolute Node: Listo. Sticks -> Posición Absoluta.")

    def joy_callback(self, msg):
        self.joy_active = True
        self.joy_axes = msg.axes
        self.joy_buttons = msg.buttons

    def apply_deadzone(self, value):
        if abs(value) < self.deadzone:
            return 0.0
        return value

    def control_loop(self):
        if not self.joy_active:
            return

        # --- 1. LECTURA DE EJES (MAPEO ABSOLUTO) ---
        # Ejes Xbox: 
        # Axis 1 (Left Vert) -> X (Adelante/Atrás)
        # Axis 0 (Left Horz) -> Y (Izquierda/Derecha)
        # Axis 4 (Right Vert) -> Z (Arriba/Abajo)
        
        raw_x = self.apply_deadzone(self.joy_axes[4])
        raw_y = self.apply_deadzone(self.joy_axes[3])
        raw_z = self.apply_deadzone(self.joy_axes[1])

        # Asignación directa: Valor (-1 a 1) * Límite (metros)
        pos_x = raw_x * self.workspace_limit
        pos_y = raw_y * self.workspace_limit
        pos_z = raw_z * self.workspace_limit 
        # Nota: Si quieres que Z empiece en el centro pero desplazado hacia arriba, suma un offset aquí.
        # Ej: pos_z = (raw_z * self.workspace_limit) + 0.5 

        # --- 2. PUBLICAR POSE ---
        msg_pose = PoseStamped()
        msg_pose.header.stamp = self.get_clock().now().to_msg()
        msg_pose.header.frame_id = self.frame_id

        msg_pose.pose.position.x = pos_x
        msg_pose.pose.position.y = pos_y
        msg_pose.pose.position.z = pos_z
        
        # Orientación identidad (sin rotación)
        msg_pose.pose.orientation.w = 1.0

        self.pub_pose.publish(msg_pose)

        # --- 3. PUBLICAR BOTÓN (MODE SWITCH) ---
        # Leemos el botón A (índice 0 en Xbox)
        # Verificamos que el array de botones tenga datos para evitar crash al inicio
        is_pressed = False
        if len(self.joy_buttons) > 0:
            is_pressed = bool(self.joy_buttons[4]) or bool(self.joy_buttons[5])

        msg_bool = Bool()
        msg_bool.data = is_pressed
        self.pub_mode.publish(msg_bool)

def main(args=None):
    rclpy.init(args=args)
    node = XboxAbsoluteNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()