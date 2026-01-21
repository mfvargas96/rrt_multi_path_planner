#!/usr/bin/env python3
"""
Nodo de prueba simple para verificar comunicación con el dron
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


class TestControllerNode(Node):
    """Nodo de prueba que imprime odometría y envía comandos simples"""
    
    def __init__(self):
        super().__init__('test_controller')
        
        # Suscriptor a odometría
        self.odom_sub = self.create_subscription(
            Odometry,
            '/simple_drone/odom',
            self.odom_callback,
            10
        )
        
        # Publicador de comandos
        self.cmd_pub = self.create_publisher(
            Twist,
            '/simple_drone/cmd_vel',
            10
        )
        
        # Timer para enviar comandos de prueba
        self.test_timer = self.create_timer(2.0, self.send_test_command)
        
        self.get_logger().info('✓ Nodo de prueba iniciado')
        self.get_logger().info('  Escuchando: /simple_drone/odom')
        self.get_logger().info('  Publicando: /simple_drone/cmd_vel')
    
    def odom_callback(self, msg):
        """Callback que imprime odometría"""
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        z = msg.pose.pose.position.z
        
        self.get_logger().info(f'Posición dron: X={x:.2f}, Y={y:.2f}, Z={z:.2f}')
    
    def send_test_command(self):
        """Envía comando de prueba"""
        cmd = Twist()
        cmd.linear.x = 0.1  # Pequeño movimiento adelante
        
        self.cmd_pub.publish(cmd)
        self.get_logger().info('→ Comando enviado: Vx=0.1')


def main(args=None):
    rclpy.init(args=args)
    node = TestControllerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
