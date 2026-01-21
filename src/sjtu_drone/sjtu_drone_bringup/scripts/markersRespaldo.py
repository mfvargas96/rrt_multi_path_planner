import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
from std_msgs.msg import Header, Int32
from geometry_msgs.msg import Pose, Point, Quaternion

class MarkerPublisher(Node):
    def __init__(self):
        super().__init__('marker_node')
        self.publisher = self.create_publisher(Marker, 'visualization_marker', 10)
        
        # Suscripción al tópico control_esfera
        self.subscription = self.create_subscription(
            Int32,
            'control_esfera',
            self.control_callback,
            10
        )
        
        # Inicializar la posición del marcador
        self.current_position = Point(x=0.0, y=0.0, z=1.5)

    def control_callback(self, msg):
        # Cambiar la posición del marcador según el valor recibido
        if msg.data == 1:
            self.current_position = Point(x=1.0, y=1.0, z=1.0)
        elif msg.data == 2:
            self.current_position = Point(x=2.0, y=2.0, z=2.0)
        elif msg.data == 3:
            self.current_position = Point(x=3.0, y=3.0, z=3.0)
        elif msg.data == 4:
            self.current_position = Point(x=3.0, y=3.0, z=3.0)
        elif msg.data == 5:
            self.current_position = Point(x=3.0, y=3.0, z=3.0)
        elif msg.data == 6:
            self.current_position = Point(x=3.0, y=3.0, z=3.0)
        elif msg.data == 7:
            self.current_position = Point(x=3.0, y=3.0, z=3.0)
        elif msg.data == 8:
            self.current_position = Point(x=3.0, y=3.0, z=3.0)
        
        # Publicar el marcador con la nueva posición
        self.publish_marker()

    def publish_marker(self):
        marker = Marker()
        marker.header = Header(frame_id='world')
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "mi_marcador"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        # Asignar la posición actual del marcador
        marker.pose = Pose(
            position=self.current_position,
            orientation=Quaternion(w=1.0)
        )

        marker.scale.x = 0.5
        marker.scale.y = 0.5
        marker.scale.z = 0.5

        marker.color.a = 0.3  # Opacidad
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0

        self.publisher.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = MarkerPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()