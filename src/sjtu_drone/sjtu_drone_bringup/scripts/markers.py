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
        
        # Inicializar parámetros por defecto del marcador
        self.current_position = Point(x=0.0, y=0.0, z=1.5)
        self.current_color = (1.0, 0.0, 0.0)  # Rojo por defecto
        self.current_scale = 0.5  # Escala por defecto

    def control_callback(self, msg):
        # Modificar posición, color y escala según el valor recibido
        if msg.data == 1:
            # Azul, posición (2,2,2), escala 0.2
            self.current_position = Point(x=2.0, y=2.0, z=2.0)
            self.current_color = (0.0, 0.0, 1.0)  # Azul
            self.current_scale = 0.2
        elif msg.data == 2:
            # Verde, posición (4,0,2), escala 0.6
            self.current_position = Point(x=4.0, y=0.0, z=2.0)
            self.current_color = (0.0, 1.0, 0.0)  # Verde
            self.current_scale = 0.3
        elif msg.data == 3:
            # Azul, posición (2,-2,2), escala 0.2
            self.current_position = Point(x=2.0, y=-2.0, z=2.0)
            self.current_color = (0.0, 0.0, 1.0)
            self.current_scale = 0.2
        elif msg.data == 4:
            # Verde, posición (4,0,2), escala 0.6
            self.current_position = Point(x=4.0, y=0.0, z=2.0)
            self.current_color = (0.0, 1.0, 0.0)
            self.current_scale = 0.3
        elif msg.data == 5:
            # Azul, posición (2,2,2), escala 0.6
            self.current_position = Point(x=2.0, y=2.0, z=2.0)
            self.current_color = (0.0, 0.0, 1.0)
            self.current_scale = 0.3
        elif msg.data == 6:
            # Verde, posición (4,0,2), escala 0.2
            self.current_position = Point(x=4.0, y=0.0, z=2.0)
            self.current_color = (0.0, 1.0, 0.0)
            self.current_scale = 0.2
        elif msg.data == 7:
            # Azul, posición (2,-2,2), escala 0.6
            self.current_position = Point(x=2.0, y=-2.0, z=2.0)
            self.current_color = (0.0, 0.0, 1.0)
            self.current_scale = 0.3
        elif msg.data == 8:
            # Verde, posición (4,0,2), escala 0.2
            self.current_position = Point(x=4.0, y=0.0, z=2.0)
            self.current_color = (0.0, 1.0, 0.0)
            self.current_scale = 0.2
        elif msg.data == 0:
            # Verde, posición (4,0,2), escala 0.2
            self.current_position = Point(x=0.0, y=0.0, z=3.0)
            self.current_color = (1.0, 0.0, 0.0)
            self.current_scale = 0.25
        
        # Publicar el marcador actualizado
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

        # Asignar la escala en los tres ejes
        marker.scale.x = self.current_scale
        marker.scale.y = self.current_scale
        marker.scale.z = self.current_scale

        # Asignar el color (alfa a 1.0 para total opacidad)
        marker.color.a = 1.0  
        marker.color.r = self.current_color[0]
        marker.color.g = self.current_color[1]
        marker.color.b = self.current_color[2]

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
