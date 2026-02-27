from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='controlador_drone',
            executable='posicion_controller_node',
            name='posicion_controller',
            output='screen'
        )
    ])
