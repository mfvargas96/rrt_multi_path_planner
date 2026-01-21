from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """
    Launch file para nodo de prueba simple
    """
    
    test_node = Node(
        package='drone_rrt_controller',
        executable='test_controller',
        name='test_controller',
        output='screen'
    )
    
    return LaunchDescription([
        test_node,
    ])
