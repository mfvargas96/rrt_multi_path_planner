from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """
    Launch file para el controlador RRT del dron
    """
    
    # Argumentos de lanzamiento
    goal_x_arg = DeclareLaunchArgument(
        'goal_x',
        default_value='5.0',
        description='Coordenada X del objetivo'
    )
    
    goal_y_arg = DeclareLaunchArgument(
        'goal_y',
        default_value='2.5',
        description='Coordenada Y del objetivo'
    )
    
    goal_z_arg = DeclareLaunchArgument(
        'goal_z',
        default_value='1.0',
        description='Coordenada Z del objetivo'
    )
    
    data_file_arg = DeclareLaunchArgument(
        'data_file',
        default_value='ventana1.pkl',
        description='Archivo de datos de obstáculos'
    )
    
    # Nodo del controlador
    rrt_controller_node = Node(
        package='drone_rrt_controller',
        executable='rrt_controller',
        name='rrt_controller',
        output='screen',
        parameters=[{
            'goal_x': LaunchConfiguration('goal_x'),
            'goal_y': LaunchConfiguration('goal_y'),
            'goal_z': LaunchConfiguration('goal_z'),
            'data_file': LaunchConfiguration('data_file'),
            'control_frequency': 10.0,
        }]
    )
    
    return LaunchDescription([
        goal_x_arg,
        goal_y_arg,
        goal_z_arg,
        data_file_arg,
        rrt_controller_node,
    ])
