#!/usr/bin/env python3
"""
Launch file para control con joystick + RRT en tiempo real

Uso:
    ros2 launch drone_rrt_controller rrt_joystick.launch.py
    ros2 launch drone_rrt_controller rrt_joystick.launch.py goal_x:=10.0 goal_y:=5.0 goal_z:=2.0
    ros2 launch drone_rrt_controller rrt_joystick.launch.py rrt_rate_ms:=200

Parámetros:
    goal_x, goal_y, goal_z: Coordenadas del punto objetivo
    rrt_rate_ms: Frecuencia de ejecución del RRT (default 100ms)
    safety_margin: Margen de seguridad alrededor de obstáculos
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    
    # ============================================================
    # DECLARAR ARGUMENTOS
    # ============================================================
    
    # Goal position
    goal_x_arg = DeclareLaunchArgument(
        'goal_x',
        default_value='5.0',
        description='Coordenada X del punto objetivo'
    )
    
    goal_y_arg = DeclareLaunchArgument(
        'goal_y',
        default_value='0.0',
        description='Coordenada Y del punto objetivo'
    )
    
    goal_z_arg = DeclareLaunchArgument(
        'goal_z',
        default_value='1.5',
        description='Coordenada Z del punto objetivo'
    )
    
    # RRT parameters
    rrt_rate_arg = DeclareLaunchArgument(
        'rrt_rate_ms',
        default_value='100',
        description='Período de ejecución del RRT en milisegundos'
    )
    
    safety_margin_arg = DeclareLaunchArgument(
        'safety_margin',
        default_value='0.5',
        description='Margen de seguridad alrededor de obstáculos (metros)'
    )
    
    max_iterations_arg = DeclareLaunchArgument(
        'max_iterations',
        default_value='1000',
        description='Número máximo de iteraciones del RRT'
    )
    
    step_size_arg = DeclareLaunchArgument(
        'step_size',
        default_value='0.4',
        description='Tamaño del paso de expansión del RRT'
    )
    
    goal_bias_arg = DeclareLaunchArgument(
        'goal_bias',
        default_value='0.15',
        description='Probabilidad de sesgo hacia el objetivo'
    )
    
    seeds_per_axis_arg = DeclareLaunchArgument(
        'seeds_per_axis',
        default_value='5',
        description='Densidad de exploración del RRT'
    )
    
    waypoints_file_arg = DeclareLaunchArgument(
        'waypoints_file',
        default_value='/tmp/rrt_waypoints.txt',
        description='Archivo donde guardar los waypoints'
    )
    
    # Joy node parameters
    joy_dev_arg = DeclareLaunchArgument(
        'joy_dev',
        default_value='/dev/input/js0',
        description='Dispositivo del joystick'
    )
    
    # ============================================================
    # NODOS
    # ============================================================
    
    # Joy Node - Control con joystick
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[{
            'device_id': 0,
            'deadzone': 0.1,
            'autorepeat_rate': 20.0,
        }],
        output='screen'
    )
    
    # RRT Realtime Node
    rrt_node = Node(
        package='drone_rrt_controller',
        executable='rrt_realtime_node',
        name='rrt_realtime_node',
        parameters=[{
            'goal_x': LaunchConfiguration('goal_x'),
            'goal_y': LaunchConfiguration('goal_y'),
            'goal_z': LaunchConfiguration('goal_z'),
            'rrt_rate_ms': LaunchConfiguration('rrt_rate_ms'),
            'safety_margin': LaunchConfiguration('safety_margin'),
            'max_iterations': LaunchConfiguration('max_iterations'),
            'step_size': LaunchConfiguration('step_size'),
            'goal_bias': LaunchConfiguration('goal_bias'),
            'seeds_per_axis': LaunchConfiguration('seeds_per_axis'),
            'waypoints_file': LaunchConfiguration('waypoints_file'),
            'min_obstacle_points': 10,
            'segmentation_threshold': 0.3,
        }],
        output='screen'
    )
    
    # Log info
    log_info = LogInfo(
        msg=['Launching RRT Realtime + Joystick Control']
    )
    
    # ============================================================
    # RETURN LAUNCH DESCRIPTION
    # ============================================================
    
    return LaunchDescription([
        # Arguments
        goal_x_arg,
        goal_y_arg,
        goal_z_arg,
        rrt_rate_arg,
        safety_margin_arg,
        max_iterations_arg,
        step_size_arg,
        goal_bias_arg,
        seeds_per_axis_arg,
        waypoints_file_arg,
        joy_dev_arg,
        
        # Log
        log_info,
        
        # Nodes
        joy_node,
        rrt_node,
    ])
