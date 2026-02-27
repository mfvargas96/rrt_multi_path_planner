import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # 1. Nodo del Driver del Joystick (joy)
    # Este es un paquete estándar de ROS 2, no necesita configuración especial
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[{
            'dev': '/dev/input/js0', # Verifica si es js0 o js1
            'deadzone': 0.05,
            'autorepeat_rate': 20.0,
        }]
    )

    # 2. Tu Nodo Simulador (Python Script dentro de rate_position)
    xbox_translator_node = Node(
        package='rate_position',      # <--- NOMBRE DE TU PAQUETE
        executable='generadorTopicoDesdeXbox.py', # Nombre del archivo Python
        name='xbox_falcon_simulator',
        output='screen',
        parameters=[{
            'workspace_limit': 0.05, 
            'deadzone': 0.005
        }]
    )

    return LaunchDescription([
        joy_node,
        xbox_translator_node
    ])