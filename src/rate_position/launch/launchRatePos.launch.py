import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # --- 1. Definir Rutas ---
    pkg_share = get_package_share_directory('rate_position')
    
    # Asegúrate de que guardaste el YAML anterior con este nombre en la carpeta config/
    params_file = os.path.join(pkg_share, 'config', 'rate_position_conf.yaml')

    # --- 2. Nodo del Driver de Joystick (joy_node) ---
    # Este nodo lee el hardware USB (Xbox Elite 2) y publica en /joy
    # joy_node = Node(
    #     package='joy',
    #     executable='joy_node',
    #     name='joy_node',
    #     output='screen',
    #     parameters=[{
    #         'dev': '/dev/input/js0',    # Por defecto suele ser js0
    #         'deadzone': 0.05,           # 5% de zona muerta para evitar drift
    #         'autorepeat_rate': 20.0,    # Publicar a 20Hz aunque no muevas nada (seguridad)
    #     }]
    # )

    # --- 3. Tu Nodo Generador (rate_position_generator) ---
    rate_position_node = Node(
        package='rate_position',
        executable='rate_position_node', # Debe coincidir con tu CMakeLists.txt
        name='rate_position_generator',
        parameters=[params_file],
        output='screen'
    )

    # --- 4. Retornar la Descripción ---
    return LaunchDescription([
        # joy_node,
        rate_position_node
    ])