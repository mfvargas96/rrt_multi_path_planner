import os
from gettext import find
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    
    # 1. Rutas a los paquetes (Buenas prácticas: no hardcodear rutas)
    pkg_velodyne = FindPackageShare('sjtu_drone_bringup')
    pkg_controlador = FindPackageShare('controlador_drone')
    pkg_rate_pos = FindPackageShare('rate_position')

    # 2. Inclusión de Launch Files externos
    launch_velodyne = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([pkg_velodyne, '/launch', '/launchVelodyne.launch.py'])
    )

    launch_controlador = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([pkg_controlador, '/launch', '/launch_controlador.launch.py'])
    )

    launch_rate_pos = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([pkg_rate_pos, '/launch', '/launchRatePos.launch.py'])
    )

    # 3. Comando de Takeoff (ros2 topic pub)
    # Usamos un TimerAction para asegurar que el simulador y controladores estén listos antes de despegar
    takeoff_cmd = TimerAction(
        period=5.0,  # Esperamos 5 segundos
        actions=[
            ExecuteProcess(
                cmd=['ros2', 'topic', 'pub', '--once', '/simple_drone/takeoff', 'std_msgs/msg/Empty', '{}'],
                output='screen'
            )
        ]
    )

    # Creamos la descripción del lanzamiento
    return LaunchDescription([
        launch_velodyne,
        launch_controlador,
        launch_rate_pos,
        takeoff_cmd
    ])