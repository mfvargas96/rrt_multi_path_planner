#!/usr/bin/env python3
"""
Script para agregar un cubo como obstáculo en Gazebo
Puede ser usado standalone o como nodo ROS2
"""

import subprocess
import sys
import os
import argparse


def spawn_cube_gazebo(x=5.0, y=0.0, z=1.5, size=3.0, name="cube_obstacle"):
    """
    Spawn un cubo en Gazebo usando gz service
    
    Args:
        x, y, z: Posición del centro del cubo
        size: Tamaño del cubo (metros)
        name: Nombre del modelo
    """
    
    # SDF del cubo inline
    sdf_content = f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <pose>{x} {y} {z} 0 0 0</pose>
    <link name="link">
      <collision name="collision">
        <geometry>
          <box>
            <size>{size} {size} {size}</size>
          </box>
        </geometry>
      </collision>
      <visual name="visual">
        <geometry>
          <box>
            <size>{size} {size} {size}</size>
          </box>
        </geometry>
        <material>
          <ambient>0.0 0.8 0.8 1</ambient>
          <diffuse>0.0 0.9 0.9 1</diffuse>
          <specular>0.1 0.1 0.1 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>'''
    
    print("="*60)
    print("🧊 SPAWNING CUBE IN GAZEBO")
    print("="*60)
    print(f"📍 Posición: [{x}, {y}, {z}]")
    print(f"📏 Tamaño: {size}m x {size}m x {size}m")
    print(f"🏷️  Nombre: {name}")
    
    # Método 1: Usando ros2 service (Gazebo ROS)
    try:
        cmd = [
            'ros2', 'run', 'gazebo_ros', 'spawn_entity.py',
            '-entity', name,
            '-x', str(x),
            '-y', str(y), 
            '-z', str(z),
            '-stdin'
        ]
        
        process = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE
        )
        
        stdout, stderr = process.communicate(input=sdf_content.encode())
        
        if process.returncode == 0:
            print("✅ ¡Cubo agregado exitosamente!")
            return True
        else:
            print(f"⚠️  Método 1 falló: {stderr.decode()}")
    except Exception as e:
        print(f"⚠️  Método 1 no disponible: {e}")
    
    # Método 2: Guardando SDF y usando spawn_entity directamente
    try:
        sdf_file = '/tmp/cube_obstacle.sdf'
        with open(sdf_file, 'w') as f:
            f.write(sdf_content)
        
        cmd = [
            'ros2', 'run', 'gazebo_ros', 'spawn_entity.py',
            '-entity', name,
            '-file', sdf_file
        ]
        
        result = subprocess.run(cmd, capture_output=True, text=True)
        
        if result.returncode == 0:
            print("✅ ¡Cubo agregado exitosamente! (Método 2)")
            return True
        else:
            print(f"⚠️  Método 2 falló: {result.stderr}")
    except Exception as e:
        print(f"⚠️  Método 2 falló: {e}")
    
    # Método 3: Instrucciones manuales
    print("\n" + "="*60)
    print("📋 INSTRUCCIONES MANUALES")
    print("="*60)
    print("\nSi los métodos automáticos fallaron, puedes agregar el cubo manualmente:")
    print("\n1. Abre Gazebo")
    print("2. En el panel izquierdo, haz clic en 'Insert'")
    print("3. Busca 'Box' y arrástralo a la escena")
    print(f"4. Posiciona el cubo en: X={x}, Y={y}, Z={z}")
    print(f"5. Escala el cubo a: {size}m x {size}m x {size}m")
    print("\nO usa este comando en una terminal:")
    print(f"\nros2 run gazebo_ros spawn_entity.py -entity {name} -file /tmp/cube_obstacle.sdf")
    
    # Guardar el SDF para uso manual
    print(f"\nSDF guardado en: /tmp/cube_obstacle.sdf")
    
    return False


def main():
    parser = argparse.ArgumentParser(description='Spawn cube obstacle in Gazebo')
    parser.add_argument('--x', type=float, default=5.0, help='X position')
    parser.add_argument('--y', type=float, default=0.0, help='Y position')
    parser.add_argument('--z', type=float, default=1.5, help='Z position')
    parser.add_argument('--size', type=float, default=3.0, help='Cube size (meters)')
    parser.add_argument('--name', type=str, default='cube_obstacle', help='Model name')
    
    args = parser.parse_args()
    
    success = spawn_cube_gazebo(
        x=args.x,
        y=args.y,
        z=args.z,
        size=args.size,
        name=args.name
    )
    
    sys.exit(0 if success else 1)


if __name__ == '__main__':
    main()
