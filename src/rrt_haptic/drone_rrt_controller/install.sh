#!/bin/bash

# Script de instalación rápida del paquete drone_rrt_controller

echo "========================================================================"
echo "  INSTALACIÓN DEL PAQUETE drone_rrt_controller"
echo "========================================================================"

# Colores para output
GREEN='\033[0;32m'
RED='\033[0;31m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Verificar que estamos en un workspace de ROS2
if [ ! -d "src" ]; then
    echo -e "${RED}✗ Error: Este script debe ejecutarse desde la raíz de un workspace ROS2${NC}"
    echo "  Ejemplo: ~/ros2_ws/"
    exit 1
fi

echo ""
echo "1. Verificando ROS2..."
if [ -z "$ROS_DISTRO" ]; then
    echo -e "${RED}✗ ROS2 no está configurado. Por favor ejecuta:${NC}"
    echo "  source /opt/ros/<distro>/setup.bash"
    exit 1
fi
echo -e "${GREEN}✓ ROS2 $ROS_DISTRO detectado${NC}"

echo ""
echo "2. Verificando dependencias de Python..."
python3 -c "import numpy" 2>/dev/null
if [ $? -ne 0 ]; then
    echo -e "${YELLOW}⚠ Instalando numpy...${NC}"
    pip3 install numpy
fi

python3 -c "import scipy" 2>/dev/null
if [ $? -ne 0 ]; then
    echo -e "${YELLOW}⚠ Instalando scipy...${NC}"
    pip3 install scipy
fi

echo -e "${GREEN}✓ Dependencias de Python OK${NC}"

echo ""
echo "3. Compilando paquete..."
colcon build --packages-select drone_rrt_controller

if [ $? -eq 0 ]; then
    echo -e "${GREEN}✓ Compilación exitosa${NC}"
else
    echo -e "${RED}✗ Error en la compilación${NC}"
    exit 1
fi

echo ""
echo "4. Sourcing workspace..."
source install/setup.bash

echo ""
echo "========================================================================"
echo -e "${GREEN}✓ INSTALACIÓN COMPLETADA${NC}"
echo "========================================================================"
echo ""
echo "Para usar el paquete:"
echo ""
echo "  1. Source el workspace en cada terminal:"
echo "     source ~/ros2_ws/install/setup.bash"
echo ""
echo "  2. Ejecutar nodo de prueba:"
echo "     ros2 launch drone_rrt_controller test_controller.launch.py"
echo ""
echo "  3. Ejecutar controlador RRT:"
echo "     ros2 launch drone_rrt_controller rrt_controller.launch.py"
echo ""
echo "========================================================================"
