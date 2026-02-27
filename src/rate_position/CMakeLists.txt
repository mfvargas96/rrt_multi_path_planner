# ESTA ES LA ULTIMA VERSION CORREGIDA FUNCIONAL


cmake_minimum_required(VERSION 3.8)
project(rate_position)

# --- 1. Encontrar Dependencias (Nuestros "includes") ---
# Encontrar paquetes de ROS 2
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED) # Porque usamos el registro de componentes
find_package(nav_msgs REQUIRED)         # Para Odometry
find_package(geometry_msgs REQUIRED)    # Para PoseStamped
find_package(std_msgs REQUIRED)         # Para Bool
find_package(sensor_msgs REQUIRED)      # Para JointState
find_package(tf2_geometry_msgs REQUIRED) # Para la conversión de Quaternions

# Encontrar Eigen3 (biblioteca del sistema para matemáticas)
find_package(Eigen3 REQUIRED)

# --- 2. Definir la "Librería" (Nuestra clase .cpp/.hpp) ---
# Esto compila nuestra clase RatePositionGenerator en un archivo .so
# para que pueda ser usada por otros ejecutables.
add_library(${PROJECT_NAME}_lib
  src/rate_position_generator.cpp
)

# Especificar dónde encontrar los headers para esta librería
target_include_directories(${PROJECT_NAME}_lib
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${Eigen3_INCLUDE_DIRS} # ¡Importante! Añadir los headers de Eigen
)

# Definir las dependencias de nuestra librería
ament_target_dependencies(${PROJECT_NAME}_lib
  PUBLIC
    "rclcpp"
    "rclcpp_components"
    "nav_msgs"
    "geometry_msgs"
    "std_msgs"
    "sensor_msgs"
    "tf2_geometry_msgs"
    "Eigen3"
)

# --- 3. Definir el "Ejecutable" (El 'main' que lanza el nodo) ---
# (Te pasaré este archivo .cpp a continuación)
add_executable(${PROJECT_NAME}_node
  src/rate_position_generator_node.cpp
)

# Linkear el ejecutable contra la librería que acabamos de crear
target_link_libraries(${PROJECT_NAME}_node
  ${PROJECT_NAME}_lib
)

# Definir las dependencias del ejecutable
ament_target_dependencies(${PROJECT_NAME}_node
  "rclcpp"
)

# --- 4. Reglas de Instalación (Qué copiar y dónde) ---
# Instalar los headers públicos
install(
  DIRECTORY include/
  DESTINATION include
)

# Instalar los ejecutables
install(TARGETS
  ${PROJECT_NAME}_lib
  ${PROJECT_NAME}_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# --- 5. Pruebas (Opcional pero recomendado) ---
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()


# Instalar el directorio de launch
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Instalar el directorio de config (YAML)
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# Instalar el script de Python para que sea ejecutable
install(PROGRAMS
  scripts/generadorTopicoDesdeXbox.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()