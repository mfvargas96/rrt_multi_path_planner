cmake_minimum_required(VERSION 3.8)
project(cloud_process)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- 1. BUSCAR DEPENDENCIAS ROS 2 ---
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# --- 2. BUSCAR PCL (Librería de Sistema) ---
# OJO: PCL no es un paquete Ament, se busca como librería estándar de C++
find_package(PCL REQUIRED COMPONENTS common io filters segmentation extract_clusters)

# --- 3. CONFIGURAR DIRECTORIOS E INCLUDES ---
# Incluir cabeceras de nuestro paquete Y las de PCL
include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)
# Añadir definiciones de preprocesador de PCL
add_definitions(${PCL_DEFINITIONS})
# Directorios de librerías PCL
link_directories(${PCL_LIBRARY_DIRS})


# --- 4. CREAR EL EJECUTABLE ---
add_executable(procesador_puntos_node src/procesadorPuntos.cpp)

target_include_directories(procesador_puntos_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# --- 5. ENLAZAR LIBRERÍAS ---

# A) Librerías ROS 2 (Ament)
ament_target_dependencies(procesador_puntos_node
  rclcpp
  sensor_msgs
  geometry_msgs
  pcl_conversions
  pcl_ros
  tf2
  tf2_ros
)

# B) Librerías PCL (Sistema) y Shared Memory
# Nota: "rt" es necesario en algunos Linux antiguos para shm, en modernos suele ir implícito
target_link_libraries(procesador_puntos_node 
  ${PCL_LIBRARIES}
)

# --- 6. INSTALACIÓN ---
install(TARGETS procesador_puntos_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

ament_package()