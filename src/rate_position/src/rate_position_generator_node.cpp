#include "rate_position/rate_position_generator.hpp" // El header de nuestra clase
#include "rclcpp/rclcpp.hpp"

/**
 * @brief Función main() para lanzar el nodo RatePositionGenerator
 * como un ejecutable independiente.
 */
int main(int argc, char ** argv)
{
  // 1. Inicializar ROS 2
  rclcpp::init(argc, argv);

  // 2. Crear una instancia de nuestro nodo
  auto node = std::make_shared<rate_position::RatePositionGenerator>(
    rclcpp::NodeOptions()
  );

  // 3. Poner el nodo a "girar" (spin), esperando callbacks
  rclcpp::spin(node);

  // 4. Apagar al finalizar
  rclcpp::shutdown();
  return 0;
}