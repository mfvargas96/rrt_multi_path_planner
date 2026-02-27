#ifndef PROCESADOR_PUNTOS_HPP_
#define PROCESADOR_PUNTOS_HPP_

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

// PCL y Conversiones
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl_ros/transforms.hpp>

// TF2
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace cloud_process
{

// Definimos la estructura de la Memoria Compartida aquí
// para que sea fácil de ver y modificar.
struct ShmHeader {
    uint64_t sequence_id; // ID incremental por frame
    uint64_t timestamp;   // Tiempo de ROS
    uint32_t point_count; // Cantidad de puntos válidos
    float data[];         // Array flexible (x, y, z, ...)
};

class ProcesadorPuntos : public rclcpp::Node
{
public:
    ProcesadorPuntos();
    ~ProcesadorPuntos(); // <--- AGREGADO: Destructor para limpiar SHM

private:
    void callback_nube(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

    // ROS 2 Comms
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_nube_cruda_;
    
    // TF2
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::string target_frame_;

    double min_height_; // Suelo
    double max_height_; // Techo

    // --- VARIABLES DE MEMORIA COMPARTIDA (SHM) ---
    void* shm_ptr_;       // Puntero al inicio de la memoria compartida
    int shm_fd_;          // File descriptor de la SHM
    size_t shm_size_;     // Tamaño total en bytes
    std::string shm_name_;// Nombre del archivo ("/drone_points_shm")
};

} // namespace cloud_process

#endif // PROCESADOR_PUNTOS_HPP_