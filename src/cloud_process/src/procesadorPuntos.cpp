#include "cloud_process/procesadorPuntos.hpp"

// Librerías de sistema para Shared Memory (Linux)
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <cstring>

// Definimos el límite de puntos a enviar por frame a Python
// 10,000 puntos es suficiente para una representación visual fluida y ligera.
// (Un Velodyne VLP-16 genera ~30k, pero muchos se filtran o sobran)
const size_t MAX_POINTS = 10000; 

using std::placeholders::_1;

namespace cloud_process
{

ProcesadorPuntos::ProcesadorPuntos() : Node("procesador_puntos_node")
{
    // --- 1. CONFIGURACIÓN ---
    this->declare_parameter("target_frame", "simple_drone/odom");
    target_frame_ = this->get_parameter("target_frame").as_string();

    if (!target_frame_.empty() && target_frame_[0] == '/') {
    target_frame_.erase(0, 1);
}

    this->declare_parameter("source_topic", "/simple_drone/velodyne_points");
    std::string source_topic = this->get_parameter("source_topic").as_string();

    // Todo lo que esté debajo de 0.3m se considera suelo/ruido
    this->declare_parameter("min_height", 0.2);
    min_height_ = this->get_parameter("min_height").as_double();

    // (Opcional) Techo: ignorar lo que esté muy alto (ej. > 3.0m)
    this->declare_parameter("max_height", 4.0);
    max_height_ = this->get_parameter("max_height").as_double();

    // Configuración de la Memoria Compartida
    shm_name_ = "/drone_points_shm";
    // Tamaño = Header + (N puntos * 3 coordenadas * 4 bytes por float)
    shm_size_ = sizeof(ShmHeader) + (MAX_POINTS * 3 * sizeof(float));

    // --- 2. INICIALIZAR TF2 ---
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // --- 3. INICIALIZAR SHARED MEMORY ---
    // shm_open: Crea un archivo en la RAM (/dev/shm)
    shm_fd_ = shm_open(shm_name_.c_str(), O_CREAT | O_RDWR, 0666);
    if (shm_fd_ == -1) {
        RCLCPP_ERROR(this->get_logger(), "FATAL: No se pudo crear la Shared Memory.");
        return; // En producción, deberíamos lanzar excepción o cerrar
    }

    // ftruncate: Asigna el tamaño en bytes
    if (ftruncate(shm_fd_, shm_size_) == -1) {
        RCLCPP_ERROR(this->get_logger(), "FATAL: No se pudo dimensionar la SHM.");
        return;
    }

    // mmap: Mapea ese archivo a un puntero en nuestro proceso
    shm_ptr_ = mmap(0, shm_size_, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd_, 0);
    if (shm_ptr_ == MAP_FAILED) {
        RCLCPP_ERROR(this->get_logger(), "FATAL: Falló el mapeo de memoria (mmap).");
        return;
    }

    // Inicializamos el Header
    ShmHeader* header = static_cast<ShmHeader*>(shm_ptr_);
    header->sequence_id = 0;
    header->point_count = 0;
    header->timestamp = 0;

    RCLCPP_INFO(this->get_logger(), "✅ SHM '%s' creada. Tamaño: %lu bytes", shm_name_.c_str(), shm_size_);

    // --- 4. SUSCRIPCIÓN ---
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    sub_nube_cruda_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        source_topic, qos, 
        std::bind(&ProcesadorPuntos::callback_nube, this, _1));

    RCLCPP_INFO(this->get_logger(), "Escuchando: %s -> Transformando a: %s", source_topic.c_str(), target_frame_.c_str());
}

ProcesadorPuntos::~ProcesadorPuntos()
{
    // Limpieza al cerrar el nodo
    if (shm_ptr_ != MAP_FAILED) {
        munmap(shm_ptr_, shm_size_);
    }
    if (shm_fd_ != -1) {
        close(shm_fd_);
    }
    // shm_unlink elimina el archivo de /dev/shm. 
    // Si Python sigue corriendo, perderá el acceso en el siguiente reinicio.
    shm_unlink(shm_name_.c_str());
    RCLCPP_INFO(this->get_logger(), "SHM liberada y cerrada.");
}

void ProcesadorPuntos::callback_nube(const sensor_msgs::msg::PointCloud2::SharedPtr msg_entrada)
{
    // Si la nube está vacía, no hacemos nada
    if (msg_entrada->data.empty()) return;

    if (!msg_entrada->header.frame_id.empty() && msg_entrada->header.frame_id[0] == '/') {
        const_cast<std::string&>(msg_entrada->header.frame_id).erase(0, 1);
    }

    sensor_msgs::msg::PointCloud2 nube_transformada;

    // --- PASO A: Transformación con TF2 ---
    try {
        // Esta función bloquea y busca la transformación más reciente disponible
        // Usamos un timeout pequeño (0.1s) por seguridad
        pcl_ros::transformPointCloud(target_frame_, *msg_entrada, nube_transformada, *tf_buffer_);
    } 
    catch (tf2::TransformException &ex) {
        // Es normal que falle los primeros segundos mientras se llena el buffer de TF
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
            "Esperando TF (%s -> %s): %s", 
            msg_entrada->header.frame_id.c_str(), target_frame_.c_str(), ex.what());
        return;
    }

    // --- PASO B: Conversión a PCL ---
    pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
    pcl::fromROSMsg(nube_transformada, pcl_cloud);

    ShmHeader* header = static_cast<ShmHeader*>(shm_ptr_);

    // Contador de cuántos puntos VÁLIDOS hemos escrito realmente
    uint32_t valid_points = 0;
    
    // Iteramos sobre TODOS los puntos de la nube transformada
    for (const auto& pt : pcl_cloud.points) {
        
        // 1. CHEQUEO DE SEGURIDAD: ¿Ya llenamos la memoria?
        if (valid_points >= MAX_POINTS) break;

        // 2. FILTRO DE ALTURA (El "Floor Removal" Eficiente)
        // Si el punto está muy bajo (suelo) o muy alto (techo/ruido), lo saltamos.
        // 'continue' fuerza a ir al siguiente punto sin copiar nada.
        if (pt.z < min_height_ || pt.z > max_height_) {
            continue; 
        }

        // 3. COPIA A MEMORIA COMPARTIDA
        // Solo llegamos aquí si el punto es un obstáculo real
        size_t idx = valid_points * 3;
        
        header->data[idx + 0] = pt.x;
        header->data[idx + 1] = pt.y;
        header->data[idx + 2] = pt.z;

        // Solo incrementamos el contador si escribimos un punto
        valid_points++;
    }

    // Actualizamos el header con la cantidad REAL de puntos filtrados
    header->point_count = valid_points;
    header->timestamp = this->now().nanoseconds();
    header->sequence_id++;

    // (Opcional) Debug
    // RCLCPP_INFO(this->get_logger(), "Enviados %d puntos a SHM", puntos_a_escribir);
}

} // namespace cloud_process

// Entry point
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<cloud_process::ProcesadorPuntos>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}