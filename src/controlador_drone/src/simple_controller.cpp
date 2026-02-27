#include "controlador_drone/simple_controller.hpp"
#include <cmath> // Necesario para atan2, sin, cos

using std::placeholders::_1;

namespace controlador_drone
{

SimpleController::SimpleController() 
: Node("simple_controller_node"), odom_received_(false)
{
    // --- 1. Parámetros Configurables ---
    this->declare_parameter("kp_xy", 1.0);
    this->declare_parameter("kp_z", 1.0);
    this->declare_parameter("kp_yaw", 1.0); // NUEVO: Ganancia para Yaw
    this->declare_parameter("max_vel_xy", 2.0);
    this->declare_parameter("max_vel_z", 1.0);
    this->declare_parameter("max_vel_yaw", 1.0); // NUEVO: Límite giro

    kp_xy_ = this->get_parameter("kp_xy").as_double();
    kp_z_  = this->get_parameter("kp_z").as_double();
    kp_yaw_ = this->get_parameter("kp_yaw").as_double(); // NUEVO

    max_vel_xy_ = this->get_parameter("max_vel_xy").as_double();
    max_vel_z_  = this->get_parameter("max_vel_z").as_double();
    max_vel_yaw_ = this->get_parameter("max_vel_yaw").as_double(); // NUEVO

    // --- 2. Estado Inicial (Default Goal) ---
    target_odom_.pose.pose.position.x = 0.0;
    target_odom_.pose.pose.position.y = 0.0;
    target_odom_.pose.pose.position.z = 1.0;
    // Por defecto orientación 0 (mirando al eje X)
    target_odom_.pose.pose.orientation.w = 1.0; 

    // --- 3. Suscripciones y Publicaciones ---
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/simple_drone/odom", qos, std::bind(&SimpleController::odom_callback, this, _1));

    sub_goal_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/rate_position", 10, std::bind(&SimpleController::goal_callback, this, _1));

    pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("/simple_drone/cmd_vel", 10);

    // --- 4. Timer de Control (20Hz) ---
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50), 
        std::bind(&SimpleController::control_loop, this));

    RCLCPP_INFO(this->get_logger(), "Controlador 4DOF Iniciado.");
}

void SimpleController::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    current_odom_ = *msg;
    odom_received_ = true;
}

void SimpleController::goal_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    target_odom_ = *msg;
    // Debug log para ver qué nos llega
    double target_yaw = get_yaw_from_quat(target_odom_.pose.pose.orientation);
    // RCLCPP_INFO(this->get_logger(), "Nuevo Objetivo -> X:%.2f Y:%.2f Z:%.2f Yaw:%.2f",
    //     target_odom_.pose.pose.position.x,
    //     target_odom_.pose.pose.position.y,
    //     target_odom_.pose.pose.position.z,
    //     target_yaw);
}

void SimpleController::control_loop()
{
    if (!odom_received_) {
        return;
    }

    // --- A. Obtener Yaw Actual y Deseado ---
    double current_yaw = get_yaw_from_quat(current_odom_.pose.pose.orientation);
    double target_yaw = get_yaw_from_quat(target_odom_.pose.pose.orientation);

    // --- B. Calcular Error de Posición Global ---
    double err_x = target_odom_.pose.pose.position.x - current_odom_.pose.pose.position.x;
    double err_y = target_odom_.pose.pose.position.y - current_odom_.pose.pose.position.y;
    double err_z = target_odom_.pose.pose.position.z - current_odom_.pose.pose.position.z;

    // --- C. Calcular Error de Orientación (¡CRÍTICO!) ---
    // No podemos hacer simplemente (target - current) por el salto de -PI a PI.
    // Usamos atan2 para encontrar el camino más corto.
    double err_yaw = target_yaw - current_yaw;
    // Normalización angular a [-PI, PI]
    err_yaw = atan2(sin(err_yaw), cos(err_yaw));

    // --- D. Transformar Error de Posición al Marco Local (Body Frame) ---
    // Usamos la matriz de rotación transpuesta (inversa)
    double body_err_x = cos(current_yaw) * err_x + sin(current_yaw) * err_y;
    double body_err_y = -sin(current_yaw) * err_x + cos(current_yaw) * err_y;

    // --- E. Ley de Control (P) ---
    geometry_msgs::msg::Twist cmd;
    
    // Control Lineal
    cmd.linear.x = body_err_x * kp_xy_;
    cmd.linear.y = body_err_y * kp_xy_;
    cmd.linear.z = err_z * kp_z_;

    // Control Angular (Corresponde a la fila 4 de tu matriz: 0 0 0 1)
    cmd.angular.z = err_yaw * kp_yaw_;

    // --- F. Saturación (Safety) ---
    cmd.linear.x = std::max(std::min(cmd.linear.x, max_vel_xy_), -max_vel_xy_);
    cmd.linear.y = std::max(std::min(cmd.linear.y, max_vel_xy_), -max_vel_xy_);
    cmd.linear.z = std::max(std::min(cmd.linear.z, max_vel_z_), -max_vel_z_);
    
    // Saturación Angular
    cmd.angular.z = std::max(std::min(cmd.angular.z, max_vel_yaw_), -max_vel_yaw_);

    // --- G. Publicar ---
    pub_cmd_vel_->publish(cmd);
}

double SimpleController::get_yaw_from_quat(const geometry_msgs::msg::Quaternion &quat)
{
    tf2::Quaternion q(quat.x, quat.y, quat.z, quat.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    return yaw;
}

} // namespace controlador_drone

int main(int argc, char **argv)
{
    // 1. Inicializar ROS 2
    rclcpp::init(argc, argv);

    // 2. Crear el nodo
    // Nota: Usamos el namespace 'controlador_drone' que definiste arriba
    auto node = std::make_shared<controlador_drone::SimpleController>();

    // 3. Girar (Spin) para procesar callbacks
    rclcpp::spin(node);

    // 4. Apagar limpiamente
    rclcpp::shutdown();
    return 0;
}