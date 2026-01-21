#include "controlador_drone/simple_controller.hpp"

using std::placeholders::_1;

namespace controlador_drone
{

SimpleController::SimpleController() 
: Node("simple_controller_node"), odom_received_(false)
{
    // --- 1. Parámetros Configurables ---
    this->declare_parameter("kp_xy", 1.0);
    this->declare_parameter("kp_z", 1.0);
    this->declare_parameter("max_vel_xy", 2.0);
    this->declare_parameter("max_vel_z", 1.0);

    kp_xy_ = this->get_parameter("kp_xy").as_double();
    kp_z_  = this->get_parameter("kp_z").as_double();
    max_vel_xy_ = this->get_parameter("max_vel_xy").as_double();
    max_vel_z_  = this->get_parameter("max_vel_z").as_double();

    // --- 2. Estado Inicial (Default Goal) ---
    // Si nadie publica en /goal_pose, el robot irá aquí:
    target_odom_.pose.pose.position.x = 0.0;
    target_odom_.pose.pose.position.y = 0.0;
    target_odom_.pose.pose.position.z = 1.0;

    // --- 3. Suscripciones y Publicaciones ---
    // QoS Best Effort para compatibilidad con Gazebo
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/simple_drone/odom", qos, std::bind(&SimpleController::odom_callback, this, _1));

    // Escuchamos nuevos objetivos
    sub_goal_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "goal_pose", 10, std::bind(&SimpleController::goal_callback, this, _1));

    pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("/simple_drone/cmd_vel", 10);

    // --- 4. Timer de Control (20Hz) ---
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50), 
        std::bind(&SimpleController::control_loop, this));

    RCLCPP_INFO(this->get_logger(), "Controlador Iniciado. Objetivo Default: [0.0, 0.0, 1.0]");
}

void SimpleController::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    current_odom_ = *msg;
    odom_received_ = true;
}

void SimpleController::goal_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    target_odom_ = *msg;
    RCLCPP_INFO(this->get_logger(), "Nuevo Objetivo: [%.2f, %.2f, %.2f]",
        target_odom_.pose.pose.position.x,
        target_odom_.pose.pose.position.y,
        target_odom_.pose.pose.position.z);
}

void SimpleController::control_loop()
{
    if (!odom_received_) {
        // No podemos controlar si no sabemos dónde estamos
        return;
    }

    // 1. Calcular Error Global
    double err_x = target_odom_.pose.pose.position.x - current_odom_.pose.pose.position.x;
    double err_y = target_odom_.pose.pose.position.y - current_odom_.pose.pose.position.y;
    double err_z = target_odom_.pose.pose.position.z - current_odom_.pose.pose.position.z;

    // 2. Transformar Error al Marco Local (Body Frame)
    // Esto es crucial: Si el dron gira, X ya no es "Norte", es "Adelante"
    double yaw = get_yaw_from_quat(current_odom_.pose.pose.orientation);
    
    double body_err_x = cos(yaw) * err_x + sin(yaw) * err_y;
    double body_err_y = -sin(yaw) * err_x + cos(yaw) * err_y;

    // 3. Ley de Control (P)
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = body_err_x * kp_xy_;
    cmd.linear.y = body_err_y * kp_xy_;
    cmd.linear.z = err_z * kp_z_;

    // 4. Saturación (Seguridad)
    cmd.linear.x = std::max(std::min(cmd.linear.x, max_vel_xy_), -max_vel_xy_);
    cmd.linear.y = std::max(std::min(cmd.linear.y, max_vel_xy_), -max_vel_xy_);
    cmd.linear.z = std::max(std::min(cmd.linear.z, max_vel_z_), -max_vel_z_);

    // 5. Publicar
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
    rclcpp::init(argc, argv);
    auto node = std::make_shared<controlador_drone::SimpleController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}