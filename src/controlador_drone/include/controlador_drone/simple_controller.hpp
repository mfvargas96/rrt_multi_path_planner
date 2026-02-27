#ifndef SIMPLE_CONTROLLER_HPP_
#define SIMPLE_CONTROLLER_HPP_

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

namespace controlador_drone
{

class SimpleController : public rclcpp::Node
{
public:
    SimpleController();

private:
    // Callbacks
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void goal_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void control_loop();

    // Helper: Obtener Yaw (giro) desde Cuaternión
    double get_yaw_from_quat(const geometry_msgs::msg::Quaternion &quat);

    // Comunicaciones
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_goal_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
    rclcpp::TimerBase::SharedPtr timer_;

    // Variables de Estado
    nav_msgs::msg::Odometry current_odom_;
    nav_msgs::msg::Odometry target_odom_;
    
    bool odom_received_; 

    // Ganancias PID (Proporcional)
    double kp_xy_;
    double kp_z_;
    double max_vel_xy_;
    double max_vel_z_;
    double kp_yaw_;
    double max_vel_yaw_;
};

} // namespace controlador_drone

#endif // SIMPLE_CONTROLLER_HPP_