#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <Eigen/Dense>
#include <cmath>
#include <string>
#include <vector>
#include <mutex>

namespace rate_position
{

enum class ControlMode { NONE, RATE, POSITION };

class RatePositionGenerator : public rclcpp::Node
{
public:
    explicit RatePositionGenerator(const rclcpp::NodeOptions & options);

private:
    // --- CALLBACKS ---
    void timer_callback();
    void input_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg);
    void mode_switch_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg);

    // --- UTILIDADES (Solo declaradas, NO implementadas aquí) ---
    double sigmoid_blend(double x, double k) const;
    double yaw_from_quaternion(const geometry_msgs::msg::Quaternion & q) const;

    // --- MIEMBROS ROS ---
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr raw_ref_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr robot_ref_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr input_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mode_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;

    // --- PARÁMETROS ---
    double update_rate_hz_;
    double sigmoid_k_;
    int transition_steps_;
    std::string output_frame_id_;

    double k_a_, k_b_, k_gp_;
    double k_a_yaw_, k_b_yaw_, k_gp_yaw_;
    int joy_axis_yaw_; 

    Eigen::Vector3d workspace_min_;
    Eigen::Vector3d workspace_max_;

    // --- VARIABLES DE ESTADO ---
    std::mutex state_mutex_;

    Eigen::Vector3d current_input_signal_ {0.0, 0.0, 0.0};
    double current_joy_yaw_raw_ {0.0};
    bool current_button_state_ {false};
    double current_yaw_ {0.0};
    bool initial_state_received_ {false};

    Eigen::Vector3d ref_p_absolute_      {0.0, 0.0, 0.0};
    Eigen::Vector3d last_ref_p_absolute_ {0.0, 0.0, 0.0}; 
    Eigen::Vector3d vel_p_absolute_      {0.0, 0.0, 0.0};
    Eigen::Vector3d ref_p_oriented_      {0.0, 0.0, 0.0};
    Eigen::Vector3d vel_p_oriented_      {0.0, 0.0, 0.0};
    Eigen::Vector3d ref_p_at_switch_     {0.0, 0.0, 0.0};
    Eigen::Vector3d integral_accumulator_ {0.0, 0.0, 0.0};

    double ref_yaw_absolute_ {0.0};
    double last_ref_yaw_absolute_ {0.0};
    double vel_yaw_ {0.0};
    double ref_yaw_at_switch_ {0.0};
    double integral_yaw_accumulator_ {0.0};

    bool last_button_state_ {false};
    bool is_blending_ {false};
    bool is_first_run_ {true};
    
    ControlMode target_mode_ {ControlMode::POSITION};
    double blend_counter_ {0.0};
    double alfa_ {0.0};
    double beta_ {1.0};

    // Parámetros de estado inicial
    bool use_fixed_initial_pose_;
    Eigen::Vector3d yaml_initial_pos_;
    double yaml_initial_yaw_;
}; // <--- IMPORTANTE: Cierre de la clase

} // namespace rate_position