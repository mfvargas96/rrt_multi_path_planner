#include "rate_position/rate_position_generator.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <Eigen/Geometry>
#include <cmath> // <--- ESTO FALTABA PARA std::exp
#include <algorithm> // Para std::clamp

namespace rate_position
{

RatePositionGenerator::RatePositionGenerator(const rclcpp::NodeOptions & options)
    : Node("rate_position_generator", options)
{
    RCLCPP_INFO(this->get_logger(), "Iniciando RatePositionGenerator...");

    // Declarar Parámetros
    this->declare_parameter<double>("update_rate_hz", 100.0);
    this->declare_parameter<double>("sigmoid_k", 5.0);
    this->declare_parameter<int>("transition_steps", 20);
    this->declare_parameter<std::string>("output_frame_id", "odom");

    this->declare_parameter<double>("gains.xyz.k_a", 1.0);
    this->declare_parameter<double>("gains.xyz.k_b", 1.0);
    this->declare_parameter<double>("gains.xyz.k_gp", 1.0);

    this->declare_parameter<double>("gains.yaw.k_a", 1.5);
    this->declare_parameter<double>("gains.yaw.k_b", 2.0);
    this->declare_parameter<double>("gains.yaw.k_gp", 0.5);
    this->declare_parameter<int>("joy_axis_yaw", 0);

    this->declare_parameter<double>("workspace.x.min", -5.0);
    this->declare_parameter<double>("workspace.x.max", 5.0);
    this->declare_parameter<double>("workspace.y.min", -5.0);
    this->declare_parameter<double>("workspace.y.max", 5.0);
    this->declare_parameter<double>("workspace.z.min", 0.0);
    this->declare_parameter<double>("workspace.z.max", 3.0);

    auto input_topic = this->declare_parameter<std::string>("topics.input", "/fd/ee_pose");
    auto joy_topic   = this->declare_parameter<std::string>("topics.joy", "/joy");
    auto mode_topic  = this->declare_parameter<std::string>("topics.mode_switch", "/fd/button_state");
    auto odom_topic  = this->declare_parameter<std::string>("topics.odometry", "/odometry");
    auto out_robot   = this->declare_parameter<std::string>("topics.output_robot", "/rate_position");
    auto out_raw     = this->declare_parameter<std::string>("topics.output_raw", "/raw_rate_pos");

    // Cargar Parámetros
    update_rate_hz_ = this->get_parameter("update_rate_hz").as_double();
    sigmoid_k_ = this->get_parameter("sigmoid_k").as_double();
    transition_steps_ = this->get_parameter("transition_steps").as_int();
    output_frame_id_ = this->get_parameter("output_frame_id").as_string();

    k_a_ = this->get_parameter("gains.xyz.k_a").as_double();
    k_b_ = this->get_parameter("gains.xyz.k_b").as_double();
    k_gp_ = this->get_parameter("gains.xyz.k_gp").as_double();

    k_a_yaw_ = this->get_parameter("gains.yaw.k_a").as_double();
    k_b_yaw_ = this->get_parameter("gains.yaw.k_b").as_double();
    k_gp_yaw_ = this->get_parameter("gains.yaw.k_gp").as_double();
    joy_axis_yaw_ = this->get_parameter("joy_axis_yaw").as_int();

    workspace_min_.x() = this->get_parameter("workspace.x.min").as_double();
    workspace_max_.x() = this->get_parameter("workspace.x.max").as_double();
    workspace_min_.y() = this->get_parameter("workspace.y.min").as_double();
    workspace_max_.y() = this->get_parameter("workspace.y.max").as_double();
    workspace_min_.z() = this->get_parameter("workspace.z.min").as_double();
    workspace_max_.z() = this->get_parameter("workspace.z.max").as_double();

    // Declarar nuevos parámetros
    this->declare_parameter<bool>("initial_state.use_fixed_initial_pose", false);
    this->declare_parameter<double>("initial_state.x", 0.0);
    this->declare_parameter<double>("initial_state.y", 0.0);
    this->declare_parameter<double>("initial_state.z", 0.0);
    this->declare_parameter<double>("initial_state.yaw", 0.0);

    // Cargar nuevos parámetros
    use_fixed_initial_pose_ = this->get_parameter("initial_state.use_fixed_initial_pose").as_bool();
    yaml_initial_pos_.x() = this->get_parameter("initial_state.x").as_double();
    yaml_initial_pos_.y() = this->get_parameter("initial_state.y").as_double();
    yaml_initial_pos_.z() = this->get_parameter("initial_state.z").as_double();
    yaml_initial_yaw_     = this->get_parameter("initial_state.yaw").as_double();

    // QoS
    rclcpp::QoS pub_qos = rclcpp::SystemDefaultsQoS();
    rclcpp::QoS sens_qos = rclcpp::SensorDataQoS();
    rclcpp::QoS sys_qos = rclcpp::SystemDefaultsQoS();

    // Sub/Pub
    input_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        input_topic, sens_qos, std::bind(&RatePositionGenerator::input_callback, this, std::placeholders::_1));
    joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
        joy_topic, sens_qos, std::bind(&RatePositionGenerator::joy_callback, this, std::placeholders::_1));
    mode_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        mode_topic, sys_qos, std::bind(&RatePositionGenerator::mode_switch_callback, this, std::placeholders::_1));
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, sens_qos, std::bind(&RatePositionGenerator::odometry_callback, this, std::placeholders::_1));

    raw_ref_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(out_raw, pub_qos);
    robot_ref_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(out_robot, pub_qos);

    // Timer
    timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / update_rate_hz_),
        std::bind(&RatePositionGenerator::timer_callback, this));
}

// void RatePositionGenerator::timer_callback()
// {
//     if (is_first_run_) {
//         std::lock_guard<std::mutex> lock(state_mutex_);
//         if (!initial_state_received_) {
//             RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Esperando Odom...");
//             return; 
//         }
//         ref_p_oriented_ = ref_p_at_switch_;
//         last_ref_p_absolute_ = ref_p_at_switch_;
//         ref_p_absolute_ = ref_p_at_switch_;
        
//         ref_yaw_absolute_ = current_yaw_;
//         last_ref_yaw_absolute_ = current_yaw_;
//         ref_yaw_at_switch_ = current_yaw_; 
//         is_first_run_ = false;
//     }

//     Eigen::Vector3d local_xyz;
//     double local_joy_yaw;
//     bool local_btn;
//     double local_odom_yaw;

//     {
//         std::lock_guard<std::mutex> lock(state_mutex_);
//         local_xyz = current_input_signal_;
//         local_joy_yaw = current_joy_yaw_raw_;
//         local_btn = current_button_state_;
//         local_odom_yaw = current_yaw_;
//     }

//     double dt = 1.0 / update_rate_hz_;

//     // XYZ
//     Eigen::Vector3d rate_vel_xyz = k_a_ * (k_b_ * local_xyz).unaryExpr([](double x){ return std::tanh(x); });
//     integral_accumulator_ += rate_vel_xyz * dt;
//     Eigen::Vector3d target_rate_xyz = integral_accumulator_;
//     Eigen::Vector3d target_pos_xyz = k_gp_ * local_xyz;

//     // YAW
//     double rate_vel_yaw = k_a_yaw_ * std::tanh(k_b_yaw_ * local_joy_yaw);
//     integral_yaw_accumulator_ += rate_vel_yaw * dt;
//     double target_pos_yaw = k_gp_yaw_ * local_joy_yaw;

//     // Conmutación
//     if (local_btn != last_button_state_) {
//         ref_p_at_switch_ = ref_p_absolute_;
//         ref_yaw_at_switch_ = ref_yaw_absolute_; 
//         if (local_btn == true) { // RATE
//             target_mode_ = ControlMode::RATE;
//             integral_accumulator_.setZero();
//             integral_yaw_accumulator_ = 0.0;
//         } else { // POSITION
//             target_mode_ = ControlMode::POSITION;
//         }
//         is_blending_ = true;
//         blend_counter_ = 0.0;
//     }
//     last_button_state_ = local_btn;

//     // Sigmoide
//     if (is_blending_) {
//         double func = sigmoid_blend(blend_counter_, sigmoid_k_);
//         blend_counter_ += 1.0 / static_cast<double>(transition_steps_);
//         if (blend_counter_ >= 1.0) is_blending_ = false;
        
//         if (target_mode_ == ControlMode::RATE) { alfa_ = func; beta_ = 0.0; }
//         else { alfa_ = 0.0; beta_ = func; }
//     } else {
//         if (target_mode_ == ControlMode::RATE) { alfa_ = 1.0; beta_ = 0.0; }
//         else { alfa_ = 0.0; beta_ = 1.0; }
//     }

//     // Fusión y SATURACIÓN
//     ref_p_absolute_ = (alfa_ * target_rate_xyz) + (beta_ * target_pos_xyz) + ref_p_at_switch_;



    
//     // std::clamp requiere <algorithm>
//     ref_p_absolute_.x() = std::clamp(ref_p_absolute_.x(), workspace_min_.x(), workspace_max_.x());
//     ref_p_absolute_.y() = std::clamp(ref_p_absolute_.y(), workspace_min_.y(), workspace_max_.y());
//     ref_p_absolute_.z() = std::clamp(ref_p_absolute_.z(), workspace_min_.z(), workspace_max_.z());
    
//     ref_yaw_absolute_ = (alfa_ * integral_yaw_accumulator_) + (beta_ * target_pos_yaw) + ref_yaw_at_switch_;

//     // Orientación
//     Eigen::Vector3d diff_xyz = ref_p_absolute_ - last_ref_p_absolute_;
//     vel_p_absolute_ = diff_xyz / dt;
//     last_ref_p_absolute_ = ref_p_absolute_;

//     double orient = local_odom_yaw; 
//     Eigen::Matrix3d rotZ;
//     rotZ = Eigen::AngleAxisd(orient, Eigen::Vector3d::UnitZ());
//     vel_p_oriented_ = rotZ * vel_p_absolute_;
//     ref_p_oriented_ += vel_p_oriented_ * dt; 

//     double diff_yaw = ref_yaw_absolute_ - last_ref_yaw_absolute_;
//     diff_yaw = atan2(sin(diff_yaw), cos(diff_yaw)); 
//     vel_yaw_ = diff_yaw / dt;
//     last_ref_yaw_absolute_ = ref_yaw_absolute_;

//     // Publicar
//     auto now = this->get_clock()->now();
//     tf2::Quaternion q_out;
//     q_out.setRPY(0, 0, ref_yaw_absolute_);

//     nav_msgs::msg::Odometry msg;
//     msg.header.stamp = now;
//     msg.header.frame_id = output_frame_id_;
//     msg.pose.pose.position.x = ref_p_oriented_.x();
//     msg.pose.pose.position.y = ref_p_oriented_.y();
//     msg.pose.pose.position.z = ref_p_oriented_.z();
//     msg.pose.pose.orientation = tf2::toMsg(q_out);
//     msg.twist.twist.linear.x = vel_p_oriented_.x();
//     msg.twist.twist.linear.y = vel_p_oriented_.y();
//     msg.twist.twist.linear.z = vel_p_oriented_.z();
//     msg.twist.twist.angular.z = vel_yaw_;

//     robot_ref_pub_->publish(msg);
// }



void RatePositionGenerator::timer_callback()
{
    // --- 1. Inicialización Única (Arranque Seguro) ---
    if (is_first_run_) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!initial_state_received_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Esperando Odom para inicializar...");
            return; 
        }
        // Sincronizamos las posiciones iniciales
        ref_p_oriented_ = ref_p_at_switch_;
        last_ref_p_absolute_ = ref_p_at_switch_;
        ref_p_absolute_ = ref_p_at_switch_;
        
        ref_yaw_absolute_ = current_yaw_;
        last_ref_yaw_absolute_ = current_yaw_;
        ref_yaw_at_switch_ = current_yaw_; 
        
        is_first_run_ = false;
        RCLCPP_INFO(this->get_logger(), "Sistema inicializado en: [%.2f, %.2f, %.2f]", 
                    ref_p_absolute_.x(), ref_p_absolute_.y(), ref_p_absolute_.z());
    }

    // --- 2. Captura de datos (Thread-Safe) ---
    Eigen::Vector3d local_input_xyz;
    double local_joy_yaw;
    bool local_btn;
    double local_odom_yaw;

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        local_input_xyz = current_input_signal_;
        local_joy_yaw = current_joy_yaw_raw_;
        local_btn = current_button_state_;
        local_odom_yaw = current_yaw_;
    }

    double dt = 1.0 / update_rate_hz_;

    // --- 3. Generación de señales RAW (XYZ y YAW) ---
    
    // XYZ Rate: Velocidad = ka * tanh(kb * input)
    Eigen::Vector3d rate_vel_xyz = k_a_ * (k_b_ * local_input_xyz).unaryExpr([](double x){ return std::tanh(x); });
    integral_accumulator_ += rate_vel_xyz * dt;
    Eigen::Vector3d target_rate_xyz = integral_accumulator_;
    
    // XYZ Position: Mapeo directo
    Eigen::Vector3d target_pos_xyz = k_gp_ * local_input_xyz;

    // YAW Rate y Position
    double rate_vel_yaw = k_a_yaw_ * std::tanh(k_b_yaw_ * local_joy_yaw);
    integral_yaw_accumulator_ += rate_vel_yaw * dt;
    double target_pos_yaw = k_gp_yaw_ * local_joy_yaw;

    // --- 4. Gestión de Conmutación (Flancos) ---
    if (local_btn != last_button_state_) {
        // Al conmutar, el estado actual se vuelve la nueva referencia base (ref_tc)
        ref_p_at_switch_ = ref_p_absolute_;
        ref_yaw_at_switch_ = ref_yaw_absolute_; 

        if (local_btn == true) { // Pasando a modo RATE
            target_mode_ = ControlMode::RATE;
            integral_accumulator_.setZero(); // El acumulador parte de cero respecto al nuevo offset
            integral_yaw_accumulator_ = 0.0;
        } else { // Pasando a modo POSITION
            target_mode_ = ControlMode::POSITION;
        }
        is_blending_ = true;
        blend_counter_ = 0.0;
    }
    last_button_state_ = local_btn;

    // --- 5. Cálculo de Blending (Sigmoide) ---
    if (is_blending_) {
        double func = sigmoid_blend(blend_counter_, sigmoid_k_);
        blend_counter_ += 1.0 / static_cast<double>(transition_steps_);
        if (blend_counter_ >= 1.0) is_blending_ = false;
        
        if (target_mode_ == ControlMode::RATE) { alfa_ = func; beta_ = 0.0; }
        else { alfa_ = 0.0; beta_ = func; }
    } else {
        if (target_mode_ == ControlMode::RATE) { alfa_ = 1.0; beta_ = 0.0; }
        else { alfa_ = 0.0; beta_ = 1.0; }
    }

    // --- 6. Fusión, SATURACIÓN Y ANTI-WINDUP ---
    
    // Cálculo de la referencia absoluta (antes de saturar)
    ref_p_absolute_ = (alfa_ * target_rate_xyz) + (beta_ * target_pos_xyz) + ref_p_at_switch_;
    ref_yaw_absolute_ = (alfa_ * integral_yaw_accumulator_) + (beta_ * target_pos_yaw) + ref_yaw_at_switch_;

    // Aplicar Workspace (Saturación)
    Eigen::Vector3d clamped_p = ref_p_absolute_;
    clamped_p.x() = std::clamp(clamped_p.x(), workspace_min_.x(), workspace_max_.x());
    clamped_p.y() = std::clamp(clamped_p.y(), workspace_min_.y(), workspace_max_.y());
    clamped_p.z() = std::clamp(clamped_p.z(), workspace_min_.z(), workspace_max_.z());

    // --- LÓGICA ANTI-WINDUP ---
    // Si la referencia saturó, ajustamos los acumuladores para que no sigan creciendo
    if (target_mode_ == ControlMode::RATE && !is_blending_) {
        // Re-calculamos el integrador para que coincida exactamente con el límite
        integral_accumulator_ = clamped_p - ref_p_at_switch_;
    } 
    else if (target_mode_ == ControlMode::POSITION && !is_blending_) {
        // En posición, si el joystick nos empuja contra el muro, movemos el offset
        // para evitar saltos al cambiar a modo tasa.
        ref_p_at_switch_ = clamped_p - target_pos_xyz;
    }

    // Actualizamos la referencia absoluta con el valor ya saturado
    ref_p_absolute_ = clamped_p;

    // --- 7. Transformación a Referencia Orientada (Bloque 2) ---
    
    // Velocidad en el frame absoluto (Raw)
    Eigen::Vector3d diff_xyz = ref_p_absolute_ - last_ref_p_absolute_;
    vel_p_absolute_ = diff_xyz / dt;
    last_ref_p_absolute_ = ref_p_absolute_;

    // Rotación basada en el Yaw actual del robot (Odometría)
    double orient = local_odom_yaw; 
    Eigen::Matrix3d rotZ;
    rotZ = Eigen::AngleAxisd(orient, Eigen::Vector3d::UnitZ());

    // Rotamos la velocidad y re-integramos para obtener la posición orientada
    vel_p_oriented_ = rotZ * vel_p_absolute_;
    ref_p_oriented_ += vel_p_oriented_ * dt; 

    // Velocidad angular (Yaw)
    double diff_yaw = ref_yaw_absolute_ - last_ref_yaw_absolute_;
    diff_yaw = atan2(sin(diff_yaw), cos(diff_yaw)); // Normalización de ángulo
    vel_yaw_ = diff_yaw / dt;
    last_ref_yaw_absolute_ = ref_yaw_absolute_;

    // --- 8. Publicación del Mensaje ---
    auto now = this->get_clock()->now();
    tf2::Quaternion q_out;
    q_out.setRPY(0, 0, ref_yaw_absolute_);

    nav_msgs::msg::Odometry msg{}; // Inicialización vacía (limpia)
    msg.header.stamp = now;
    msg.header.frame_id = output_frame_id_;
    
    // Pose: Usamos la posición orientada y el yaw calculado
    msg.pose.pose.position.x = ref_p_oriented_.x();
    msg.pose.pose.position.y = ref_p_oriented_.y();
    msg.pose.pose.position.z = ref_p_oriented_.z();
    msg.pose.pose.orientation = tf2::toMsg(q_out);
    
    // Twist: Velocidades rotadas
    msg.twist.twist.linear.x = vel_p_oriented_.x();
    msg.twist.twist.linear.y = vel_p_oriented_.y();
    msg.twist.twist.linear.z = vel_p_oriented_.z();
    msg.twist.twist.angular.z = vel_yaw_;

    robot_ref_pub_->publish(msg);
}


void RatePositionGenerator::input_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_input_signal_ << msg->pose.position.x, msg->pose.position.y, msg->pose.position.z;
}
void RatePositionGenerator::joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (joy_axis_yaw_ >= 0 && joy_axis_yaw_ < static_cast<int>(msg->axes.size())) {
        current_joy_yaw_raw_ = msg->axes[joy_axis_yaw_];
    }
}
void RatePositionGenerator::mode_switch_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_button_state_ = msg->data;
}
// void RatePositionGenerator::odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
//     std::lock_guard<std::mutex> lock(state_mutex_);
//     current_yaw_ = yaw_from_quaternion(msg->pose.pose.orientation);
//     if (!initial_state_received_) {
//         ref_p_at_switch_ << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;
//         ref_yaw_at_switch_ = current_yaw_;
//         initial_state_received_ = true;
//     }
// }

void RatePositionGenerator::odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    current_yaw_ = yaw_from_quaternion(msg->pose.pose.orientation);

    if (!initial_state_received_) {
        if (use_fixed_initial_pose_) {
            // Usamos lo que configuramos en el YAML (x0, y0, z0)
            ref_p_at_switch_ = yaml_initial_pos_;
            ref_yaw_at_switch_ = yaml_initial_yaw_;
            RCLCPP_INFO(this->get_logger(), "Inicializado en POSICIÓN FIJA (YAML): [%.2f, %.2f, %.2f]", 
                        ref_p_at_switch_.x(), ref_p_at_switch_.y(), ref_p_at_switch_.z());
        } else {
            // Usamos la posición actual del robot
            ref_p_at_switch_ << msg->pose.pose.position.x, 
                                msg->pose.pose.position.y, 
                                msg->pose.pose.position.z;
            ref_yaw_at_switch_ = current_yaw_;
            RCLCPP_INFO(this->get_logger(), "Inicializado en POSICIÓN ROBOT (Odom): [%.2f, %.2f, %.2f]", 
                        ref_p_at_switch_.x(), ref_p_at_switch_.y(), ref_p_at_switch_.z());
        }
        initial_state_received_ = true;
    }
}

// IMPLEMENTACIÓN DE LAS FUNCIONES UTILITARIAS AQUÍ
// (NO EN EL HEADER)

double RatePositionGenerator::sigmoid_blend(double x, double k) const {
    double arg = k * (x * 2.0 - 1.0);
    return std::exp(arg) / (std::exp(arg) + 1.0);
}

double RatePositionGenerator::yaw_from_quaternion(const geometry_msgs::msg::Quaternion & q_msg) const {
    tf2::Quaternion q;
    tf2::fromMsg(q_msg, q);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    return yaw;
}

} // namespace rate_position

// MACRO AL FINAL DEL ARCHIVO .CPP
RCLCPP_COMPONENTS_REGISTER_NODE(rate_position::RatePositionGenerator)