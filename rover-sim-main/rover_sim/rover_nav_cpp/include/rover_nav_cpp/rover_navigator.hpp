#pragma once

#include <vector>
#include <string>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/string.hpp"

#include "rover_nav_cpp/waypoint.hpp"
#include "rover_nav_cpp/mavlink_driver.hpp"

namespace rover_nav {

class RoverNavigator : public rclcpp::Node {
public:
    explicit RoverNavigator(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~RoverNavigator() override;

    void stop();

private:
    void init_parameters();
    void load_waypoints();
    bool setup_mavlink();

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void control_loop();
    void publish_markers();

    // MAVLink Sürücüsü
    MavlinkDriver mav_;
    bool mav_ready_{false};

    // Araç Durumu
    bool odom_received_{false};
    double current_x_{0.0};
    double current_y_{0.0};
    double current_yaw_{0.0};
    double current_speed_{0.0};

    // Navigasyon & Rota Durumu
    std::vector<Waypoint> waypoints_;
    size_t current_wp_idx_{0};
    bool mission_completed_{false};

    // Parametreler
    std::string mav_ip_{"127.0.0.1"};
    int mav_port_{14551};
    std::string wp_file_{""};
    bool loop_mode_{true};
    int max_pwm_{1750};
    int min_pwm_{1570};
    double kp_steer_{280.0};
    double default_radius_{1.5};

    // ROS 2 İletişim Nesneleri
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
    rclcpp::TimerBase::SharedPtr timer_control_;
    rclcpp::TimerBase::SharedPtr timer_markers_;
};

} // namespace rover_nav

