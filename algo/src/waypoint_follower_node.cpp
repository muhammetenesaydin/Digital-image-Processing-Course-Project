#include <memory>
#include <chrono>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <algorithm>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "std_msgs/msg/string.hpp"

#include "algo/costmap.hpp"
#include "algo/mavlink_driver.hpp"

using namespace std::chrono_literals;

namespace algo {

struct Waypoint {
    double x{0.0};
    double y{0.0};
    double speed{1.2};
    double radius{1.5};
    std::string name;
};

class WaypointFollowerNode : public rclcpp::Node {
public:
    explicit WaypointFollowerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Node("waypoint_follower_node", options) {
        
        init_parameters();
        load_waypoints();

        costmap_ = std::make_unique<Costmap>(160, 160, 0.1f);

        // MAVLink ile ArduPilot SITL bağlantısı (127.0.0.1:14551)
        if (!mav_.init(mav_port_)) {
            RCLCPP_WARN(this->get_logger(), "MAVLink 14551 portuna baglanilamadi! Yalnizca /cmd_vel yayinlanacak.");
        } else {
            RCLCPP_INFO(this->get_logger(), "MAVLink UDP dinleyici portu acildi: %d", mav_port_);
        }

        // Abonelikler
        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odometry", 10,
            std::bind(&WaypointFollowerNode::odom_callback, this, std::placeholders::_1));

        sub_scan_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10,
            std::bind(&WaypointFollowerNode::scan_callback, this, std::placeholders::_1));

        sub_goal_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10,
            std::bind(&WaypointFollowerNode::goal_callback, this, std::placeholders::_1));

        // Yayıncılar
        pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        pub_costmap_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap/local_grid", 10);
        pub_costmap_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/costmap/markers", 10);
        pub_wp_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/nav/waypoints_marker", 10);
        pub_debug_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/nav/avoidance_debug", 10);
        pub_status_ = this->create_publisher<std_msgs::msg::String>("/nav/status", 10);

        // Zamanlayıcılar (20 Hz Kontrol, 1 Hz Görselleştirme)
        timer_control_ = this->create_wall_timer(
            50ms, std::bind(&WaypointFollowerNode::control_loop, this));
        timer_markers_ = this->create_wall_timer(
            1000ms, std::bind(&WaypointFollowerNode::publish_markers, this));

        RCLCPP_INFO(this->get_logger(), "==================================================");
        RCLCPP_INFO(this->get_logger(), "  [ALGO] Otonom Seyrusefer & Engelden Kacis Dugumu");
        RCLCPP_INFO(this->get_logger(), "  Simulasyondaki Araci Kontrol Etmeye Hazir!       ");
        RCLCPP_INFO(this->get_logger(), "==================================================");
    }

    ~WaypointFollowerNode() override {
        stop();
    }

private:
    void init_parameters() {
        this->declare_parameter<int>("mav_port", 14551);
        this->declare_parameter<std::string>("waypoint_file", "");
        this->declare_parameter<bool>("loop_waypoints", true);
        this->declare_parameter<int>("max_speed_pwm", 1750);
        this->declare_parameter<int>("min_speed_pwm", 1570);
        this->declare_parameter<double>("kp_steer", 280.0);
        this->declare_parameter<double>("kp_avoid", 220.0);
        this->declare_parameter<double>("acceptance_radius", 1.5);
        this->declare_parameter<double>("obstacle_safety_dist", 2.5);
        this->declare_parameter<double>("obstacle_critical_dist", 0.9);
        this->declare_parameter<double>("obstacle_stop_dist", 0.45);

        mav_port_ = this->get_parameter("mav_port").as_int();
        wp_file_ = this->get_parameter("waypoint_file").as_string();
        loop_mode_ = this->get_parameter("loop_waypoints").as_bool();
        max_pwm_ = this->get_parameter("max_speed_pwm").as_int();
        min_pwm_ = this->get_parameter("min_speed_pwm").as_int();
        kp_steer_ = this->get_parameter("kp_steer").as_double();
        kp_avoid_ = this->get_parameter("kp_avoid").as_double();
        acceptance_radius_ = this->get_parameter("acceptance_radius").as_double();
        obstacle_safety_dist_ = this->get_parameter("obstacle_safety_dist").as_double();
        obstacle_critical_dist_ = this->get_parameter("obstacle_critical_dist").as_double();
        obstacle_stop_dist_ = this->get_parameter("obstacle_stop_dist").as_double();

        if (wp_file_.empty()) {
            const char* home = std::getenv("HOME");
            if (home) {
                wp_file_ = std::string(home) + "/algo/config/aracparkur1_waypoints.csv";
            }
        }
    }

    void load_waypoints() {
        waypoints_.clear();
        std::ifstream file(wp_file_);
        if (!file.is_open()) {
            RCLCPP_WARN(this->get_logger(), "Waypoint dosyasi bulunamadi (%s). Varsayilan tur noktalari ataniyor.", wp_file_.c_str());
            waypoints_.push_back({0.0, 5.0, 1.2, acceptance_radius_, "WP1"});
            waypoints_.push_back({10.0, 5.0, 1.2, acceptance_radius_, "WP2"});
            waypoints_.push_back({10.0, -5.0, 1.2, acceptance_radius_, "WP3"});
            waypoints_.push_back({0.0, 0.0, 1.2, acceptance_radius_, "WP_BASLANGIC"});
            return;
        }

        std::string line;
        int count = 0;
        while (std::getline(file, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::stringstream ss(line);
            std::string item;
            std::vector<std::string> tokens;
            while (std::getline(ss, item, ',')) {
                tokens.push_back(item);
            }
            if (tokens.size() >= 2) {
                Waypoint wp;
                wp.x = std::stod(tokens[0]);
                wp.y = std::stod(tokens[1]);
                wp.speed = (tokens.size() >= 3) ? std::stod(tokens[2]) : 1.2;
                wp.radius = (tokens.size() >= 4) ? std::stod(tokens[3]) : acceptance_radius_;
                wp.name = (tokens.size() >= 5) ? tokens[4] : "WP_" + std::to_string(++count);
                waypoints_.push_back(wp);
            }
        }
        RCLCPP_INFO(this->get_logger(), "%zu adet waypoint yuklendi: %s", waypoints_.size(), wp_file_.c_str());
    }

    void odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;

        const auto& q = msg->pose.pose.orientation;
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        current_yaw_ = std::atan2(siny_cosp, cosy_cosp);
        odom_received_ = true;
    }

    void scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        last_scan_ = msg;
    }

    void goal_callback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        waypoints_.clear();
        Waypoint wp;
        wp.x = msg->pose.position.x;
        wp.y = msg->pose.position.y;
        wp.speed = 1.2;
        wp.radius = acceptance_radius_;
        wp.name = "RVIZ_HEDEF";
        waypoints_.push_back(wp);
        current_wp_idx_ = 0;
        mission_completed_ = false;
        RCLCPP_INFO(this->get_logger(), "RViz'den Yeni Hedef Alindi: X=%.2f, Y=%.2f", wp.x, wp.y);
    }

    void process_obstacles(double& avoid_angle, double& min_front_dist) {
        avoid_angle = 0.0;
        min_front_dist = 999.0;
        if (!last_scan_) return;

        costmap_->clear();

        double rep_x = 0.0;
        double rep_y = 0.0;
        double left_min = 999.0;
        double right_min = 999.0;

        float angle = last_scan_->angle_min;
        for (size_t i = 0; i < last_scan_->ranges.size(); ++i) {
            float r = last_scan_->ranges[i];
            if (std::isfinite(r) && r > 0.15f && r < 10.0f) {
                float ox = r * std::cos(angle);
                float oy = r * std::sin(angle);

                // Şase filtresi (robotun kendi gövdesi)
                bool in_robot = (ox >= -0.45 && ox <= 0.45) && (oy >= -0.30 && oy <= 0.30);
                if (!in_robot) {
                    costmap_->set_obstacle(ox, oy, 100);

                    if (r < obstacle_safety_dist_ && ox > 0.0) {
                        double weight = (obstacle_safety_dist_ - r) / obstacle_safety_dist_;
                        rep_x -= weight * std::cos(angle);
                        rep_y -= weight * std::sin(angle);

                        double deg = angle * 180.0 / M_PI;
                        if (std::abs(deg) <= 30.0) {
                            if (r < min_front_dist) min_front_dist = r;
                        } else if (deg > 30.0 && deg <= 80.0) {
                            if (r < left_min) left_min = r;
                        } else if (deg < -30.0 && deg >= -80.0) {
                            if (r < right_min) right_min = r;
                        }
                    }
                }
            }
            angle += last_scan_->angle_increment;
        }

        costmap_->inflate(0.40f);

        // Costmap yayınla
        auto now = this->get_clock()->now();
        pub_costmap_->publish(costmap_->to_ros_msg("base_link", now));
        if (pub_costmap_markers_->get_subscription_count() > 0) {
            pub_costmap_markers_->publish(costmap_->to_marker_msg("base_link", now));
        }

        if (min_front_dist < obstacle_safety_dist_) {
            avoid_angle = std::atan2(rep_y, std::abs(rep_x) + 0.1);
            if (std::abs(avoid_angle) < 0.1) {
                avoid_angle = (left_min >= right_min) ? 0.6 : -0.6;
            }
        }
    }

    bool ensure_mavlink_ready() {
        if (mav_ready_) return true;

        if (!mav_.is_connected()) {
            if (!mav_.init(mav_port_)) {
                return false;
            }
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                             "MAVLink heartbeat bekleniyor (Port %d)...", mav_port_);
        if (!mav_.wait_for_heartbeat(500)) {
            return false;
        }

        RCLCPP_INFO(this->get_logger(), "MAVLink baglandi! Guvenlik kontrolleri atlaniyor ve Manuel mod ayarlaniyor...");
        mav_.set_param("ARMING_SKIPCHK", -1.0f, 6 /* MAV_PARAM_TYPE_INT32 */);
        std::this_thread::sleep_for(100ms);

        mav_.set_mode_manual();
        std::this_thread::sleep_for(100ms);

        for (int i = 0; i < 5; ++i) {
            mav_.arm(true);
            std::this_thread::sleep_for(300ms);
            if (mav_.is_armed()) {
                break;
            }
        }

        mav_ready_ = true;
        RCLCPP_INFO(this->get_logger(), ">> [ALGO] Rover ARM EDILDI ve suruse basladi! <<");
        return true;
    }

    void control_loop() {
        if (!ensure_mavlink_ready()) {
            return;
        }

        if (!odom_received_) {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "Odometri verisi bekleniyor (/odometry)...");
            return;
        }

        if (mission_completed_ || waypoints_.empty() || current_wp_idx_ >= waypoints_.size()) {
            stop();
            return;
        }

        const auto& target = waypoints_[current_wp_idx_];
        double dx = target.x - current_x_;
        double dy = target.y - current_y_;
        double dist = std::hypot(dx, dy);

        // Hedefe varış kontrolü
        if (dist < target.radius) {
            RCLCPP_INFO(this->get_logger(), "[HEDEFE ULASILDI] %s (Mesafe: %.2fm)", target.name.c_str(), dist);
            current_wp_idx_++;
            if (current_wp_idx_ >= waypoints_.size()) {
                if (loop_mode_) {
                    RCLCPP_INFO(this->get_logger(), "Parkur tamamlandi, bastan baslaniyor...");
                    current_wp_idx_ = 0;
                } else {
                    RCLCPP_INFO(this->get_logger(), "Tum waypoint hedefleri tamamlandi!");
                    mission_completed_ = true;
                    stop();
                    return;
                }
            }
            return;
        }

        // Rota ve Açı Hatası
        double target_heading = std::atan2(dy, dx);
        double heading_err = target_heading - current_yaw_;
        while (heading_err > M_PI) heading_err -= 2.0 * M_PI;
        while (heading_err < -M_PI) heading_err += 2.0 * M_PI;

        // LiDAR Engel Tespiti ve Kaçış
        double avoid_angle = 0.0;
        double min_front_dist = 999.0;
        process_obstacles(avoid_angle, min_front_dist);

        int steer_pwm = 1500;
        int throttle_pwm = 1500;
        double cmd_linear = 0.0;
        double cmd_angular = 0.0;

        if (min_front_dist <= obstacle_stop_dist_) {
            // [ACİL DURUM]: Engel çok yakın! İleri hareketi kes, sadece kaçış yönüne dön
            steer_pwm = (avoid_angle >= 0.0) ? 1300 : 1700;
            throttle_pwm = 1500; // Tam durma
            cmd_linear = 0.0;
            cmd_angular = (avoid_angle >= 0.0) ? 1.0 : -1.0;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                                 "[ACİL ENGEL] Mesafe: %.2fm - Duruldu ve Donuluyor!", min_front_dist);
        } else if (min_front_dist < obstacle_safety_dist_) {
            // [ENGELDEN KAÇMA]: Hedef rotası ile kaçış açısını harmanla
            double combined_steer = heading_err + (1.2 * avoid_angle);
            double steer_offset = -1.0 * combined_steer * kp_steer_;
            steer_pwm = static_cast<int>(1500.0 + steer_offset);
            steer_pwm = std::max(1100, std::min(1900, steer_pwm));

            double speed_factor = (min_front_dist - obstacle_critical_dist_) / 
                                  (obstacle_safety_dist_ - obstacle_critical_dist_);
            speed_factor = std::max(0.1, std::min(1.0, speed_factor));
            throttle_pwm = static_cast<int>(min_pwm_ + ((max_pwm_ - min_pwm_) * speed_factor * 0.6));

            cmd_linear = (throttle_pwm - 1500) * 0.005;
            cmd_angular = -1.0 * (steer_pwm - 1500) * 0.005;

            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1500,
                                 "[KACIS] Engel: %.2fm | Gaz: %d PWM | Yon: %d PWM", 
                                 min_front_dist, throttle_pwm, steer_pwm);
        } else {
            // [NORMAL SÜRÜŞ]: Hedefe yönelme
            double steer_offset = -1.0 * heading_err * kp_steer_;
            steer_pwm = static_cast<int>(1500.0 + steer_offset);
            steer_pwm = std::max(1100, std::min(1900, steer_pwm));

            double angle_penalty = std::max(0.0, std::cos(heading_err));
            double speed_factor = angle_penalty * (target.speed / 1.2);
            throttle_pwm = static_cast<int>(min_pwm_ + ((max_pwm_ - min_pwm_) * speed_factor));

            if (std::abs(heading_err) > 1.2) {
                throttle_pwm = 1530; // Virajda yavaşla
            }
            throttle_pwm = std::max(min_pwm_, std::min(max_pwm_, throttle_pwm));

            cmd_linear = (throttle_pwm - 1500) * 0.005;
            cmd_angular = -1.0 * (steer_pwm - 1500) * 0.005;
        }

        // ArduPilot SITL'e MAVLink ile komut gönder
        mav_.send_rc_override(static_cast<uint16_t>(steer_pwm), static_cast<uint16_t>(throttle_pwm));

        // ROS 2 /cmd_vel yayınla
        geometry_msgs::msg::Twist twist;
        twist.linear.x = cmd_linear;
        twist.angular.z = cmd_angular;
        pub_cmd_vel_->publish(twist);

        // Durum yayını
        std_msgs::msg::String status_msg;
        status_msg.data = "Hedef: " + target.name + " | Kalan Mesafe: " + std::to_string(dist) + "m";
        pub_status_->publish(status_msg);

        publish_debug_markers(target_heading, avoid_angle);
    }

    void stop() {
        mav_ready_ = false;
        mav_.stop();
        geometry_msgs::msg::Twist twist;
        pub_cmd_vel_->publish(twist);
    }

    void publish_debug_markers(double target_hdg, double avoid_angle) {
        if (pub_debug_markers_->get_subscription_count() == 0) return;

        visualization_msgs::msg::MarkerArray arr;
        auto now = this->get_clock()->now();

        // Hedef Oku (Yeşil)
        visualization_msgs::msg::Marker m_target;
        m_target.header.frame_id = "base_link";
        m_target.header.stamp = now;
        m_target.ns = "nav_target";
        m_target.id = 0;
        m_target.type = visualization_msgs::msg::Marker::ARROW;
        m_target.scale.x = 0.08; m_target.scale.y = 0.15; m_target.scale.z = 0.2;
        m_target.color.r = 0.0f; m_target.color.g = 1.0f; m_target.color.b = 0.0f; m_target.color.a = 0.9f;
        geometry_msgs::msg::Point p1, p2;
        p1.x = 0.0; p1.y = 0.0; p1.z = 0.2;
        p2.x = 1.5 * std::cos(target_hdg - current_yaw_);
        p2.y = 1.5 * std::sin(target_hdg - current_yaw_);
        p2.z = 0.2;
        m_target.points.push_back(p1); m_target.points.push_back(p2);
        arr.markers.push_back(m_target);

        // Kaçış Oku (Kırmızı)
        if (std::abs(avoid_angle) > 0.01) {
            visualization_msgs::msg::Marker m_avoid;
            m_avoid.header.frame_id = "base_link";
            m_avoid.header.stamp = now;
            m_avoid.ns = "nav_avoid";
            m_avoid.id = 1;
            m_avoid.type = visualization_msgs::msg::Marker::ARROW;
            m_avoid.scale.x = 0.08; m_avoid.scale.y = 0.15; m_avoid.scale.z = 0.2;
            m_avoid.color.r = 1.0f; m_avoid.color.g = 0.1f; m_avoid.color.b = 0.1f; m_avoid.color.a = 0.9f;
            geometry_msgs::msg::Point ap1, ap2;
            ap1.x = 0.0; ap1.y = 0.0; ap1.z = 0.25;
            ap2.x = 1.2 * std::cos(avoid_angle);
            ap2.y = 1.2 * std::sin(avoid_angle);
            ap2.z = 0.25;
            m_avoid.points.push_back(ap1); m_avoid.points.push_back(ap2);
            arr.markers.push_back(m_avoid);
        }

        pub_debug_markers_->publish(arr);
    }

    void publish_markers() {
        if (pub_wp_markers_->get_subscription_count() == 0 || waypoints_.empty()) return;

        visualization_msgs::msg::MarkerArray arr;
        auto now = this->get_clock()->now();

        visualization_msgs::msg::Marker line_strip;
        line_strip.header.frame_id = "map";
        line_strip.header.stamp = now;
        line_strip.ns = "route";
        line_strip.id = 9999;
        line_strip.type = visualization_msgs::msg::Marker::LINE_STRIP;
        line_strip.scale.x = 0.08;
        line_strip.color.r = 0.2f; line_strip.color.g = 0.8f; line_strip.color.b = 0.2f; line_strip.color.a = 0.7f;

        for (size_t i = 0; i < waypoints_.size(); ++i) {
            geometry_msgs::msg::Point p;
            p.x = waypoints_[i].x; p.y = waypoints_[i].y; p.z = 0.1;
            line_strip.points.push_back(p);
        }
        arr.markers.push_back(line_strip);
        pub_wp_markers_->publish(arr);
    }

    int mav_port_{14551};
    std::string wp_file_;
    bool loop_mode_{true};
    int max_pwm_{1750};
    int min_pwm_{1570};
    double kp_steer_{280.0};
    double kp_avoid_{220.0};
    double acceptance_radius_{1.5};
    double obstacle_safety_dist_{2.5};
    double obstacle_critical_dist_{0.9};
    double obstacle_stop_dist_{0.45};

    std::vector<Waypoint> waypoints_;
    size_t current_wp_idx_{0};
    bool mission_completed_{false};
    bool odom_received_{false};
    double current_x_{0.0};
    double current_y_{0.0};
    double current_yaw_{0.0};

    std::unique_ptr<Costmap> costmap_;
    sensor_msgs::msg::LaserScan::ConstSharedPtr last_scan_;
    MavlinkDriver mav_;
    bool mav_ready_{false};

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_costmap_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_costmap_markers_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_wp_markers_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_debug_markers_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;

    rclcpp::TimerBase::SharedPtr timer_control_;
    rclcpp::TimerBase::SharedPtr timer_markers_;
};

} // namespace algo

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<algo::WaypointFollowerNode>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

