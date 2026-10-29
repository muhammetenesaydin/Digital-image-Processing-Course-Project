#include "rover_nav_cpp/rover_navigator.hpp"

#include <cmath>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <chrono>
#include <thread>

#include "mavlink/common/mavlink.h"

using namespace std::chrono_literals;

namespace rover_nav {

RoverNavigator::RoverNavigator(const rclcpp::NodeOptions& options)
    : Node("rover_navigator_cpp", options) {
    
    init_parameters();
    load_waypoints();

    // Abonelikler
    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odometry", 10,
        std::bind(&RoverNavigator::odom_callback, this, std::placeholders::_1));

    sub_goal_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", 10,
        std::bind(&RoverNavigator::goal_callback, this, std::placeholders::_1));

    // Yayıncılar
    pub_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/nav/waypoints_marker", 10);
    pub_status_ = this->create_publisher<std_msgs::msg::String>(
        "/nav/status", 10);
    pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10);

    // Zamanlayıcılar (20 Hz Kontrol Döngüsü, 1 Hz Görselleştirme)
    timer_control_ = this->create_wall_timer(
        50ms, std::bind(&RoverNavigator::control_loop, this));
    timer_markers_ = this->create_wall_timer(
        1000ms, std::bind(&RoverNavigator::publish_markers, this));

    RCLCPP_INFO(this->get_logger(), "Rover C++ Navigasyon Düğümü Başlatıldı!");
}

RoverNavigator::~RoverNavigator() {
    stop();
}

void RoverNavigator::init_parameters() {
    this->declare_parameter<std::string>("mav_ip", "127.0.0.1");
    this->declare_parameter<int>("mav_port", 14551);
    this->declare_parameter<std::string>("waypoint_file", "");
    this->declare_parameter<bool>("loop_waypoints", true);
    this->declare_parameter<int>("max_speed_pwm", 1750);
    this->declare_parameter<int>("min_speed_pwm", 1570);
    this->declare_parameter<double>("kp_steer", 280.0);
    this->declare_parameter<double>("acceptance_radius", 1.5);

    mav_ip_ = this->get_parameter("mav_ip").as_string();
    mav_port_ = this->get_parameter("mav_port").as_int();
    wp_file_ = this->get_parameter("waypoint_file").as_string();
    loop_mode_ = this->get_parameter("loop_waypoints").as_bool();
    max_pwm_ = this->get_parameter("max_speed_pwm").as_int();
    min_pwm_ = this->get_parameter("min_speed_pwm").as_int();
    kp_steer_ = this->get_parameter("kp_steer").as_double();
    default_radius_ = this->get_parameter("acceptance_radius").as_double();
}

void RoverNavigator::load_waypoints() {
    // Eğer dosya belirtilmemişse varsayılan konfigürasyona bak
    if (wp_file_.empty()) {
        const char* home = std::getenv("HOME");
        if (home) {
            wp_file_ = std::string(home) + "/rover_sim/config/aracparkur1_waypoints.csv";
        }
    }

    std::ifstream file(wp_file_);
    if (file.is_open()) {
        RCLCPP_INFO(this->get_logger(), "Waypoint dosyası okunuyor: %s", wp_file_.c_str());
        std::string line;
        while (std::getline(file, line)) {
            // Trim ve yorum satırlarını atla
            if (line.empty() || line[0] == '#') continue;

            std::stringstream ss(line);
            std::string item;
            std::vector<std::string> tokens;
            while (std::getline(ss, item, ',')) {
                // Trim boşluklar
                size_t start = item.find_first_not_of(" \t\r\n");
                size_t end = item.find_last_not_of(" \t\r\n");
                if (start != std::string::npos && end != std::string::npos) {
                    tokens.push_back(item.substr(start, end - start + 1));
                }
            }

            if (tokens.size() >= 2) {
                double x = std::stod(tokens[0]);
                double y = std::stod(tokens[1]);
                double spd = (tokens.size() > 2) ? std::stod(tokens[2]) : 1.0;
                double rad = (tokens.size() > 3) ? std::stod(tokens[3]) : default_radius_;
                std::string name = (tokens.size() > 4) ? tokens[4] : "WP_" + std::to_string(waypoints_.size() + 1);
                waypoints_.emplace_back(x, y, spd, rad, name);
            }
        }
        RCLCPP_INFO(this->get_logger(), "%zu adet waypoint başarıyla yüklendi.", waypoints_.size());
    }

    // Eğer dosya bulunamadıysa yerleşik koordinatları ekle
    if (waypoints_.empty()) {
        RCLCPP_INFO(this->get_logger(), "Varsayılan parkur noktaları atanıyor...");
        waypoints_ = {
            {5.0, -15.0, 1.2, 1.5, "Guney_1"},
            {15.0, -15.0, 1.0, 1.5, "Guney_2"},
            {22.0, -10.0, 0.9, 1.8, "Guneydogu_Viraj"},
            {25.0, 0.0, 1.2, 1.8, "Dogu_Duzlugu"},
            {22.0, 10.0, 0.9, 1.8, "Kuzeydogu_Viraj"},
            {12.07, 14.93, 1.1, 1.5, "Waypoint_1_1"},
            {0.0, 0.0, 1.0, 1.5, "Waypoint_2_Merkez"},
            {-11.66, 15.06, 1.0, 1.5, "Waypoint_3_1"},
            {-22.0, 10.0, 0.9, 1.8, "Kuzeybati_Viraj"},
            {-25.0, 0.0, 1.2, 1.8, "Bati_Duzlugu"},
            {-22.0, -10.0, 0.9, 1.8, "Guneybati_Viraj"},
            {-1.0, -15.0, 1.0, 1.5, "Bitis_Noktasi"}
        };
    }
}

bool RoverNavigator::setup_mavlink() {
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

    RCLCPP_INFO(this->get_logger(), "MAVLink bağlandı! Güvenlik ön kontrolleri ayarlanıyor...");
    mav_.set_param("ARMING_SKIPCHK", -1.0f, MAV_PARAM_TYPE_INT32);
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
    RCLCPP_INFO(this->get_logger(), ">> C++: Rover ARM EDİLDİ ve sürüşe hazır! <<");
    return true;
}

void RoverNavigator::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    const auto& p = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;

    current_x_ = p.x;
    current_y_ = p.y;

    // Quaternion -> Yaw
    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    current_yaw_ = std::atan2(siny_cosp, cosy_cosp);

    current_speed_ = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
    odom_received_ = true;
}

void RoverNavigator::goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    double gx = msg->pose.position.x;
    double gy = msg->pose.position.y;
    RCLCPP_INFO(this->get_logger(), "RViz'den yeni hedef noktası alındı: X=%.2f, Y=%.2f", gx, gy);

    // Aktif hedefin hemen öncesine ekle
    Waypoint custom_wp(gx, gy, 1.1, 1.5, "RVIZ_HEDEF");
    waypoints_.insert(waypoints_.begin() + current_wp_idx_, custom_wp);
    mission_completed_ = false;
    publish_markers();
}

void RoverNavigator::control_loop() {
    if (!odom_received_) return;
    if (!setup_mavlink()) return;

    if (mission_completed_ || current_wp_idx_ >= waypoints_.size()) {
        stop();
        return;
    }

    const auto& target = waypoints_[current_wp_idx_];
    double dx = target.x - current_x_;
    double dy = target.y - current_y_;
    double dist = std::hypot(dx, dy);

    // Hedefe varıldı mı?
    if (dist < target.radius) {
        RCLCPP_INFO(this->get_logger(), "[HEDEFE ULAŞILDI] %s (Mesafe: %.2fm)",
                    target.name.c_str(), dist);
        current_wp_idx_++;
        if (current_wp_idx_ >= waypoints_.size()) {
            if (loop_mode_) {
                RCLCPP_INFO(this->get_logger(), "Parkur tamamlandı! Baştan başlanıyor...");
                current_wp_idx_ = 0;
            } else {
                RCLCPP_INFO(this->get_logger(), "Tüm waypointler tamamlandı!");
                mission_completed_ = true;
                stop();
                return;
            }
        }
        return;
    }

    // Hedef doğrultusu ve açı sapması
    double target_heading = std::atan2(dy, dx);
    double heading_error = target_heading - current_yaw_;

    // Normalize [-pi, pi]
    while (heading_error > M_PI) heading_error -= 2.0 * M_PI;
    while (heading_error < -M_PI) heading_error += 2.0 * M_PI;

    // --- YÖNLENDİRME (STEERING) KONTROLÜ ---
    // Skid-steer: 1500 nötr, <1500 sol, >1500 sağ
    double steer_offset = -1.0 * heading_error * kp_steer_;
    int steer_pwm = static_cast<int>(1500.0 + steer_offset);
    steer_pwm = std::max(1100, std::min(1900, steer_pwm));

    // --- GAZ / HIZ KONTROLÜ (ADAPTİF) ---
    double angle_penalty = std::max(0.0, std::cos(heading_error));
    double speed_factor = angle_penalty * (target.speed / 1.2);
    int throttle_range = max_pwm_ - min_pwm_;
    int throttle_pwm = static_cast<int>(min_pwm_ + (throttle_range * speed_factor));

    if (std::abs(heading_error) > 1.2) {
        throttle_pwm = 1530; // Keskin virajda yavaşla
    }
    throttle_pwm = std::max(min_pwm_, std::min(max_pwm_, throttle_pwm));

    // MAVLink ile ArduPilot'a sürüş komutu gönder
    mav_.send_rc_override(static_cast<uint16_t>(steer_pwm),
                          static_cast<uint16_t>(throttle_pwm));

    // ROS 2 /cmd_vel yayınla
    auto twist = geometry_msgs::msg::Twist();
    twist.linear.x = (throttle_pwm - 1500) * 0.005;
    twist.angular.z = -1.0 * (steer_pwm - 1500) * 0.005;
    pub_cmd_vel_->publish(twist);

    // Durum yayını
    std::ostringstream oss;
    oss << "C++ [WP " << (current_wp_idx_ + 1) << "/" << waypoints_.size() << "] "
        << target.name << " | Mesafe: " << std::fixed << std::setprecision(2) << dist << "m"
        << " | Sapma: " << std::setprecision(1) << (heading_error * 180.0 / M_PI) << "°"
        << " | Gaz: " << throttle_pwm << " | Yön: " << steer_pwm;
    auto status_msg = std_msgs::msg::String();
    status_msg.data = oss.str();
    pub_status_->publish(status_msg);
}

void RoverNavigator::stop() {
    mav_.stop();
    if (rclcpp::ok() && pub_cmd_vel_) {
        pub_cmd_vel_->publish(geometry_msgs::msg::Twist());
    }
}

void RoverNavigator::publish_markers() {
    if (waypoints_.empty()) return;

    visualization_msgs::msg::MarkerArray array;

    // Noktalar
    visualization_msgs::msg::Marker pts;
    pts.header.frame_id = "odom";
    pts.header.stamp = this->now();
    pts.ns = "cpp_waypoints";
    pts.id = 0;
    pts.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    pts.action = visualization_msgs::msg::Marker::ADD;
    pts.scale.x = 0.8;
    pts.scale.y = 0.8;
    pts.scale.z = 0.8;

    // Rota Çizgisi
    visualization_msgs::msg::Marker line;
    line.header.frame_id = "odom";
    line.header.stamp = this->now();
    line.ns = "cpp_route";
    line.id = 1;
    line.type = visualization_msgs::msg::Marker::LINE_STRIP;
    line.action = visualization_msgs::msg::Marker::ADD;
    line.scale.x = 0.15;
    line.color.r = 0.2f;
    line.color.g = 0.8f;
    line.color.b = 0.9f;
    line.color.a = 0.8f;

    for (size_t i = 0; i < waypoints_.size(); ++i) {
        geometry_msgs::msg::Point p;
        p.x = waypoints_[i].x;
        p.y = waypoints_[i].y;
        p.z = 0.3;
        pts.points.push_back(p);
        line.points.push_back(p);

        std_msgs::msg::ColorRGBA col;
        if (i < current_wp_idx_) {
            col.r = 0.5f; col.g = 0.5f; col.b = 0.5f; col.a = 0.5f;
        } else if (i == current_wp_idx_) {
            col.r = 1.0f; col.g = 0.0f; col.b = 0.0f; col.a = 1.0f; // Kırmızı aktif
        } else {
            col.r = 0.0f; col.g = 1.0f; col.b = 0.3f; col.a = 0.9f; // Yeşil gelecek
        }
        pts.colors.push_back(col);
    }

    if (loop_mode_ && waypoints_.size() > 1) {
        geometry_msgs::msg::Point p0;
        p0.x = waypoints_[0].x;
        p0.y = waypoints_[0].y;
        p0.z = 0.3;
        line.points.push_back(p0);
    }

    array.markers.push_back(pts);
    array.markers.push_back(line);
    pub_markers_->publish(array);
}

} // namespace rover_nav

