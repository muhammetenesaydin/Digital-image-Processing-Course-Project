#include <memory>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/string.hpp"

#include "mtc_ugv_control/mavlink_driver.hpp"
#include "mtc_ugv_navigation/costmap.hpp"
#include "mtc_ugv_navigation/slam_map.hpp"

using namespace std::chrono_literals;

namespace mtc_ugv_navigation {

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
        slam_map_ = std::make_unique<SlamMap>(600, 600, 0.1f);

        if (!mav_.init(mav_port_)) {
            RCLCPP_WARN(this->get_logger(), "MAVLink 14551 portuna baglanilamadi! Yalnizca /cmd_vel yayinlanacak.");
        } else {
            RCLCPP_INFO(this->get_logger(), "MAVLink UDP dinleyici portu acildi: %d", mav_port_);
        }

        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odometry", 10,
            std::bind(&WaypointFollowerNode::odom_callback, this, std::placeholders::_1));

        sub_scan_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10,
            std::bind(&WaypointFollowerNode::scan_callback, this, std::placeholders::_1));

        sub_goal_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10,
            std::bind(&WaypointFollowerNode::goal_callback, this, std::placeholders::_1));

        pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        pub_slam_map_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);
        pub_costmap_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap/local_grid", 10);
        pub_costmap_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/costmap/markers", 10);
        pub_wp_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/nav/waypoints_marker", 10);
        pub_debug_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/nav/avoidance_debug", 10);
        pub_status_ = this->create_publisher<std_msgs::msg::String>("/nav/status", 10);

        timer_control_ = this->create_wall_timer(
            50ms, std::bind(&WaypointFollowerNode::control_loop, this));
        timer_markers_ = this->create_wall_timer(
            1000ms, std::bind(&WaypointFollowerNode::publish_markers, this));

        RCLCPP_INFO(this->get_logger(), "==================================================");
        RCLCPP_INFO(this->get_logger(), "  [MTC UGV] Waypoint Seyrusefer & Hector SLAM Dugumu");
        RCLCPP_INFO(this->get_logger(), "  Simulasyondaki Araci Kontrol Etmeye Hazir!       ");
        RCLCPP_INFO(this->get_logger(), "==================================================");
    }

    ~WaypointFollowerNode() override {
        mav_.stop();
    }

private:
    void init_parameters() {
        this->declare_parameter<std::string>("waypoint_file", "/home/ros/algo/config/aracparkur1_waypoints.csv");
        this->declare_parameter<int>("mav_port", 14551);
        this->declare_parameter<double>("acceptance_radius", 1.5);
        this->declare_parameter<double>("max_speed", 1.5);
        this->declare_parameter<int>("cruise_throttle_pwm", 1585);
        this->declare_parameter<int>("min_throttle_pwm", 1530);
        this->declare_parameter<double>("kp_steer", 220.0);
        this->declare_parameter<double>("kd_steer", 35.0);
        this->declare_parameter<double>("obstacle_detect_dist", 3.2);
        this->declare_parameter<double>("obstacle_critical_dist", 1.15);

        waypoint_file_ = this->get_parameter("waypoint_file").as_string();
        mav_port_ = this->get_parameter("mav_port").as_int();
        acceptance_radius_ = this->get_parameter("acceptance_radius").as_double();
        max_speed_ = this->get_parameter("max_speed").as_double();
        cruise_pwm_ = this->get_parameter("cruise_throttle_pwm").as_int();
        min_pwm_ = this->get_parameter("min_throttle_pwm").as_int();
        kp_steer_ = this->get_parameter("kp_steer").as_double();
        kd_steer_ = this->get_parameter("kd_steer").as_double();
        obstacle_detect_dist_ = this->get_parameter("obstacle_detect_dist").as_double();
        obstacle_critical_dist_ = this->get_parameter("obstacle_critical_dist").as_double();
    }

    void load_waypoints() {
        waypoints_.clear();
        std::ifstream file(waypoint_file_);
        if (!file.is_open()) {
            RCLCPP_WARN(this->get_logger(), "Waypoint dosyasi acilamadi: %s. Varsayilan tek hedef eklendi.", waypoint_file_.c_str());
            Waypoint wp;
            wp.x = 10.0; wp.y = 0.0; wp.speed = 1.0; wp.radius = 1.5; wp.name = "VARSAYILAN_1";
            waypoints_.push_back(wp);
            return;
        }

        std::string line;
        while (std::getline(file, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::stringstream ss(line);
            std::string token;
            std::vector<std::string> row;
            while (std::getline(ss, token, ',')) {
                row.push_back(token);
            }
            if (row.size() >= 2) {
                try {
                    Waypoint wp;
                    wp.x = std::stod(row[0]);
                    wp.y = std::stod(row[1]);
                    wp.speed = (row.size() > 2) ? std::stod(row[2]) : 1.2;
                    wp.radius = (row.size() > 3) ? std::stod(row[3]) : acceptance_radius_;
                    wp.name = (row.size() > 4) ? row[4] : ("WP_" + std::to_string(waypoints_.size() + 1));
                    waypoints_.push_back(wp);
                } catch (...) {
                    continue;
                }
            }
        }
        RCLCPP_INFO(this->get_logger(), "%zu adet waypoint yuklendi: %s", waypoints_.size(), waypoint_file_.c_str());
    }

    bool ensure_mavlink_ready() {
        if (mav_ready_) return true;

        if (!mav_.is_connected()) {
            if (!mav_.init(mav_port_)) return false;
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                             "MAVLink heartbeat bekleniyor (Port %d)...", mav_port_);
        if (!mav_.wait_for_heartbeat(500)) return false;

        RCLCPP_INFO(this->get_logger(), "MAVLink baglandi! Guvenlik kontrolleri atlaniyor ve Manuel mod ayarlaniyor...");
        mav_.set_param("ARMING_SKIPCHK", -1.0f, 6);
        std::this_thread::sleep_for(100ms);

        mav_.set_mode_manual();
        std::this_thread::sleep_for(100ms);

        for (int i = 0; i < 5; ++i) {
            mav_.arm(true);
            std::this_thread::sleep_for(300ms);
            if (mav_.is_armed()) break;
        }

        mav_ready_ = true;
        RCLCPP_INFO(this->get_logger(), ">> [MTC UGV] Rover ARM EDILDI ve suruse basladi! <<");
        return true;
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
        RCLCPP_INFO(this->get_logger(), "RViz'den yeni hedef alindi: X=%.2f, Y=%.2f", wp.x, wp.y);
    }

    void update_costmap_and_slam() {
        if (!costmap_ || !slam_map_ || !last_scan_) return;

        costmap_->clear();

        float angle = last_scan_->angle_min;
        for (size_t i = 0; i < last_scan_->ranges.size(); ++i) {
            float r = last_scan_->ranges[i];
            if (std::isfinite(r) && r > 0.15f && r < last_scan_->range_max) {
                float ox = r * std::cos(angle);
                float oy = r * std::sin(angle);

                bool in_robot = (ox >= -0.45 && ox <= 0.45) && (oy >= -0.30 && oy <= 0.30);
                if (!in_robot) {
                    costmap_->set_obstacle(ox, oy, 100);
                }
            }
            angle += last_scan_->angle_increment;
        }

        slam_map_->update_scan(current_x_, current_y_, current_yaw_, last_scan_);
        costmap_->inflate(0.40f);

        auto now = this->get_clock()->now();
        pub_slam_map_->publish(slam_map_->to_ros_msg("odom", now));
        pub_costmap_->publish(costmap_->to_ros_msg("base_link", now));
        if (pub_costmap_markers_->get_subscription_count() > 0) {
            pub_costmap_markers_->publish(costmap_->to_marker_msg("base_link", now));
        }
    }

    void control_loop() {
        if (!odom_received_) return;
        if (!ensure_mavlink_ready()) return;

        update_costmap_and_slam();

        if (mission_completed_ || waypoints_.empty() || current_wp_idx_ >= waypoints_.size()) {
            stop_vehicle();
            return;
        }

        const auto& target_wp = waypoints_[current_wp_idx_];
        double dx = target_wp.x - current_x_;
        double dy = target_wp.y - current_y_;
        double dist_to_target = std::hypot(dx, dy);

        if (dist_to_target <= target_wp.radius) {
            RCLCPP_INFO(this->get_logger(), "[HEDEFE ULASILDI] %s (Mesafe: %.2fm)", target_wp.name.c_str(), dist_to_target);
            current_wp_idx_++;
            if (current_wp_idx_ >= waypoints_.size()) {
                RCLCPP_INFO(this->get_logger(), "==================================================");
                RCLCPP_INFO(this->get_logger(), "  TEBRIKLER! Tum Waypointler Basariyla Tamamlandi!");
                RCLCPP_INFO(this->get_logger(), "==================================================");
                mission_completed_ = true;
                stop_vehicle();
                return;
            }
        }

        double target_heading = std::atan2(dy, dx);
        double heading_err = normalize_angle(target_heading - current_yaw_);

        double avoid_angle = 0.0;
        double min_front_dist = 999.0;
        bool obstacle_in_path = evaluate_obstacle_field(min_front_dist, avoid_angle);

        int steer_pwm = 1500;
        int throttle_pwm = 1500;

        if (min_front_dist < obstacle_critical_dist_) {
            throttle_pwm = 1435;
            steer_pwm = (locked_escape_dir_ == 1) ? 1200 : 1800;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 800,
                                 "[KRITIK ENGEL] Mesafe: %.2fm! Geri Vitesle Uzaklasiliyor (PWM=%d)",
                                 min_front_dist, steer_pwm);
        } else if (obstacle_in_path) {
            double final_heading = normalize_angle(target_heading + avoid_angle);
            double effective_err = normalize_angle(final_heading - current_yaw_);
            double d_err = effective_err - last_heading_err_;
            last_heading_err_ = effective_err;

            double steer_offset = -1.0 * (kp_steer_ * effective_err + kd_steer_ * d_err);
            steer_pwm = static_cast<int>(1500.0 + steer_offset);
            steer_pwm = std::max(1100, std::min(1900, steer_pwm));

            if (min_front_dist < 2.0) {
                throttle_pwm = min_pwm_;
            } else {
                throttle_pwm = min_pwm_ + 25;
            }
        } else {
            locked_escape_dir_ = 0;
            double d_err = heading_err - last_heading_err_;
            last_heading_err_ = heading_err;

            double steer_offset = -1.0 * (kp_steer_ * heading_err + kd_steer_ * d_err);
            steer_pwm = static_cast<int>(1500.0 + steer_offset);
            steer_pwm = std::max(1100, std::min(1900, steer_pwm));

            double heading_penalty = std::max(0.3, std::cos(heading_err));
            throttle_pwm = static_cast<int>(min_pwm_ + ((cruise_pwm_ - min_pwm_) * heading_penalty));
        }

        mav_.send_rc_override(static_cast<uint16_t>(steer_pwm), static_cast<uint16_t>(throttle_pwm));

        geometry_msgs::msg::Twist twist;
        twist.linear.x = (throttle_pwm - 1500) * 0.005;
        twist.angular.z = -1.0 * (steer_pwm - 1500) * 0.005;
        pub_cmd_vel_->publish(twist);

        std_msgs::msg::String status_msg;
        status_msg.data = "Hedef: " + target_wp.name + " | Kalan: " + std::to_string(dist_to_target) + "m";
        pub_status_->publish(status_msg);
    }

    bool evaluate_obstacle_field(double& min_front_dist, double& avoid_angle) {
        min_front_dist = 999.0;
        avoid_angle = 0.0;
        if (!last_scan_) return false;

        double left_min = 999.0;
        double right_min = 999.0;

        float angle = last_scan_->angle_min;
        for (size_t i = 0; i < last_scan_->ranges.size(); ++i) {
            float r = last_scan_->ranges[i];
            if (std::isfinite(r) && r > 0.15f && r < 10.0f) {
                float ox = r * std::cos(angle);
                float oy = r * std::sin(angle);

                bool in_robot = (ox >= -0.45 && ox <= 0.45) && (oy >= -0.30 && oy <= 0.30);
                if (!in_robot && ox > 0.0) {
                    double deg = angle * 180.0 / M_PI;
                    if (std::abs(deg) <= 35.0) {
                        if (r < min_front_dist) min_front_dist = r;
                    } else if (deg > 35.0 && deg <= 85.0) {
                        if (r < left_min) left_min = r;
                    } else if (deg < -35.0 && deg >= -85.0) {
                        if (r < right_min) right_min = r;
                    }
                }
            }
            angle += last_scan_->angle_increment;
        }

        if (min_front_dist < obstacle_detect_dist_) {
            if (locked_escape_dir_ == 0) {
                locked_escape_dir_ = (left_min >= right_min) ? 1 : -1;
            }
            double push_strength = 1.0 - (min_front_dist / obstacle_detect_dist_);
            avoid_angle = (locked_escape_dir_ == 1) ? (push_strength * 1.2) : (-push_strength * 1.2);
            return true;
        }

        locked_escape_dir_ = 0;
        return false;
    }

    void stop_vehicle() {
        mav_.send_rc_override(1500, 1500);
        geometry_msgs::msg::Twist twist;
        pub_cmd_vel_->publish(twist);
    }

    static double normalize_angle(double angle) {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    void publish_markers() {
        if (waypoints_.empty()) return;

        visualization_msgs::msg::MarkerArray marker_array;
        for (size_t i = 0; i < waypoints_.size(); ++i) {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "odom";
            marker.header.stamp = this->get_clock()->now();
            marker.ns = "waypoints";
            marker.id = static_cast<int>(i);
            marker.type = visualization_msgs::msg::Marker::SPHERE;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.pose.position.x = waypoints_[i].x;
            marker.pose.position.y = waypoints_[i].y;
            marker.pose.position.z = 0.2;
            marker.scale.x = 0.6;
            marker.scale.y = 0.6;
            marker.scale.z = 0.6;

            if (i < current_wp_idx_) {
                marker.color.g = 1.0f; marker.color.a = 0.5f;
            } else if (i == current_wp_idx_) {
                marker.color.r = 1.0f; marker.color.g = 1.0f; marker.color.a = 1.0f;
            } else {
                marker.color.r = 0.2f; marker.color.g = 0.5f; marker.color.b = 1.0f; marker.color.a = 0.7f;
            }
            marker_array.markers.push_back(marker);
        }
        pub_wp_markers_->publish(marker_array);
    }

    std::string waypoint_file_;
    int mav_port_{14551};
    double acceptance_radius_{1.5};
    double max_speed_{1.5};
    int cruise_pwm_{1585};
    int min_pwm_{1530};
    double kp_steer_{220.0};
    double kd_steer_{35.0};
    double obstacle_detect_dist_{3.2};
    double obstacle_critical_dist_{1.15};

    std::vector<Waypoint> waypoints_;
    size_t current_wp_idx_{0};
    bool mission_completed_{false};
    bool odom_received_{false};
    double last_heading_err_{0.0};
    int locked_escape_dir_{0};

    double current_x_{0.0};
    double current_y_{0.0};
    double current_yaw_{0.0};

    std::unique_ptr<Costmap> costmap_;
    std::unique_ptr<SlamMap> slam_map_;
    sensor_msgs::msg::LaserScan::ConstSharedPtr last_scan_;
    mtc_ugv_control::MavlinkDriver mav_;
    bool mav_ready_{false};

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_slam_map_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_costmap_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_costmap_markers_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_wp_markers_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_debug_markers_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;

    rclcpp::TimerBase::SharedPtr timer_control_;
    rclcpp::TimerBase::SharedPtr timer_markers_;
};

} // namespace mtc_ugv_navigation

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<mtc_ugv_navigation::WaypointFollowerNode>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
