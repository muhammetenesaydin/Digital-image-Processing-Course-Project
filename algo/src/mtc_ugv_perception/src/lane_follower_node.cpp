#include <memory>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>
#include <algorithm>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/string.hpp"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include "mtc_ugv_control/mavlink_driver.hpp"
#include "mtc_ugv_navigation/slam_map.hpp"
#include "mtc_ugv_navigation/costmap.hpp"

using namespace std::chrono_literals;

namespace mtc_ugv_perception {

/**
 * @file lane_follower_node.cpp
 * @brief Kamera ile şerit tespiti (Beyaz & Sarı) ve takibi yapan,
 *        LiDAR ile engellerden kaçan ve Hector SLAM ile /map üreten Otonom Sürüş Düğümü.
 *        Waypoint gerektirmez; pist sınırlarını ZED/kamera ile takip eder.
 */
class LaneFollowerNode : public rclcpp::Node {
public:
    explicit LaneFollowerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Node("lane_follower_node", options) {
        
        init_parameters();

        costmap_ = std::make_unique<mtc_ugv_navigation::Costmap>(160, 160, 0.1f);
        slam_map_ = std::make_unique<mtc_ugv_navigation::SlamMap>(600, 600, 0.1f);

        // MAVLink Otopilot Bağlantısı (ArduPilot SITL 14551 portu)
        if (!mav_.init(mav_port_)) {
            RCLCPP_WARN(this->get_logger(), "MAVLink 14551 portuna baglanilamadi! Yalnizca /cmd_vel kullanilacak.");
        } else {
            RCLCPP_INFO(this->get_logger(), "MAVLink UDP dinleyici portu acildi: %d", mav_port_);
        }

        // Abonelikler
        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odometry", 10,
            std::bind(&LaneFollowerNode::odom_callback, this, std::placeholders::_1));

        sub_scan_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10,
            std::bind(&LaneFollowerNode::scan_callback, this, std::placeholders::_1));

        sub_img_ = this->create_subscription<sensor_msgs::msg::Image>(
            camera_topic_, 1,
            std::bind(&LaneFollowerNode::image_callback, this, std::placeholders::_1));

        // Yayıncılar
        pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        pub_slam_map_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);
        pub_costmap_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/costmap/markers", 10);
        pub_debug_img_ = this->create_publisher<sensor_msgs::msg::Image>("/perception/lane_debug", 1);
        pub_status_ = this->create_publisher<std_msgs::msg::String>("/nav/status", 10);

        // 20 Hz Kontrol Döngüsü
        timer_control_ = this->create_wall_timer(
            50ms, std::bind(&LaneFollowerNode::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "==================================================");
        RCLCPP_INFO(this->get_logger(), "  [MTC UGV] Waypointsiz Serit Takip Dugumu Aktif! ");
        RCLCPP_INFO(this->get_logger(), "  Kamera: %s | Lidar: /scan                       ", camera_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "  Harita: Hector SLAM /map | Engel: /costmap/...  ");
        RCLCPP_INFO(this->get_logger(), "==================================================");
    }

    ~LaneFollowerNode() override {
        mav_.stop();
    }

private:
    void init_parameters() {
        this->declare_parameter<std::string>("camera_topic", "/camera/image_raw");
        this->declare_parameter<int>("mav_port", 14551);
        this->declare_parameter<int>("cruise_throttle_pwm", 1580);
        this->declare_parameter<int>("min_throttle_pwm", 1530);
        this->declare_parameter<double>("kp_lane", 250.0);
        this->declare_parameter<double>("kd_lane", 45.0);
        this->declare_parameter<double>("obstacle_safety_dist", 3.2);
        this->declare_parameter<double>("obstacle_stop_dist", 1.15);

        camera_topic_ = this->get_parameter("camera_topic").as_string();
        mav_port_ = this->get_parameter("mav_port").as_int();
        cruise_pwm_ = this->get_parameter("cruise_throttle_pwm").as_int();
        min_pwm_ = this->get_parameter("min_throttle_pwm").as_int();
        kp_lane_ = this->get_parameter("kp_lane").as_double();
        kd_lane_ = this->get_parameter("kd_lane").as_double();
        obstacle_safety_dist_ = this->get_parameter("obstacle_safety_dist").as_double();
        obstacle_stop_dist_ = this->get_parameter("obstacle_stop_dist").as_double();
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
        mav_.set_param("ARMING_SKIPCHK", -1.0f, 6 /* MAV_PARAM_TYPE_INT32 */);
        std::this_thread::sleep_for(100ms);

        mav_.set_mode_manual();
        std::this_thread::sleep_for(100ms);

        for (int i = 0; i < 5; ++i) {
            mav_.arm(true);
            std::this_thread::sleep_for(300ms);
            if (mav_.is_armed()) break;
        }

        mav_ready_ = true;
        RCLCPP_INFO(this->get_logger(), ">> [MTC UGV] Rover ARM EDILDI! Serit takibi basliyor. <<");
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
        if (!costmap_ || !slam_map_) return;

        costmap_->clear();

        float angle = msg->angle_min;
        for (size_t i = 0; i < msg->ranges.size(); ++i) {
            float r = msg->ranges[i];
            if (std::isfinite(r) && r > 0.15f && r < msg->range_max) {
                float ox = r * std::cos(angle);
                float oy = r * std::sin(angle);

                // Robot gövdesi içindeki yansımaları filtrele
                bool in_robot = (ox >= -0.45 && ox <= 0.45) && (oy >= -0.30 && oy <= 0.30);
                if (!in_robot) {
                    costmap_->set_obstacle(ox, oy, 100);
                }
            }
            angle += msg->angle_increment;
        }

        // 1. Kalıcı Hector SLAM haritasını güncelle (Odom referansında)
        if (odom_received_) {
            slam_map_->update_scan(current_x_, current_y_, current_yaw_, msg);
        }

        // 2. Güvenlik Şişirmesi (Inflation)
        costmap_->inflate(0.40f);

        // 3. Haritaları ve 3D Görselleştirmeleri yayınla
        auto now = this->get_clock()->now();
        pub_slam_map_->publish(slam_map_->to_ros_msg("odom", now));

        if (pub_costmap_markers_->get_subscription_count() > 0) {
            pub_costmap_markers_->publish(costmap_->to_marker_msg("base_link", now));
        }
    }

    void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "cv_bridge hatasi: %s", e.what());
            return;
        }

        cv::Mat frame = cv_ptr->image;
        int img_h = frame.rows;
        int img_w = frame.cols;

        // 1. ROI (Zemin Alanı): Alt %50'lik bölge
        int roi_y = static_cast<int>(img_h * 0.48);
        cv::Rect roi_rect(0, roi_y, img_w, img_h - roi_y);
        cv::Mat roi = frame(roi_rect);

        // 2. HSV Renk Filtreleme
        cv::Mat hsv;
        cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);

        // Beyaz Şerit Maskesi (Düşük doygunluk, yüksek parlaklık)
        cv::Mat white_mask;
        cv::inRange(hsv, cv::Scalar(0, 0, 180), cv::Scalar(180, 50, 255), white_mask);

        // Sarı Şerit Maskesi (H: 15-38, S: 70-255, V: 80-255)
        cv::Mat yellow_mask;
        cv::inRange(hsv, cv::Scalar(15, 70, 80), cv::Scalar(38, 255, 255), yellow_mask);

        cv::Mat lane_mask;
        cv::bitwise_or(white_mask, yellow_mask, lane_mask);

        // Gürültü temizleme (Opening)
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
        cv::morphologyEx(lane_mask, lane_mask, cv::MORPH_OPEN, kernel);

        // 3. Şerit Merkezini ve Yol Sapmasını Bulma
        int check_y = static_cast<int>(roi.rows * 0.60);
        cv::Rect scan_strip(0, check_y, img_w, static_cast<int>(roi.rows * 0.35));
        cv::Mat strip = lane_mask(scan_strip);

        // Sol yarı ve sağ yarıdaki şerit kütle merkezleri
        int half_w = img_w / 2;
        cv::Mat left_strip = strip(cv::Rect(0, 0, half_w, strip.rows));
        cv::Mat right_strip = strip(cv::Rect(half_w, 0, half_w, strip.rows));

        cv::Moments m_left = cv::moments(left_strip, true);
        cv::Moments m_right = cv::moments(right_strip, true);

        double left_cx = -1.0;
        double right_cx = -1.0;

        if (m_left.m00 > 100) {
            left_cx = m_left.m10 / m_left.m00;
        }
        if (m_right.m00 > 100) {
            right_cx = half_w + (m_right.m10 / m_right.m00);
        }

        double target_lane_center = half_w;
        double default_lane_width = img_w * 0.55;

        if (left_cx >= 0 && right_cx >= 0) {
            target_lane_center = (left_cx + right_cx) / 2.0;
            lane_detected_ = true;
        } else if (left_cx >= 0) {
            target_lane_center = left_cx + (default_lane_width / 2.0);
            lane_detected_ = true;
        } else if (right_cx >= 0) {
            target_lane_center = right_cx - (default_lane_width / 2.0);
            lane_detected_ = true;
        } else {
            lane_detected_ = false;
        }

        // Sapma Hatası: [-1.0 (tam solda) ... +1.0 (tam sağda)]
        if (lane_detected_) {
            raw_lane_error_ = (target_lane_center - half_w) / (half_w * 1.0);
            raw_lane_error_ = std::max(-1.0, std::min(1.0, raw_lane_error_));
        }

        // 4. Debug Görüntüsü Oluşturma
        if (pub_debug_img_->get_subscription_count() > 0) {
            cv::Mat debug_view;
            frame.copyTo(debug_view);

            cv::Mat color_overlay = cv::Mat::zeros(roi.size(), CV_8UC3);
            color_overlay.setTo(cv::Scalar(0, 255, 0), lane_mask);
            cv::addWeighted(roi, 0.7, color_overlay, 0.5, 0.0, roi);

            int view_y = roi_y + check_y + (strip.rows / 2);
            cv::line(debug_view, cv::Point(half_w, roi_y), cv::Point(half_w, img_h), cv::Scalar(0, 255, 255), 2);
            cv::circle(debug_view, cv::Point(static_cast<int>(target_lane_center), view_y), 8, cv::Scalar(255, 0, 0), -1);
            
            std::string status_txt = lane_detected_ ? "SERIT TESPIT EDILDI" : "SERIT ARANIYOR...";
            cv::putText(debug_view, status_txt, cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                        lane_detected_ ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 2);

            cv_bridge::CvImage out_bridge;
            out_bridge.header = msg->header;
            out_bridge.encoding = sensor_msgs::image_encodings::BGR8;
            out_bridge.image = debug_view;
            pub_debug_img_->publish(*out_bridge.toImageMsg());
        }
    }

    void process_lidar_avoidance(double& min_front_dist, double& avoid_bias) {
        min_front_dist = 999.0;
        avoid_bias = 0.0;

        if (!last_scan_) return;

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
                    } else if (deg > 35.0 && deg <= 80.0) {
                        if (r < left_min) left_min = r;
                    } else if (deg < -35.0 && deg >= -80.0) {
                        if (r < right_min) right_min = r;
                    }
                }
            }
            angle += last_scan_->angle_increment;
        }

        if (min_front_dist < obstacle_safety_dist_) {
            if (locked_avoid_dir_ == 0) {
                locked_avoid_dir_ = (left_min >= right_min) ? 1 : -1;
            }
            avoid_bias = (locked_avoid_dir_ == 1) ? 0.85 : -0.85;
        } else {
            locked_avoid_dir_ = 0;
        }
    }

    void control_loop() {
        if (!ensure_mavlink_ready()) return;

        double min_front_dist = 999.0;
        double avoid_bias = 0.0;
        process_lidar_avoidance(min_front_dist, avoid_bias);

        int steer_pwm = 1500;
        int throttle_pwm = 1500;

        if (min_front_dist < obstacle_stop_dist_) {
            throttle_pwm = 1435;
            steer_pwm = (locked_avoid_dir_ == 1) ? 1200 : 1800;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 800,
                                 "[ENGEL COK YAKIN] Mesafe: %.2fm - Geri Vitesle Uzaklasiliyor (PWM=%d)",
                                 min_front_dist, steer_pwm);
        } else if (min_front_dist < 1.85) {
            throttle_pwm = 1530;
            steer_pwm = (locked_avoid_dir_ == 1) ? 1150 : 1850;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 800,
                                 "[ENGELDEN KACIS] Mesafe: %.2fm - Donus Yapiliyor (PWM=%d)",
                                 min_front_dist, steer_pwm);
        } else {
            double d_err = raw_lane_error_ - last_error_;
            last_error_ = raw_lane_error_;

            double total_err = raw_lane_error_ + avoid_bias;
            double steer_offset = -1.0 * (kp_lane_ * total_err + kd_lane_ * d_err);
            steer_pwm = static_cast<int>(1500.0 + steer_offset);
            steer_pwm = std::max(1100, std::min(1900, steer_pwm));

            if (min_front_dist < obstacle_safety_dist_) {
                throttle_pwm = min_pwm_ + 10;
            } else {
                double curve_penalty = std::max(0.4, 1.0 - std::abs(raw_lane_error_));
                throttle_pwm = static_cast<int>(min_pwm_ + ((cruise_pwm_ - min_pwm_) * curve_penalty));
            }
        }

        mav_.send_rc_override(static_cast<uint16_t>(steer_pwm), static_cast<uint16_t>(throttle_pwm));

        geometry_msgs::msg::Twist twist;
        twist.linear.x = (throttle_pwm - 1500) * 0.005;
        twist.angular.z = -1.0 * (steer_pwm - 1500) * 0.005;
        pub_cmd_vel_->publish(twist);

        std_msgs::msg::String status;
        status.data = "Serit Takip | Gaz: " + std::to_string(throttle_pwm) + " | Yon: " + std::to_string(steer_pwm);
        pub_status_->publish(status);
    }

    std::string camera_topic_;
    int mav_port_{14551};
    int cruise_pwm_{1580};
    int min_pwm_{1530};
    double kp_lane_{250.0};
    double kd_lane_{45.0};
    double obstacle_safety_dist_{3.2};
    double obstacle_stop_dist_{1.15};

    bool lane_detected_{false};
    double raw_lane_error_{0.0};
    double last_error_{0.0};
    int locked_avoid_dir_{0};

    double current_x_{0.0};
    double current_y_{0.0};
    double current_yaw_{0.0};
    bool odom_received_{false};

    mtc_ugv_control::MavlinkDriver mav_;
    bool mav_ready_{false};
    std::unique_ptr<mtc_ugv_navigation::Costmap> costmap_;
    std::unique_ptr<mtc_ugv_navigation::SlamMap> slam_map_;
    sensor_msgs::msg::LaserScan::ConstSharedPtr last_scan_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_img_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_slam_map_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_costmap_markers_;

    rclcpp::TimerBase::SharedPtr timer_control_;
};

} // namespace mtc_ugv_perception

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<mtc_ugv_perception::LaneFollowerNode>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

