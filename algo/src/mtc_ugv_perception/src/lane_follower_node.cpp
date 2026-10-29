#include <memory>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>
#include <algorithm>
#include <thread>
#include <mutex>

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
#include "mtc_ugv_perception/lane_perception.hpp"

using namespace std::chrono_literals;

namespace mtc_ugv_perception {

/**
 * @file lane_follower_node.cpp
 * @brief LiDAR ve ZED Kamera verilerini TEK BİR ORTAK HARİTADA (Occupancy Grid / SLAM) birleştiren
 *        ve Yapay Potansiyel Alanlar (APF - Artificial Potential Fields) ile otonom seyrüsefer yapan düğüm.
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
            RCLCPP_WARN(this->get_logger(), "MAVLink %d portuna baglanilamadi! Yalnizca /cmd_vel kullanilacak.", mav_port_);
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

        // Yayıncılar: Tek Birleşik Harita, RViz Görselleştirme ve Kontrol
        pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        pub_slam_map_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);
        pub_costmap_grid_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap/local_grid", 10);
        pub_costmap_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/costmap/markers", 10);
        pub_debug_img_ = this->create_publisher<sensor_msgs::msg::Image>("/perception/lane_debug", 1);
        pub_status_ = this->create_publisher<std_msgs::msg::String>("/nav/status", 10);

        // 20 Hz Kontrol Döngüsü
        timer_control_ = this->create_wall_timer(
            50ms, std::bind(&LaneFollowerNode::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "==========================================================");
        RCLCPP_INFO(this->get_logger(), "  [MTC UGV] LIDAR + ZED Kamera Birlesik Harita & APF Aktif!");
        RCLCPP_INFO(this->get_logger(), "  Kamera: %s | LiDAR: /scan", camera_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "  Birlesik Harita : /map (Global SLAM) & /costmap/local_grid");
        RCLCPP_INFO(this->get_logger(), "  Seyrusefer Modu : APF (Yapay Potansiyel Alanlar)");
        RCLCPP_INFO(this->get_logger(), "==========================================================");
    }

    ~LaneFollowerNode() override {
        mav_.stop();
    }

private:
    template <typename T>
    void get_or_declare(const std::string& name, T& val, const T& default_val) {
        if (!this->has_parameter(name)) {
            this->declare_parameter<T>(name, default_val);
        }
        val = this->get_parameter(name).get_value<T>();
    }

    void init_parameters() {
        get_or_declare("camera_topic", camera_topic_, std::string("/camera/image_raw"));
        get_or_declare("mav_port", mav_port_, 14551);

        // Hız Parametreleri
        get_or_declare("cruise_throttle_pwm", cruise_pwm_, 1620);
        get_or_declare("min_throttle_pwm", min_pwm_, 1560);
        get_or_declare("avoid_throttle_pwm", avoid_pwm_, 1580);
        get_or_declare("reverse_throttle_pwm", reverse_pwm_, 1420);

        // Direksiyon Limitleri
        get_or_declare("min_steer_pwm", min_steer_pwm_, 1100);
        get_or_declare("max_steer_pwm", max_steer_pwm_, 1900);

        // Güvenlik & Kaçınma Mesafeleri
        get_or_declare("obstacle_safety_dist", obstacle_safety_dist_, 3.50);
        get_or_declare("obstacle_critical_dist", obstacle_critical_dist_, 1.70);
        get_or_declare("obstacle_stop_dist", obstacle_stop_dist_, 0.95);
        get_or_declare("avoid_steer_left_pwm", avoid_steer_left_pwm_, 1180);
        get_or_declare("avoid_steer_right_pwm", avoid_steer_right_pwm_, 1820);

        // APF (Yapay Potansiyel Alan) Katsayıları
        get_or_declare("apf_k_att", apf_k_att_, 1.50);
        get_or_declare("apf_k_lane", apf_k_lane_, 2.00);
        get_or_declare("apf_k_rep_obs", apf_k_rep_obs_, 2.50);
        get_or_declare("apf_k_rep_lane", apf_k_rep_lane_, 1.50);
        get_or_declare("apf_obs_influence", apf_obs_influence_, 3.50);
        get_or_declare("apf_lane_influence", apf_lane_influence_, 1.80);
        get_or_declare("apf_steer_gain", apf_steer_gain_, 420.0);

        // Kamera & Görüntü İşleme
        get_or_declare("white_val_min", white_val_min_, 170);
        get_or_declare("white_sat_max", white_sat_max_, 60);

        extractor_.white_val_min = white_val_min_;
        extractor_.white_sat_max = white_sat_max_;

        RCLCPP_INFO(this->get_logger(), "--- [YUKLENEN ARAC VE APF KONFIGURASYONU] ---");
        RCLCPP_INFO(this->get_logger(), "  Gaz PWM     : Seyir=%d | Min=%d | Kacinma=%d | Geri=%d",
                    cruise_pwm_, min_pwm_, avoid_pwm_, reverse_pwm_);
        RCLCPP_INFO(this->get_logger(), "  Engel (m)   : Guvenlik=%.2f | Kritik=%.2f | Durma=%.2f",
                    obstacle_safety_dist_, obstacle_critical_dist_, obstacle_stop_dist_);
        RCLCPP_INFO(this->get_logger(), "  APF Kuvvet  : Cekim=%.2f | Serit Cekim=%.2f | Engel Itme=%.2f | Serit Itme=%.2f",
                    apf_k_att_, apf_k_lane_, apf_k_rep_obs_, apf_k_rep_lane_);
        RCLCPP_INFO(this->get_logger(), "  APF Etki    : Engel=%.2fm | Serit=%.2fm | SteerGain=%.1f",
                    apf_obs_influence_, apf_lane_influence_, apf_steer_gain_);
        RCLCPP_INFO(this->get_logger(), "----------------------------------------------");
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

        // Başlangıç nötr komutu
        mav_.send_rc_override(1500, 1500);

        mav_ready_ = true;
        RCLCPP_INFO(this->get_logger(), ">> [MTC UGV] Rover ARM EDILDI! Birlesik Harita & APF Sürüşü basliyor. <<");
        return true;
    }

    void odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;

        const auto& q = msg->pose.pose.orientation;
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        current_yaw_ = std::atan2(siny_cosp, cosy_cosp);
        odom_received_ = true;
    }

    void scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        std::vector<cv::Point2f> current_scan_pts;
        float angle = msg->angle_min;

        for (size_t i = 0; i < msg->ranges.size(); ++i) {
            float r = msg->ranges[i];
            if (std::isfinite(r) && r > 0.15f && r < msg->range_max) {
                float ox = r * std::cos(angle);
                float oy = r * std::sin(angle);

                // Robot gövdesi içindeki yansımaları filtrele
                bool in_robot = (ox >= -0.45 && ox <= 0.45) && (oy >= -0.32 && oy <= 0.32);
                if (!in_robot) {
                    current_scan_pts.emplace_back(ox, oy);
                }
            }
            angle += msg->angle_increment;
        }

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            lidar_pts_ = std::move(current_scan_pts);

            // Hector SLAM haritasını güncelle
            if (odom_received_ && slam_map_) {
                slam_map_->update_scan(current_x_, current_y_, current_yaw_, msg);
            }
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
        if (!cam_configured_) {
            cam_model_.configure(frame.cols, frame.rows, 1.91986);
            cam_configured_ = true;
        }

        // ZED kamerasından şerit çizgilerini (metrik base_link koordinatlarında) çıkar
        LaneObservation obs = extractor_.extract(frame, cam_model_);

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            lane_pts_ = obs.line_pts;
            blob_pts_ = obs.blob_pts;

            // Şerit sınırlarını da SLAM haritasına ekle (Böylece /map hem lidar hem kamera verisini içerir)
            if (odom_received_ && slam_map_) {
                double c = std::cos(current_yaw_), s = std::sin(current_yaw_);
                for (const auto& p : obs.line_pts) {
                    if (p.x <= 6.0f) { // Güvenilir yakın mesafe
                        double wx = current_x_ + c * p.x - s * p.y;
                        double wy = current_y_ + s * p.x + c * p.y;
                        slam_map_->add_world_point(wx, wy, 0.40f);
                    }
                }
            }
        }

        // Debug Görselleştirmesi
        if (pub_debug_img_->get_subscription_count() > 0) {
            cv::Mat debug_view;
            frame.copyTo(debug_view);

            if (!obs.mask.empty()) {
                cv::Mat color_mask = cv::Mat::zeros(frame.size(), CV_8UC3);
                cv::Rect roi_rect(0, obs.row0, frame.cols, frame.rows - obs.row0);
                color_mask(roi_rect).setTo(cv::Scalar(0, 255, 0), obs.mask);
                cv::addWeighted(debug_view, 0.75, color_mask, 0.4, 0.0, debug_view);
            }

            cv::putText(debug_view, "TEK BIRLESIK HARITA + APF OTONOM", cv::Point(20, 35),
                        cv::FONT_HERSHEY_SIMPLEX, 0.75, cv::Scalar(0, 255, 255), 2);
            std::string pts_str = "Serit Noktasi: " + std::to_string(obs.line_pts.size()) +
                                  " | Cukur: " + std::to_string(obs.blob_pts.size());
            cv::putText(debug_view, pts_str, cv::Point(20, 65),
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 1);

            cv_bridge::CvImage out_bridge;
            out_bridge.header = msg->header;
            out_bridge.encoding = sensor_msgs::image_encodings::BGR8;
            out_bridge.image = debug_view;
            pub_debug_img_->publish(*out_bridge.toImageMsg());
        }
    }

    void control_loop() {
        if (!ensure_mavlink_ready()) return;

        std::vector<cv::Point2f> local_lidar;
        std::vector<cv::Point2f> local_lane;
        std::vector<cv::Point2f> local_blob;

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            local_lidar = lidar_pts_;
            local_lane = lane_pts_;
            local_blob = blob_pts_;
        }

        // 1. TEK BİRLEŞİK YEREL HARİTAYI (COSTMAP) OLUŞTUR
        costmap_->clear();

        // 1.a. LiDAR Engellerini Haritaya Ekle (Değer: 100)
        for (const auto& p : local_lidar) {
            costmap_->set_obstacle(p.x, p.y, 100);
        }

        // 1.b. Kamera Şerit Sınırlarını Haritaya Ekle (Değer: 100)
        for (const auto& p : local_lane) {
            costmap_->set_obstacle(p.x, p.y, 100);
        }

        // 1.c. Çukur / Ekstra Zemin Engellerini Haritaya Ekle (Değer: 100)
        for (const auto& p : local_blob) {
            costmap_->set_obstacle(p.x, p.y, 100);
        }

        // 1.d. Güvenlik Şişirmesi (Inflation: Araç yarıçapı kadar tampon)
        costmap_->inflate(0.35f);

        // 1.e. Birleşik Haritaları Yayınla
        auto now = this->get_clock()->now();
        pub_costmap_grid_->publish(costmap_->to_ros_msg("base_link", now));
        pub_slam_map_->publish(slam_map_->to_ros_msg("odom", now));

        if (pub_costmap_markers_->get_subscription_count() > 0) {
            pub_costmap_markers_->publish(costmap_->to_marker_msg("base_link", now));
        }

        // 2. YAPAY POTANSİYEL ALANLAR (APF) HESAPLAMASI
        double f_att_x = apf_k_att_;
        double f_att_y = 0.0;

        // 2.a. Şerit Merkezleme Çekim Kuvveti (Kameradan)
        double left_y_sum = 0.0, right_y_sum = 0.0;
        int left_cnt = 0, right_cnt = 0;

        for (const auto& p : local_lane) {
            if (p.x >= 0.8f && p.x <= 4.5f) {
                if (p.y > 0.25f) {
                    left_y_sum += p.y;
                    ++left_cnt;
                } else if (p.y < -0.25f) {
                    right_y_sum += p.y;
                    ++right_cnt;
                }
            }
        }

        double lane_center_y = 0.0;
        if (left_cnt > 0 && right_cnt > 0) {
            double y_l = left_y_sum / left_cnt;
            double y_r = right_y_sum / right_cnt;
            lane_center_y = (y_l + y_r) / 2.0;
        } else if (left_cnt > 0) {
            double y_l = left_y_sum / left_cnt;
            lane_center_y = y_l - 2.0; // 4m pistte merkeze olan 2m ofset
        } else if (right_cnt > 0) {
            double y_r = right_y_sum / right_cnt;
            lane_center_y = y_r + 2.0;
        }

        f_att_y = apf_k_lane_ * lane_center_y;

        // 2.b. LiDAR Sektör Analizi & Ön Engel Mesafesi
        double min_front_dist = 999.0;
        double left_space = 999.0;
        double right_space = 999.0;

        for (const auto& p : local_lidar) {
            if (p.x <= 0.1f) continue;
            double d = std::hypot(p.x, p.y);

            // Ön koridor (araç genişliği + tolerans: [-0.85m .. +0.85m])
            if (std::abs(p.y) <= 0.85f && p.x < min_front_dist) {
                min_front_dist = p.x;
            }

            // Yan açıklıklar (Kaçış yönünü belirlemek için)
            if (p.y > 0.35f && p.x < 4.0f) {
                if (d < left_space) left_space = d;
            } else if (p.y < -0.35f && p.x < 4.0f) {
                if (d < right_space) right_space = d;
            }
        }

        // Engel Kaçış Yönü Kilitleme (Salınımı ve kararsızlığı önler)
        if (min_front_dist < obstacle_safety_dist_) {
            if (locked_avoid_dir_ == 0.0) {
                locked_avoid_dir_ = (left_space >= right_space) ? 1.0 : -1.0;
            }
        } else {
            locked_avoid_dir_ = 0.0;
        }

        // 2.c. Kararlı Yan Kaçış İtici Kuvveti
        double f_rep_obs_y = 0.0;
        if (min_front_dist < obstacle_safety_dist_) {
            double urgency = (obstacle_safety_dist_ - min_front_dist) / obstacle_safety_dist_; // 0.0 .. 1.0
            f_rep_obs_y = locked_avoid_dir_ * (apf_k_rep_obs_ * (0.8 + 2.5 * urgency));
        }

        // 2.d. Kamera Şerit Sınırlarından İtici Kuvvet (Pist dışına taşmayı engeller)
        double f_rep_lane_y = 0.0;
        for (const auto& p : local_lane) {
            if (p.x <= 0.2f || p.x > 3.5f) continue;
            double d = std::hypot(p.x, p.y);
            if (d < apf_lane_influence_ && d > 0.1) {
                double f_mag_l = apf_k_rep_lane_ * (1.0 / d - 1.0 / apf_lane_influence_) * (1.0 / (d * d));
                f_rep_lane_y += -f_mag_l * (p.y / d);
            }
        }
        // Şerit itmesini sınırla
        f_rep_lane_y = std::max(-3.0, std::min(3.0, f_rep_lane_y));

        // 2.e. Bileşke APF Kuvveti
        double f_total_x = f_att_x;
        double f_total_y = f_att_y + f_rep_obs_y + f_rep_lane_y;

        // Hedef Açısı (Radyan cinsinden, + = SOL, - = SAĞ)
        double theta_target = std::atan2(f_total_y, f_total_x);
        theta_target = std::max(-M_PI / 2.0, std::min(M_PI / 2.0, theta_target));

        // 3. APF KUVVETİNİ DİREKSİYON VE GAZ PWM'İNE ÇEVİRME
        int steer_pwm = 1500;
        int throttle_pwm = 1500;

        // Direksiyon: ArduPilot'ta 1500 altı = SOL (+theta), 1500 üstü = SAĞ (-theta)
        double steer_offset = -1.0 * (apf_steer_gain_ * theta_target);
        steer_pwm = static_cast<int>(1500.0 + steer_offset);
        steer_pwm = std::max(min_steer_pwm_, std::min(max_steer_pwm_, steer_pwm));

        // Gaz ve Acil Durum / Kaçınma Hız Kontrolü
        if (min_front_dist < obstacle_stop_dist_) {
            // Acil Durum: Engele çok yakın, geri vites ile güvenli mesafeye çık
            throttle_pwm = reverse_pwm_;
            steer_pwm = (locked_avoid_dir_ >= 0.0) ? avoid_steer_left_pwm_ : avoid_steer_right_pwm_;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 800,
                                 "[APF ACIL GERI] Mesafe: %.2fm | Gaz: %d | Yon: %d",
                                 min_front_dist, throttle_pwm, steer_pwm);
        } else if (min_front_dist < obstacle_critical_dist_) {
            // Kritik Kaçış Hızı: Skid-steer dönüş torkunu korumak için avoid_pwm_ uygulanır
            throttle_pwm = avoid_pwm_;
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 800,
                                 "[APF KACINMA] Mesafe: %.2fm | F_y=%.2f | Gaz: %d | Yon: %d",
                                 min_front_dist, f_total_y, throttle_pwm, steer_pwm);
        } else {
            // Normal APF Seyir Hızı
            double turn_factor = std::max(0.4, std::cos(theta_target));
            throttle_pwm = static_cast<int>(min_pwm_ + (cruise_pwm_ - min_pwm_) * turn_factor);
        }

        // 4. MAVLink ve ROS Çıktıları
        mav_.send_rc_override(static_cast<uint16_t>(steer_pwm), static_cast<uint16_t>(throttle_pwm));

        geometry_msgs::msg::Twist twist;
        twist.linear.x = (throttle_pwm - 1500) * 0.005;
        twist.angular.z = -1.0 * (steer_pwm - 1500) * 0.005;
        pub_cmd_vel_->publish(twist);

        std_msgs::msg::String status;
        status.data = "[APF] F_y=" + std::to_string(f_total_y).substr(0, 5) + " | Gaz: " +
                      std::to_string(throttle_pwm) + " | Yon: " + std::to_string(steer_pwm) +
                      " | On Engel: " + std::to_string(min_front_dist).substr(0, 4) + "m";
        pub_status_->publish(status);
    }

    std::string camera_topic_;
    int mav_port_{14551};
    int cruise_pwm_{1620};
    int min_pwm_{1560};
    int avoid_pwm_{1580};
    int reverse_pwm_{1420};
    int min_steer_pwm_{1100};
    int max_steer_pwm_{1900};
    int avoid_steer_left_pwm_{1180};
    int avoid_steer_right_pwm_{1820};

    double obstacle_safety_dist_{3.50};
    double obstacle_critical_dist_{1.70};
    double obstacle_stop_dist_{0.95};

    // APF Parametreleri
    double apf_k_att_{1.50};
    double apf_k_lane_{2.00};
    double apf_k_rep_obs_{2.50};
    double apf_k_rep_lane_{1.50};
    double apf_obs_influence_{3.50};
    double apf_lane_influence_{1.80};
    double apf_steer_gain_{420.0};

    double locked_avoid_dir_{0.0};

    int white_val_min_{170};
    int white_sat_max_{60};

    CameraModel cam_model_;
    bool cam_configured_{false};
    LaneExtractor extractor_;

    std::mutex data_mutex_;
    std::vector<cv::Point2f> lidar_pts_;
    std::vector<cv::Point2f> lane_pts_;
    std::vector<cv::Point2f> blob_pts_;

    double current_x_{0.0};
    double current_y_{0.0};
    double current_yaw_{0.0};
    bool odom_received_{false};

    mtc_ugv_control::MavlinkDriver mav_;
    bool mav_ready_{false};
    std::unique_ptr<mtc_ugv_navigation::Costmap> costmap_;
    std::unique_ptr<mtc_ugv_navigation::SlamMap> slam_map_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_img_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_slam_map_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_costmap_grid_;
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
