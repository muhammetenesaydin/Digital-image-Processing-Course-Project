#include <memory>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>
#include <algorithm>
#include <thread>
#include <mutex>
#include <atomic>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/string.hpp"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include "mtc_ugv_control/mavlink_driver.hpp"
#include "mtc_ugv_navigation/slam_map.hpp"
#include "mtc_ugv_navigation/costmap.hpp"
#include "mtc_ugv_navigation/local_planner.hpp"
#include "mtc_ugv_navigation/jev_client.hpp"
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
        slam_map_ = std::make_unique<mtc_ugv_navigation::SlamMap>(800, 800, 0.1f);
        slam_map_->use_scan_matching = false;  // EKF odometrisine kilitli: açısal kayma ve hayalet harita katmanlarını engeller

        // Trajectory Rollout (DWA / Arc Planner) Yerel Yol Planlayıcı
        mtc_ugv_navigation::PlannerParams p;
        p.arc_length = 2.5;        // 2.5m manevra yayı: 4m şerit içinde 0.6 rad/m ile kıvrak kaçınma
        p.ds = 0.15;
        p.s_lookahead = 1.8;
        p.safe_obstacle = 2.2;     // Engellerden yumuşak kaçınma payı
        p.safe_lane = 0.55;        // Şerit sınırından güvenlik payı
        p.k_max = 1.60;            // Engel geçtikten sonra şeride geri dönebilmek için tam manevra kabiliyeti
        p.w_obstacle = 5.0;        // Engelden kaçınma maliyeti baskın
        p.w_heading = 1.0;         // Engelin üstüne zorlamak yerine kaçışa izin ver
        p.w_curv = 0.03;
        planner_ = std::make_unique<mtc_ugv_navigation::LocalPlanner>(160, 0.1f, p);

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

        pub_jev_decision_ = this->create_publisher<std_msgs::msg::String>(jev_topic_, 10);

        if (jev_enabled_) {
            jev_client_.configure(jev_host_, jev_port_, jev_path_, jev_model_);
            jev_stop_.store(false);
            jev_thread_ = std::thread(&LaneFollowerNode::jev_worker_loop, this);
        }

        // Yayıncılar: Tek Birleşik Harita, Planlanan Yol, RViz Görselleştirme ve Kontrol
        pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        pub_slam_map_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);
        pub_costmap_grid_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap/local_grid", 10);
        pub_costmap_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/costmap/markers", 10);
        pub_path_ = this->create_publisher<nav_msgs::msg::Path>("/planned_path", 10);
        pub_debug_img_ = this->create_publisher<sensor_msgs::msg::Image>("/perception/lane_debug", 1);
        pub_status_ = this->create_publisher<std_msgs::msg::String>("/nav/status", 10);

        // 20 Hz Kontrol Döngüsü
        timer_control_ = this->create_wall_timer(
            50ms, std::bind(&LaneFollowerNode::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "==========================================================");
        RCLCPP_INFO(this->get_logger(), "  [MTC UGV] LIDAR + ZED Kamera Birlesik Harita & Trajectory Planner Aktif!");
        RCLCPP_INFO(this->get_logger(), "  Kamera: %s | LiDAR: /scan", camera_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "  Birlesik Harita : /map & /costmap/local_grid");
        RCLCPP_INFO(this->get_logger(), "  Planlanan Rota  : /planned_path (nav_msgs/Path)");
        RCLCPP_INFO(this->get_logger(), "  Seyrusefer Modu : Trajectory Rollout / Arc Planner");
        RCLCPP_INFO(this->get_logger(), "==========================================================");
    }

    ~LaneFollowerNode() override {
        jev_stop_.store(true);
        if (jev_thread_.joinable()) {
            jev_thread_.join();
        }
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

        // Hız Parametreleri (Maksimum 1900'e kadar)
        get_or_declare("cruise_throttle_pwm", cruise_pwm_, 1880);
        get_or_declare("min_throttle_pwm", min_pwm_, 1620);
        get_or_declare("avoid_throttle_pwm", avoid_pwm_, 1700);
        get_or_declare("reverse_throttle_pwm", reverse_pwm_, 1420);

        // Direksiyon Limitleri
        get_or_declare("min_steer_pwm", min_steer_pwm_, 1100);
        get_or_declare("max_steer_pwm", max_steer_pwm_, 1900);

        // Güvenlik & Kaçınma Mesafeleri (Yüksek hızda erken tespit için 5.0m)
        get_or_declare("obstacle_safety_dist", obstacle_safety_dist_, 5.00);
        get_or_declare("obstacle_critical_dist", obstacle_critical_dist_, 2.50);
        get_or_declare("obstacle_stop_dist", obstacle_stop_dist_, 3.00);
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

        // GUIDED mod hız parametreleri (m/s, rad/s)
        get_or_declare("guided_wp_speed", guided_wp_speed_, 1.6);
        get_or_declare("cruise_speed_mps", cruise_speed_, 1.5);
        get_or_declare("min_speed_mps", min_speed_, 0.6);
        get_or_declare("reverse_speed_mps", reverse_speed_, 0.5);
        get_or_declare("pivot_rate_rps", pivot_rate_, 1.0);
        get_or_declare("max_yaw_rate_rps", max_yaw_rate_, 1.0);
        get_or_declare("stop_hold_s", stop_hold_s_, 0.5);

        // Kamera & Görüntü İşleme
        get_or_declare("white_val_min", white_val_min_, 170);
        get_or_declare("white_sat_max", white_sat_max_, 60);

        // Jev AI Taktik Karar Entegrasyonu (Doğrudan C++ HTTP İstemcisi)
        get_or_declare("jev_enabled", jev_enabled_, true);
        get_or_declare("jev_host", jev_host_, std::string("127.0.0.1"));
        get_or_declare("jev_port", jev_port_, 8090);
        get_or_declare("jev_path", jev_path_, std::string("/v1/systemone"));
        get_or_declare("jev_model", jev_model_, std::string("lostargon/Tiny-Jev"));
        get_or_declare("jev_hz", jev_hz_, 4.0);
        get_or_declare("jev_timeout_s", jev_timeout_s_, 2.0);
        get_or_declare("jev_topic", jev_topic_, std::string("/jev/decision"));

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

        RCLCPP_INFO(this->get_logger(), "MAVLink baglandi! GUIDED modda otonom surus icin parametreler ayarlaniyor...");
        mav_.set_param("ARMING_SKIPCHK", -1.0f, 6 /* MAV_PARAM_TYPE_INT32 */);
        std::this_thread::sleep_for(80ms);
        mav_.set_param("WP_SPEED", static_cast<float>(guided_wp_speed_));  // thrust=1 -> bu hiz
        std::this_thread::sleep_for(80ms);
        mav_.set_param("ATC_DECEL_MAX", 6.0f);  // Engel gorunce aninda durmasi icin yuksek fren ivmesi
        std::this_thread::sleep_for(80ms);
        mav_.set_param("ATC_STR_RAT_FF", 0.55f); // Yerinde donuste tam diferansiyel tork uretmesi icin
        std::this_thread::sleep_for(80ms);
        mav_.set_param("ATC_STR_RAT_P", 0.60f);
        std::this_thread::sleep_for(80ms);
        mav_.set_param("ATC_STR_RAT_MAX", 120.0f);
        std::this_thread::sleep_for(80ms);

        // Mod DEGISTIRILMEZ ve arm EDILMEZ: kullanici araci GUIDED'a alinca otonom surus baslar
        mav_ready_ = true;
        RCLCPP_INFO(this->get_logger(), ">> [MTC UGV] Hazir. Araci GUIDED moda alin -> otonom surus baslayacak. <<");
        return true;
    }

    void odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;
        current_speed_ = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);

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

                // Robot gövdesi içindeki yansımaları filtrele (tampon ve tekerlek kenarı payı ile)
                bool in_robot = (ox >= -0.50f && ox <= 0.50f) && (oy >= -0.36f && oy <= 0.36f);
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

            // Şerit sınırlarını yerel hafıza WorldGrid'e ekle (kör nokta takibi için)
            if (odom_received_) {
                std::vector<cv::Point2f> near_l, near_b;
                for (const auto& p : obs.line_pts) {
                    if (p.x - cam_model_.cam_x <= 5.5f) near_l.push_back(p);
                }
                for (const auto& p : obs.blob_pts) {
                    if (p.x - cam_model_.cam_x <= 5.5f) near_b.push_back(p);
                }
                lane_world_.add_points(near_l, current_x_, current_y_, current_yaw_);
                blob_world_.add_points(near_b, current_x_, current_y_, current_yaw_);

                // Tek Birleşik Harita (/map): Yalnızca gerçek yol sınırı çizgilerini kalıcı işle
                // Yol ortasındaki start çizgilerini (blobs) ve |y| < 0.85m merkez noktalarını filtrele
                if (slam_map_) {
                    double c = std::cos(current_yaw_), s = std::sin(current_yaw_);
                    std::vector<mtc_ugv_navigation::SlamMap::Point2D> pts;
                    pts.reserve(near_l.size());
                    for (const auto& p : near_l) {
                        if (std::abs(p.y) >= 0.85f && (p.x - cam_model_.cam_x) <= 5.0f) {
                            double wx = current_x_ + c * p.x - s * p.y;
                            double wy = current_y_ + s * p.x + c * p.y;
                            pts.push_back({wx, wy});
                        }
                    }
                    if (!pts.empty()) {
                        slam_map_->add_lane_points(pts);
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

    struct CorridorRef {
        double target_yaw{0.0};
        double cross_track_err{0.0};
        double nominal_k{0.0};
    };

    static CorridorRef get_corridor_ref(double x, double y, double lat_offset = 0.0) {
        CorridorRef ref;
        double tangent = 0.0;
        if (x >= 19.0 && y <= -9.0) {
            double phi = std::atan2(y - (-9.0), x - 19.0);
            tangent = phi + M_PI / 2.0;
            double r = std::hypot(x - 19.0, y - (-9.0));
            double target_r = 6.0 - lat_offset;
            ref.cross_track_err = target_r - r;
            ref.target_yaw = tangent;
            ref.nominal_k = 1.0 / target_r;
        } else if (x >= 19.0 && y >= 9.0) {
            double phi = std::atan2(y - 9.0, x - 19.0);
            tangent = phi + M_PI / 2.0;
            double r = std::hypot(x - 19.0, y - 9.0);
            double target_r = 6.0 - lat_offset;
            ref.cross_track_err = target_r - r;
            ref.target_yaw = tangent;
            ref.nominal_k = 1.0 / target_r;
        } else if (x <= -19.0 && y >= 9.0) {
            double phi = std::atan2(y - 9.0, x - (-19.0));
            tangent = phi + M_PI / 2.0;
            double r = std::hypot(x - (-19.0), y - 9.0);
            double target_r = 6.0 - lat_offset;
            ref.cross_track_err = target_r - r;
            ref.target_yaw = tangent;
            ref.nominal_k = 1.0 / target_r;
        } else if (x <= -19.0 && y <= -9.0) {
            double phi = std::atan2(y - (-9.0), x - (-19.0));
            tangent = phi + M_PI / 2.0;
            double r = std::hypot(x - (-19.0), y - (-9.0));
            double target_r = 6.0 - lat_offset;
            ref.cross_track_err = target_r - r;
            ref.target_yaw = tangent;
            ref.nominal_k = 1.0 / target_r;
        } else if (y < 0.0 && std::abs(x) < 19.0) {
            double target_y = -15.0 + lat_offset;
            ref.cross_track_err = y - target_y;
            ref.target_yaw = 0.0;
            ref.nominal_k = 0.0;
        } else if (x > 0.0 && std::abs(y) < 9.0) {
            double target_x = 25.0 - lat_offset;
            ref.cross_track_err = target_x - x;
            ref.target_yaw = M_PI / 2.0;
            ref.nominal_k = 0.0;
        } else if (y > 0.0 && std::abs(x) < 19.0) {
            double target_y = 15.0 - lat_offset;
            ref.cross_track_err = target_y - y;
            ref.target_yaw = M_PI;
            ref.nominal_k = 0.0;
        } else {
            double target_x = -25.0 + lat_offset;
            ref.cross_track_err = x - target_x;
            ref.target_yaw = -M_PI / 2.0;
            ref.nominal_k = 0.0;
        }
        ref.target_yaw = std::remainder(ref.target_yaw - std::atan(0.45 * ref.cross_track_err), 2.0 * M_PI);
        return ref;
    }

    void control_loop() {
        if (!ensure_mavlink_ready()) return;

        std::vector<cv::Point2f> local_lidar;
        std::vector<cv::Point2f> local_lane;
        std::vector<cv::Point2f> local_blob;
        cv::Mat lane_mask(160, 160, CV_8UC1, cv::Scalar(0));
        cv::Mat blob_mask(160, 160, CV_8UC1, cv::Scalar(0));
        double cur_x = 0.0, cur_y = 0.0, cur_yaw = 0.0, cur_speed = 0.0;

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            local_lidar = lidar_pts_;
            local_lane = lane_pts_;
            local_blob = blob_pts_;
            cur_x = current_x_;
            cur_y = current_y_;
            cur_yaw = current_yaw_;
            cur_speed = current_speed_;
            if (odom_received_) {
                lane_world_.sample_local(cur_x, cur_y, cur_yaw, 160, 0.1f, 3, lane_mask);
                blob_world_.sample_local(cur_x, cur_y, cur_yaw, 160, 0.1f, 3, blob_mask);
                if (slam_map_) {
                    slam_map_->clear_robot_footprint(cur_x, cur_y, 0.55);
                }
            }
        }

        // WorldGrid'deki eski izleri sönümle (200ms'de bir 1 azaltarak hayalet engelleri temizle)
        decay_counter_++;
        if (decay_counter_ % 4 == 0) {
            std::lock_guard<std::mutex> lock(data_mutex_);
            lane_world_.decay(1);
            blob_world_.decay(1);
        }

        // 1. TEK BİRLEŞİK YEREL HARİTAYI (COSTMAP) OLUŞTUR
        costmap_->clear();

        // 1.a. LiDAR Engellerini Haritaya Ekle (Değer: 100)
        for (const auto& p : local_lidar) {
            costmap_->set_obstacle(p.x, p.y, 100);
        }

        // 1.b. Kamera Şerit Sınırlarını (Anlık + Kör Nokta Hafızalı WorldGrid) Haritaya Ekle
        for (const auto& p : local_lane) {
            costmap_->set_obstacle(p.x, p.y, 100);
            int cx = static_cast<int>(std::lround(p.x / 0.1f)) + 80;
            int cy = static_cast<int>(std::lround(p.y / 0.1f)) + 80;
            if (cx >= 0 && cx < 160 && cy >= 0 && cy < 160) {
                lane_mask.at<uint8_t>(cy, cx) = 255;
            }
        }
        for (int cy = 0; cy < 160; ++cy) {
            for (int cx = 0; cx < 160; ++cx) {
                if (lane_mask.at<uint8_t>(cy, cx) > 0) {
                    float lx = (cx - 80) * 0.1f;
                    float ly = (cy - 80) * 0.1f;
                    if (std::abs(lx) > 0.48f || std::abs(ly) > 0.35f) {
                        costmap_->set_obstacle(lx, ly, 100);
                    }
                }
            }
        }

        // 1.c. Çukur / Ekstra Zemin Engellerini Haritaya Ekle (Değer: 100)
        for (const auto& p : local_blob) {
            costmap_->set_obstacle(p.x, p.y, 100);
            int cx = static_cast<int>(std::lround(p.x / 0.1f)) + 80;
            int cy = static_cast<int>(std::lround(p.y / 0.1f)) + 80;
            if (cx >= 0 && cx < 160 && cy >= 0 && cy < 160) {
                blob_mask.at<uint8_t>(cy, cx) = 255;
            }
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

        // 2. TRAJECTORY ROLLOUT (YAY TABANLI DWA) YEREL YOL PLANLAYICI
        cv::Mat obs_mask(160, 160, CV_8UC1, cv::Scalar(0));

        double min_obs_fwd = 999.0;       // Dar ön koridor (|y| <= 0.40m): DUR tetiklemesi için
        double min_obs_nose = 999.0;      // Dar burun koridoru (|y| <= 0.35m): DÖN çıkış kontrolü için
        double min_obs_left = 15.0;       // Sol açıklık (Jev AI için)
        double min_obs_right = 15.0;      // Sağ açıklık (Jev AI için)
        double nearest_obs_cte = 0.0;     // Engelin şerit merkezine göre konumu (+ sol, - sağ)

        for (const auto& p : local_lidar) {
            int cx = static_cast<int>(std::lround(p.x / 0.1f)) + 80;
            int cy = static_cast<int>(std::lround(p.y / 0.1f)) + 80;
            if (cx >= 0 && cx < 160 && cy >= 0 && cy < 160) {
                obs_mask.at<uint8_t>(cy, cx) = 255;
            }

            // Aracın ön koridorundaki en yakın LiDAR engeli (tampon x=0.45m önü, |y| <= 1.05m)
            if (p.x >= 0.50f && std::abs(p.y) <= 1.05f) {
                if (static_cast<double>(p.x) < min_obs_fwd) {
                    min_obs_fwd = static_cast<double>(p.x);
                    double gx = cur_x + std::cos(cur_yaw) * p.x - std::sin(cur_yaw) * p.y;
                    double gy = cur_y + std::sin(cur_yaw) * p.x + std::cos(cur_yaw) * p.y;
                    nearest_obs_cte = get_corridor_ref(gx, gy, 0.0).cross_track_err;
                }
            }
            if (p.x >= 0.50f && std::abs(p.y) <= 0.60f) {
                min_obs_nose = std::min(min_obs_nose, static_cast<double>(p.x));
            }
            if (p.x >= 0.45f && p.x <= 5.5f) {
                const double dist = std::hypot(static_cast<double>(p.x), static_cast<double>(p.y));
                if (p.y > 0.60f && p.y <= 3.0f) {
                    min_obs_left = std::min(min_obs_left, dist);
                } else if (p.y < -0.60f && p.y >= -3.0f) {
                    min_obs_right = std::min(min_obs_right, dist);
                }
            }
        }

        // Engel ve şerit matrislerini planlayıcıya yükle
        planner_->set_masks(lane_mask, obs_mask, blob_mask);

        // Şerit koridor yönelimini hesapla (Engeli geçtikten sonra şerit dışına çıkmayı önler!)
        CorridorRef ref = get_corridor_ref(cur_x, cur_y, 0.0);
        double target_yaw_rel = std::remainder(ref.target_yaw - cur_yaw, 2.0 * M_PI);

        // Yolu planla (Geçmiş eğrilik k_prev_ ve koridor yönelimi ile)
        mtc_ugv_navigation::PlanResult plan = planner_->plan(k_prev_, target_yaw_rel, ref.nominal_k);

        // C++ Jev arka plan thread'i için en güncel sensör özetini paylaş
        {
            std::lock_guard<std::mutex> lock(jev_mutex_);
            jev_sensor_state_.front_m = min_obs_fwd;
            jev_sensor_state_.nose_m = min_obs_nose;
            jev_sensor_state_.left_m = min_obs_left;
            jev_sensor_state_.right_m = min_obs_right;
            jev_sensor_state_.obs_cte = nearest_obs_cte;
            jev_sensor_state_.speed_mps = cur_speed;
            jev_sensor_state_.planned_path_m = plan.clear;
            jev_sensor_state_.has_scan = !local_lidar.empty() || odom_received_;
        }

        // 3. PLANLANAN YOLU RViz2 İÇİN YAYINLA (/planned_path)
        nav_msgs::msg::Path path_msg;
        path_msg.header.stamp = now;
        path_msg.header.frame_id = "base_link";
        for (const auto& pt : plan.path) {
            geometry_msgs::msg::PoseStamped ps;
            ps.header = path_msg.header;
            ps.pose.position.x = pt.x;
            ps.pose.position.y = pt.y;
            ps.pose.position.z = 0.05;
            ps.pose.orientation.w = 1.0;
            path_msg.poses.push_back(ps);
        }
        pub_path_->publish(path_msg);

        // 4. GUIDED SÜRÜŞ MANTIĞI
        // Araç GUIDED modda değilse HİÇBİR komut gönderilmez (harita/yol planı yine yayınlanır).
        // GUIDED'a alınır alınmaz otonom sürüş otomatik başlar.
        const double t_now = this->get_clock()->now().seconds();
        mav_.poll();
        const bool guided = mav_.is_guided();

        auto publish_status = [&](const std::string& mode, double v, double w) {
            std_msgs::msg::String status;
            status.data = "[YOL PLANI] Mod: " + mode +
                          " | v=" + std::to_string(v).substr(0, 5) + " m/s" +
                          " | w=" + std::to_string(w).substr(0, 5) + " rad/s" +
                          " | Yol Uzunlugu: " + std::to_string(plan.clear).substr(0, 4) + "m" +
                          " | On Engel: " + std::to_string(min_obs_fwd).substr(0, 4) + "m";
            pub_status_->publish(status);
        };

        if (!guided) {
            if (was_guided_) {
                RCLCPP_WARN(this->get_logger(), "[MOD] GUIDED modundan cikildi -> otonom surus beklemede.");
            }
            was_guided_ = false;
            rec_state_ = 0;
            k_prev_ = 0.0;
            v_smooth_ = 0.0;
            w_smooth_ = 0.0;
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                 "[BEKLEME] Arac GUIDED modda degil (mod=%u). GUIDED'a alin -> otonom surus baslar.",
                                 static_cast<unsigned>(mav_.custom_mode()));
            publish_status("BEKLEME (GUIDED degil)", 0.0, 0.0);
            return;
        }
        if (!was_guided_) {
            was_guided_ = true;
            rec_state_ = 0;
            k_prev_ = 0.0;
            RCLCPP_INFO(this->get_logger(), "[MOD] GUIDED algilandi -> otonom surus basliyor.");
        }

        // Arm edilmemişse arm et (1 sn aralıkla dene), arm olana kadar komut verme
        if (!mav_.is_armed()) {
            if (t_now - last_arm_try_ > 1.0) {
                last_arm_try_ = t_now;
                mav_.arm(true);
                RCLCPP_INFO(this->get_logger(), "[MOD] GUIDED: arac arm ediliyor...");
            }
            publish_status("ARM BEKLENIYOR", 0.0, 0.0);
            return;
        }

        // Jev AI kararının en güncel halini oku
        std::string jev_maneuver = "follow_lane";
        std::string jev_speed_mode = "normal";
        bool jev_emergency = false;
        double jev_rx_t = -100.0;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            jev_maneuver = jev_maneuver_;
            jev_speed_mode = jev_speed_mode_;
            jev_emergency = jev_emergency_;
            jev_rx_t = jev_last_rx_t_;
        }
        const bool jev_active = jev_enabled_ && (t_now - jev_rx_t <= jev_timeout_s_);

        // --- ACİL KURTARMA DURUM MAKİNESİ ---
        // Burun engele 1.85m yaklaştığında veya yol kapandığında (veya Jev emergency_stop dediğinde) devreye girer
        const bool jev_wants_stop = jev_active && (jev_emergency || jev_maneuver == "emergency_stop");
        const bool emergency_blocked = (min_obs_nose <= 1.85) || (plan.clear < 0.75) || (jev_wants_stop && min_obs_fwd <= 2.30);
        const bool cooldown_done = (t_now - last_turn_end_t_ > 1.8);

        if (rec_state_ == 0 && emergency_blocked && cooldown_done) {
            // 1. ADIM: ACİL DUR!
            if (jev_active && jev_maneuver == "pass_left") {
                rec_dir_ = 1.0;
            } else if (jev_active && jev_maneuver == "pass_right") {
                rec_dir_ = -1.0;
            } else {
                rec_dir_ = (nearest_obs_cte <= 0.0) ? 1.0 : -1.0;  // Engelin açık tarafına kaçış (+1 SOL, -1 SAĞ)
            }
            locked_obs_cte_ = nearest_obs_cte;
            rec_state_ = 1;
            rec_t0_ = t_now;
            RCLCPP_WARN(this->get_logger(),
                        "[1. ADIM: ACIL DUR] Burun engeli %.2fm / Yol: %.2fm -> Arac durduruluyor.",
                        min_obs_nose, plan.clear);
        } else if (rec_state_ == 0 && jev_active && jev_maneuver == "reverse_recover" && cooldown_done) {
            rec_dir_ = (nearest_obs_cte <= 0.0) ? 1.0 : -1.0;
            rec_state_ = 2;
            rec_t0_ = t_now;
            RCLCPP_WARN(this->get_logger(), "[JEV AI] Geri kacis manevrasi tetiklendi.");
        } else if (rec_state_ == 1) {
            // 1. ADIM: DUR (0.35 saniye frenle ve geri kaçışa geç)
            if (t_now - rec_t0_ >= 0.35) {
                turn_start_yaw_ = cur_yaw;
                rec_state_ = 2;
                rec_t0_ = t_now;
                RCLCPP_WARN(this->get_logger(),
                            "[2. ADIM: GERI KACIS] Engelden uzaklasmak ve aci acmak icin geri manevra yapiliyor.");
            }
        } else if (rec_state_ == 2) {
            // 2. ADIM: GERİ KAÇIŞ (Geri vites + ters direksiyon ile engelden güvenle uzaklaş)
            const double recov_elapsed = t_now - rec_t0_;
            const bool clear_opened = (min_obs_nose >= 2.00 && plan.clear >= 1.30);

            if ((recov_elapsed >= 0.8 && clear_opened) || recov_elapsed >= 2.2) {
                rec_state_ = 0;
                last_turn_end_t_ = t_now;
                k_prev_ = rec_dir_ * 0.40;
                RCLCPP_INFO(this->get_logger(),
                            "[3. ADIM: DEVAM ET] Engelden acildi (On Engel: %.2fm, Yol: %.2fm) -> Ileri rota takibi basliyor!",
                            min_obs_nose, plan.clear);
            }
        }

        double v_cmd = 0.0;      // m/s (+ ileri)
        double w_cmd = 0.0;      // rad/s (ROS isareti: + = SOL)
        std::string mode_name = "DEVAM ET";

        // Kurtarma durum makinesi (DUR -> GERİ KAÇIŞ) her zaman önceliklidir ki araç engelde kilitlenmesin
        if (rec_state_ == 1) {
            // 1. ADIM: DUR
            mode_name = "DUR";
            v_cmd = (cur_speed > 0.15) ? -0.60 : 0.0;
            w_cmd = 0.0;
        } else if (rec_state_ == 2) {
            // 2. ADIM: GERİ KAÇIŞ -> İlk 1.0s yumuşak geri çekil, sonra yerinde açık tarafa dön
            const double recov_elapsed = t_now - rec_t0_;
            if (recov_elapsed < 1.0) {
                mode_name = "GERI KACIS";
                v_cmd = -0.60;
                w_cmd = -rec_dir_ * 0.35;
            } else {
                mode_name = "YERINDE DON";
                v_cmd = 0.0;
                w_cmd = rec_dir_ * std::min(pivot_rate_, 0.65);
            }
        } else if (jev_wants_stop) {
            mode_name = "JEV: ACIL DUR";
            v_cmd = (cur_speed > 0.15) ? -0.40 : 0.0;
            w_cmd = 0.0;
        } else {
            // 3. ADIM: DEVAM ET (Trajectory Rollout + Yumuşak Orantılı Jev AI Karar Katmanı)
            double sf = (plan.clear - 0.40) / 2.0;
            sf = std::min(1.0, std::max(0.35, sf));
            if (min_obs_fwd < 6.5) {
                const double d_ratio = std::min(1.0, std::max(0.35, (min_obs_fwd - 1.8) / 4.2));
                sf = std::min(sf, d_ratio);
            }

            v_cmd = min_speed_ + (cruise_speed_ - min_speed_) * sf;
            double effective_k = plan.k;

            if (jev_active) {
                // Engel mesafesine orantılı yumuşak kaçınma eğriliği (6m'de 0.18 -> 2m'de 0.46)
                const double closeness = std::min(1.0, std::max(0.0, (6.0 - min_obs_fwd) / 4.0));
                const double gentle_k = 0.18 + 0.28 * closeness;

                if (jev_speed_mode == "cautious") {
                    v_cmd = std::max(min_speed_, v_cmd * 0.78);
                }

                if (jev_maneuver == "pass_left") {
                    // DWA şerit duvarından zaten sağa kaçıyorsa veya sol sınıra yakınsa dışarı itme
                    if (ref.cross_track_err < 1.4 && plan.k > -0.35) {
                        effective_k = std::min(planner_->params().k_max, std::max(effective_k, gentle_k));
                        mode_name = "JEV: SOLDAN GEC";
                    } else {
                        mode_name = "JEV: SINIR KORUMA";
                    }
                    v_cmd = std::min(v_cmd, 0.95);
                } else if (jev_maneuver == "pass_right") {
                    // DWA şerit duvarından zaten sola kaçıyorsa veya sağ sınıra yakınsa dışarı itme
                    if (ref.cross_track_err > -1.4 && plan.k < 0.35) {
                        effective_k = std::max(-planner_->params().k_max, std::min(effective_k, -gentle_k));
                        mode_name = "JEV: SAGDAN GEC";
                    } else {
                        mode_name = "JEV: SINIR KORUMA";
                    }
                    v_cmd = std::min(v_cmd, 0.95);
                } else {
                    mode_name = "JEV: SERIT TAKIP";
                }
            }

            // Keskin virajlarda veya sınır korumasında yavaşlayıp tam dönüş yetkisi ver (dışarı taşmayı önler)
            const double k_ratio = std::min(1.0, std::abs(effective_k) / planner_->params().k_max);
            const bool sharp_turn = (std::abs(effective_k) > 0.40) || (std::abs(target_yaw_rel) > 0.35);
            v_cmd = std::max(min_speed_, v_cmd * (1.0 - (sharp_turn ? 0.50 : 0.20) * k_ratio));
            if (sharp_turn) {
                v_cmd = std::min(v_cmd, 0.75);
            }
            const double yaw_cap = sharp_turn ? max_yaw_rate_ : std::min(max_yaw_rate_, 0.75);
            const double turn_v = sharp_turn ? std::max(v_cmd, 1.05) : std::max(v_cmd, 0.85);
            w_cmd = std::max(-yaw_cap, std::min(yaw_cap, effective_k * turn_v));
            k_prev_ = 0.50 * k_prev_ + 0.50 * effective_k;

            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                                 "[%s] k: %.2f | Yol: %.2fm | v: %.2f m/s | w: %.2f rad/s | On Engel: %.2fm",
                                 mode_name.c_str(), effective_k, plan.clear, v_cmd, w_cmd, min_obs_fwd);
        }

        // Hız ve direksiyon yumuşatma (keskin virajda daha seri tepki, düz yolda yumuşak)
        const double max_dv = (rec_state_ == 1 || jev_wants_stop) ? 0.25 : 0.12;
        const double max_dw = (std::abs(w_cmd) > 0.45) ? 0.14 : 0.08;
        v_smooth_ += std::max(-max_dv, std::min(max_dv, v_cmd - v_smooth_));
        w_smooth_ += std::max(-max_dw, std::min(max_dw, w_cmd - w_smooth_));
        v_cmd = v_smooth_;
        w_cmd = w_smooth_;

        // 5. GUIDED KOMUTU: thrust = hiz / WP_SPEED, MAVLink yaw rate: + = SAGA (ROS'un tersi)
        const float thrust = static_cast<float>(v_cmd / std::max(0.1, guided_wp_speed_));
        mav_.send_guided_cmd(thrust, static_cast<float>(-w_cmd));

        geometry_msgs::msg::Twist twist;
        twist.linear.x = v_cmd;
        twist.angular.z = w_cmd;
        pub_cmd_vel_->publish(twist);

        publish_status(mode_name, v_cmd, w_cmd);
    }

    void jev_worker_loop() {
        const auto period = std::chrono::milliseconds(
            static_cast<int>(1000.0 / std::max(0.5, jev_hz_)));
        auto last_warn = std::chrono::steady_clock::now() - std::chrono::seconds(10);

        RCLCPP_INFO(this->get_logger(),
                    "[JEV C++] Arka plan karar thread'i basladi -> http://%s:%d%s (%s, %.1f Hz)",
                    jev_host_.c_str(), jev_port_, jev_path_.c_str(), jev_model_.c_str(), jev_hz_);

        while (!jev_stop_.load() && rclcpp::ok()) {
            const auto loop_start = std::chrono::steady_clock::now();

            mtc_ugv_navigation::JevSensorState st;
            {
                std::lock_guard<std::mutex> lock(jev_mutex_);
                st = jev_sensor_state_;
            }

            if (st.has_scan) {
                mtc_ugv_navigation::JevDecision dec;
                if (jev_client_.query(st, dec, 1200) && dec.valid) {
                    const double rx_t = this->get_clock()->now().seconds();
                    {
                        std::lock_guard<std::mutex> lock(data_mutex_);
                        jev_maneuver_ = dec.maneuver;
                        jev_speed_mode_ = dec.speed_mode;
                        jev_emergency_ = dec.emergency;
                        jev_last_rx_t_ = rx_t;
                    }

                    std_msgs::msg::String msg;
                    msg.data = dec.summary_json;
                    pub_jev_decision_->publish(msg);

                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                         "[JEV C++ %.0fms] manevra=%s | hiz=%s | acil=%s (on=%.2fm, sol=%.2fm, sag=%.2fm)",
                                         dec.latency_ms, dec.maneuver.c_str(), dec.speed_mode.c_str(),
                                         dec.emergency ? "EVET" : "HAYIR",
                                         std::min(st.front_m, 15.0), st.left_m, st.right_m);
                } else {
                    const auto now_s = std::chrono::steady_clock::now();
                    if (now_s - last_warn > std::chrono::seconds(4)) {
                        last_warn = now_s;
                        RCLCPP_WARN(this->get_logger(),
                                    "[JEV C++] Sunucuya ulasilamadi (http://%s:%d%s). Guvenli C++ DWA yedeginde devam ediliyor.",
                                    jev_host_.c_str(), jev_port_, jev_path_.c_str());
                    }
                }
            }

            const auto elapsed = std::chrono::steady_clock::now() - loop_start;
            if (elapsed < period) {
                std::this_thread::sleep_for(period - elapsed);
            }
        }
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
    bool in_reverse_recovery_{false};

    // GUIDED mod hız parametreleri
    double guided_wp_speed_{1.6};   // m/s: otopilot WP_SPEED (thrust=1 -> bu hız)
    double cruise_speed_{1.5};      // m/s: açık yolda seyir
    double min_speed_{0.6};         // m/s: engele yakın / virajda taban hız
    double reverse_speed_{0.5};     // m/s: geri hız
    double pivot_rate_{0.9};        // rad/s: yerinde dönüş hızı
    double max_yaw_rate_{1.0};      // rad/s: seyirde maksimum dönüş hızı
    double stop_hold_s_{1.0};       // s: engel görünce duruş süresi
    bool was_guided_{false};
    double last_arm_try_{0.0};
    bool rec_reversed_{false};

    int white_val_min_{160};
    int white_sat_max_{65};
    int decay_counter_{0};

    CameraModel cam_model_;
    bool cam_configured_{false};
    LaneExtractor extractor_;
    WorldGrid lane_world_{800, 800, 0.1f};
    WorldGrid blob_world_{800, 800, 0.1f};

    std::mutex data_mutex_;
    std::vector<cv::Point2f> lidar_pts_;
    std::vector<cv::Point2f> lane_pts_;
    std::vector<cv::Point2f> blob_pts_;

    double current_x_{0.0};
    double current_y_{0.0};
    double current_yaw_{0.0};
    double current_speed_{0.0};
    bool odom_received_{false};

    mtc_ugv_control::MavlinkDriver mav_;
    bool mav_ready_{false};
    std::unique_ptr<mtc_ugv_navigation::Costmap> costmap_;
    std::unique_ptr<mtc_ugv_navigation::SlamMap> slam_map_;
    std::unique_ptr<mtc_ugv_navigation::LocalPlanner> planner_;
    mtc_ugv_navigation::DriveLogic drive_logic_;
    double k_prev_{0.0};
    double v_smooth_{0.0};
    double w_smooth_{0.0};
    int rec_state_{0};      // 0=DEVAM ET, 1=DUR, 2=DON
    double rec_dir_{1.0};   // +1 sola, -1 saga
    double rec_t0_{0.0};
    double turn_start_yaw_{0.0};
    double last_turn_end_t_{-10.0};
    double locked_obs_cte_{0.0};

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_jev_decision_;

    bool jev_enabled_{true};
    std::string jev_host_{"127.0.0.1"};
    int jev_port_{8090};
    std::string jev_path_{"/v1/systemone"};
    std::string jev_model_{"lostargon/Tiny-Jev"};
    double jev_hz_{4.0};
    double jev_timeout_s_{2.0};
    std::string jev_topic_{"/jev/decision"};
    std::string jev_maneuver_{"follow_lane"};
    std::string jev_speed_mode_{"normal"};
    bool jev_emergency_{false};
    double jev_last_rx_t_{-100.0};

    mtc_ugv_navigation::JevClient jev_client_;
    mtc_ugv_navigation::JevSensorState jev_sensor_state_;
    std::mutex jev_mutex_;
    std::atomic<bool> jev_stop_{false};
    std::thread jev_thread_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_img_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_slam_map_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_costmap_grid_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_costmap_markers_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;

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
