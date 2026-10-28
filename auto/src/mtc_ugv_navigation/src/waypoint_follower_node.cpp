#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/Odometry.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <mtc_ugv_msgs/MissionGoal.h>
#include <mtc_ugv_msgs/NavStatus.h>

#include <cmath>
#include <algorithm>
#include <vector>

/**
 * @file waypoint_follower_node.cpp
 * @brief Otonom GPS / Metrik Waypoint Takibi ve LiDAR Tabanlı Gerçek Zamanlı Engelden Kaçma Düğümü.
 * 
 * Çalışma Prensibi:
 * 1. Hedefe Doğru Çekim: GPS/Odom referansında hedef waypoint açısını hesaplar.
 * 2. Engellerden İtme (Potential Field): LiDAR taramasını analiz ederek engellerden kaçış vektörü üretir.
 * 3. Hız Adaptasyonu: Önünde engel yaklaştıkça hızını kademeli düşürür; çok yakınsa durup yerinde dönerek kaçar.
 * 4. Yola Devam: Engel aşıldığında tekrar ana waypoint rotasına kesintisiz döner.
 */
class WaypointFollowerNode {
public:
    WaypointFollowerNode() : nh_("~"), 
        active_goal_(false), 
        local_goal_active_(false),
        target_lat_(0.0), target_lon_(0.0), target_speed_(1.2),
        target_local_x_(0.0), target_local_y_(0.0),
        current_lat_(0.0), current_lon_(0.0),
        current_x_(0.0), current_y_(0.0), current_yaw_(0.0) {

        // --- 1. Parametreler ---
        nh_.param<std::string>("scan_topic", scan_topic_, "/scan");
        nh_.param<std::string>("odom_topic", odom_topic_, "/mavros/local_position/odom");
        nh_.param<std::string>("gps_topic", gps_topic_, "/mavros/global_position/global");
        nh_.param<std::string>("goal_topic", goal_topic_, "/mission/goal");
        nh_.param<std::string>("cmd_vel_topic", cmd_vel_topic_, "/cmd_vel/auto");

        nh_.param<double>("waypoint_tolerance", tolerance_, 1.5);
        nh_.param<double>("target_speed", target_speed_, 1.2);
        nh_.param<double>("min_speed", min_speed_, 0.35);
        nh_.param<double>("max_angular_speed", max_angular_speed_, 1.2);
        nh_.param<double>("kp_heading", kp_heading_, 1.5);
        nh_.param<double>("kp_avoid", kp_avoid_, 2.2);

        nh_.param<double>("obstacle_safety_dist", obstacle_safety_dist_, 2.5);
        nh_.param<double>("obstacle_critical_dist", obstacle_critical_dist_, 0.9);
        nh_.param<double>("obstacle_stop_dist", obstacle_stop_dist_, 0.45);

        nh_.param<double>("robot_front_limit", robot_front_, 0.45);
        nh_.param<double>("robot_back_limit", robot_back_, -0.45);
        nh_.param<double>("robot_half_width", robot_half_width_, 0.30);

        // --- 2. Yayıncılar ve Aboneler ---
        cmd_pub_ = nh_.advertise<geometry_msgs::Twist>(cmd_vel_topic_, 10);
        status_pub_ = nh_.advertise<mtc_ugv_msgs::NavStatus>("/nav/status", 10);
        debug_marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/nav/avoidance_debug", 5);

        gps_sub_ = nh_.subscribe(gps_topic_, 10, &WaypointFollowerNode::gpsCallback, this);
        odom_sub_ = nh_.subscribe(odom_topic_, 10, &WaypointFollowerNode::odomCallback, this);
        scan_sub_ = nh_.subscribe(scan_topic_, 5, &WaypointFollowerNode::scanCallback, this);
        goal_sub_ = nh_.subscribe(goal_topic_, 10, &WaypointFollowerNode::goalCallback, this);
        
        // RViz'den '2D Nav Goal' ile yerel hedef alabilmek için
        rviz_goal_sub_ = nh_.subscribe("/move_base_simple/goal", 1, &WaypointFollowerNode::rvizGoalCallback, this);

        // 10 Hz Kontrol Döngüsü
        timer_ = nh_.createTimer(ros::Duration(0.1), &WaypointFollowerNode::controlLoop, this);

        ROS_INFO("==========================================================");
        ROS_INFO("  [MTC UGV] Waypoint Takip & Engelden Kacan Seyrusefer Aktif");
        ROS_INFO("  Emniyet Mesafesi: %.2f m | Acil Durma: %.2f m", obstacle_safety_dist_, obstacle_stop_dist_);
        ROS_INFO("  Hedef Toleransi: +/- %.2f m", tolerance_);
        ROS_INFO("==========================================================");
    }

private:
    void goalCallback(const mtc_ugv_msgs::MissionGoal::ConstPtr& msg) {
        if (msg->goal_type == mtc_ugv_msgs::MissionGoal::MODE_WAYPOINT) {
            target_lat_ = msg->latitude;
            target_lon_ = msg->longitude;
            target_speed_ = (msg->target_speed > 0.3) ? msg->target_speed : target_speed_;
            active_goal_ = true;
            local_goal_active_ = false;
            ROS_INFO("[GOREV] GPS Hedefi Alindi: Lat=%.6f, Lon=%.6f, Hiz=%.2f m/s", target_lat_, target_lon_, target_speed_);
        } else if (msg->goal_type == mtc_ugv_msgs::MissionGoal::MODE_STOP) {
            stopRobot("GOREV YONETICI DURDURDU");
        }
    }

    void rvizGoalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        target_local_x_ = msg->pose.position.x;
        target_local_y_ = msg->pose.position.y;
        local_goal_active_ = true;
        active_goal_ = true;
        ROS_INFO("[RVIZ] Yerel Hedef Alindi: X=%.2f m, Y=%.2f m", target_local_x_, target_local_y_);
    }

    void gpsCallback(const sensor_msgs::NavSatFix::ConstPtr& msg) {
        current_lat_ = msg->latitude;
        current_lon_ = msg->longitude;
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;

        // Quaternion -> Yaw (Radyan)
        const auto& q = msg->pose.pose.orientation;
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        current_yaw_ = std::atan2(siny_cosp, cosy_cosp);
    }

    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
        last_scan_ = msg;
    }

    // Haversine ile iki GPS koordinatı arası mesafe (metre)
    double calculateGpsDistance(double lat1, double lon1, double lat2, double lon2) {
        const double R = 6371000.0;
        double dLat = (lat2 - lat1) * M_PI / 180.0;
        double dLon = (lon2 - lon1) * M_PI / 180.0;
        double a = std::sin(dLat / 2) * std::sin(dLat / 2) +
                   std::cos(lat1 * M_PI / 180.0) * std::cos(lat2 * M_PI / 180.0) *
                   std::sin(dLon / 2) * std::sin(dLon / 2);
        return 2.0 * R * std::atan2(std::sqrt(a), std::sqrt(1.0 - a));
    }

    // İki GPS koordinatı arasındaki kerteriz / rota açısı (Radyan [-pi, pi])
    double calculateGpsBearing(double lat1, double lon1, double lat2, double lon2) {
        double phi1 = lat1 * M_PI / 180.0;
        double phi2 = lat2 * M_PI / 180.0;
        double dLon = (lon2 - lon1) * M_PI / 180.0;

        double y = std::sin(dLon) * std::cos(phi2);
        double x = std::cos(phi1) * std::sin(phi2) -
                   std::sin(phi1) * std::cos(phi2) * std::cos(dLon);
        return std::atan2(y, x);
    }

    /**
     * @brief LiDAR verisini analiz ederek engellerden kaçış açısı ve en yakın ön mesafeyi hesaplar.
     */
    void processObstacles(double& avoid_angle, double& min_front_dist) {
        avoid_angle = 0.0;
        min_front_dist = 999.0;

        if (!last_scan_) return;

        double rep_x = 0.0;
        double rep_y = 0.0;
        double left_min = 999.0;
        double right_min = 999.0;

        float angle = last_scan_->angle_min;
        for (size_t i = 0; i < last_scan_->ranges.size(); ++i) {
            float r = last_scan_->ranges[i];
            if (std::isfinite(r) && r > 0.15f && r < obstacle_safety_dist_) {
                float ox = r * std::cos(angle);
                float oy = r * std::sin(angle);

                // Kendi şasesini filtrele
                bool in_robot = (ox >= robot_back_ && ox <= robot_front_) &&
                                (oy >= -robot_half_width_ && oy <= robot_half_width_);
                
                if (!in_robot && ox > 0.0) { // Yalnızca robotun ön yarım küresi
                    double weight = (obstacle_safety_dist_ - r) / obstacle_safety_dist_;
                    
                    // Engelden ters yöne itme kuvveti
                    rep_x -= weight * std::cos(angle);
                    rep_y -= weight * std::sin(angle);

                    // Sektör analizi: Ön (±30°), Sol (+30°..+80°), Sağ (-80°..-30°)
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
            angle += last_scan_->angle_increment;
        }

        // Ön bölgede emniyet sınırında engel varsa kaçış açısı üret
        if (min_front_dist < obstacle_safety_dist_) {
            avoid_angle = std::atan2(rep_y, std::abs(rep_x) + 0.1);

            // Simetri kilidi: Engel tam ortadaysa daha açık olan tarafa kaç
            if (std::abs(avoid_angle) < 0.1) {
                avoid_angle = (left_min >= right_min) ? 0.6 : -0.6;
            }
        }
    }

    void stopRobot(const std::string& reason) {
        active_goal_ = false;
        local_goal_active_ = false;
        geometry_msgs::Twist cmd;
        cmd_pub_.publish(cmd);

        mtc_ugv_msgs::NavStatus status;
        status.status = mtc_ugv_msgs::NavStatus::STATUS_IDLE;
        status.info = reason;
        status_pub_.publish(status);
        ROS_INFO("[NAVIGASYON DURDURULDU] Neden: %s", reason.c_str());
    }

    void controlLoop(const ros::TimerEvent&) {
        if (!active_goal_) return;

        double dist = 0.0;
        double target_heading = 0.0;

        // 1. Hedef Mesafesi ve Kerteriz Hesabı
        if (local_goal_active_) {
            double dx = target_local_x_ - current_x_;
            double dy = target_local_y_ - current_y_;
            dist = std::hypot(dx, dy);
            target_heading = std::atan2(dy, dx);
        } else {
            if (current_lat_ == 0.0) {
                ROS_WARN_THROTTLE(3.0, "GPS verisi bekleniyor...");
                return;
            }
            dist = calculateGpsDistance(current_lat_, current_lon_, target_lat_, target_lon_);
            target_heading = calculateGpsBearing(current_lat_, current_lon_, target_lat_, target_lon_);
        }

        mtc_ugv_msgs::NavStatus status;
        status.distance_to_goal = dist;

        // 2. Hedefe Ulaşıldı mı?
        if (dist <= tolerance_) {
            status.status = mtc_ugv_msgs::NavStatus::STATUS_REACHED;
            status.info = "HEDEFE BASARIYLA ULASILDI";
            status_pub_.publish(status);
            stopRobot("Hedef Toleransina Ulasildi");
            return;
        }

        // 3. Hedefe Yönelme Hatası [-pi, pi]
        double heading_err = target_heading - current_yaw_;
        while (heading_err > M_PI) heading_err -= 2.0 * M_PI;
        while (heading_err < -M_PI) heading_err += 2.0 * M_PI;

        // 4. LiDAR Engel Analizi
        double avoid_angle = 0.0;
        double min_front_dist = 999.0;
        processObstacles(avoid_angle, min_front_dist);

        // 5. Karar ve Hız Adaptasyonu
        geometry_msgs::Twist cmd;
        status.status = mtc_ugv_msgs::NavStatus::STATUS_ACTIVE;

        if (min_front_dist <= obstacle_stop_dist_) {
            // [ACİL KAÇIŞ]: Çok yakın engel! İleri sürüşü kes, sadece engelden uzağa dön
            status.info = "ENGEL COK YAKIN! YERINDE MANEVRA YAPILIYOR";
            cmd.linear.x = 0.0;
            cmd.angular.z = (avoid_angle >= 0.0) ? max_angular_speed_ : -max_angular_speed_;
            ROS_WARN_THROTTLE(1.0, "[ENGEL ALARMI] Mesafe: %.2fm - Yerinde Donus Yapiliyor!", min_front_dist);
        } 
        else if (min_front_dist < obstacle_safety_dist_) {
            // [ENGELDEN KAÇMA]: Hedef rotası ile kaçış açısını harmanla
            status.info = "ENGELDEN KACILIYOR";
            double combined_steer = heading_err + (kp_avoid_ * avoid_angle);
            
            // Mesafeye göre dinamik hız düşürme
            double speed_factor = (min_front_dist - obstacle_critical_dist_) / 
                                  (obstacle_safety_dist_ - obstacle_critical_dist_);
            speed_factor = std::max(0.0, std::min(1.0, speed_factor));
            double adaptive_speed = min_speed_ + (target_speed_ - min_speed_) * speed_factor;

            cmd.linear.x = adaptive_speed;
            cmd.angular.z = std::max(-max_angular_speed_, std::min(max_angular_speed_, kp_heading_ * combined_steer));
            
            ROS_INFO_THROTTLE(1.5, "[KACIS] Engel: %.2fm | Hiz: %.2fm/s | Donus: %.2f rad/s", 
                              min_front_dist, cmd.linear.x, cmd.angular.z);
        } 
        else {
            // [YOL TEMİZ]: Doğrudan hedefe doğru sürüş
            status.info = "YOL ACIK - HEDEFE SURULUYOR";
            double angle_penalty = std::max(0.2, std::cos(heading_err));
            cmd.linear.x = target_speed_ * angle_penalty;
            cmd.angular.z = std::max(-max_angular_speed_, std::min(max_angular_speed_, kp_heading_ * heading_err));
        }

        cmd_pub_.publish(cmd);
        status_pub_.publish(status);
        publishDebugMarkers(target_heading, avoid_angle);
    }

    void publishDebugMarkers(double target_hdg, double avoid_angle) {
        if (debug_marker_pub_.getNumSubscribers() == 0) return;

        visualization_msgs::MarkerArray arr;
        ros::Time now = ros::Time::now();

        // 1. Hedef Vektörü (Yeşil Ok)
        visualization_msgs::Marker target_marker;
        target_marker.header.frame_id = "base_link";
        target_marker.header.stamp = now;
        target_marker.ns = "target_dir";
        target_marker.id = 0;
        target_marker.type = visualization_msgs::Marker::ARROW;
        target_marker.action = visualization_msgs::Marker::ADD;
        target_marker.scale.x = 0.08; target_marker.scale.y = 0.15; target_marker.scale.z = 0.2;
        target_marker.color.r = 0.0; target_marker.color.g = 1.0; target_marker.color.b = 0.0; target_marker.color.a = 0.9;
        geometry_msgs::Point p1, p2;
        p1.x = 0.0; p1.y = 0.0; p1.z = 0.2;
        p2.x = 1.5 * std::cos(target_hdg - current_yaw_);
        p2.y = 1.5 * std::sin(target_hdg - current_yaw_);
        p2.z = 0.2;
        target_marker.points.push_back(p1); target_marker.points.push_back(p2);
        arr.markers.push_back(target_marker);

        // 2. Kaçış Vektörü (Kırmızı Ok)
        if (std::abs(avoid_angle) > 0.01) {
            visualization_msgs::Marker avoid_marker;
            avoid_marker.header.frame_id = "base_link";
            avoid_marker.header.stamp = now;
            avoid_marker.ns = "avoid_dir";
            avoid_marker.id = 1;
            avoid_marker.type = visualization_msgs::Marker::ARROW;
            avoid_marker.action = visualization_msgs::Marker::ADD;
            avoid_marker.scale.x = 0.08; avoid_marker.scale.y = 0.15; avoid_marker.scale.z = 0.2;
            avoid_marker.color.r = 1.0; avoid_marker.color.g = 0.1; avoid_marker.color.b = 0.1; avoid_marker.color.a = 0.9;
            geometry_msgs::Point ap1, ap2;
            ap1.x = 0.0; ap1.y = 0.0; ap1.z = 0.25;
            ap2.x = 1.2 * std::cos(avoid_angle);
            ap2.y = 1.2 * std::sin(avoid_angle);
            ap2.z = 0.25;
            avoid_marker.points.push_back(ap1); avoid_marker.points.push_back(ap2);
            arr.markers.push_back(avoid_marker);
        }

        debug_marker_pub_.publish(arr);
    }

    ros::NodeHandle nh_;
    ros::Publisher cmd_pub_;
    ros::Publisher status_pub_;
    ros::Publisher debug_marker_pub_;

    ros::Subscriber gps_sub_;
    ros::Subscriber odom_sub_;
    ros::Subscriber scan_sub_;
    ros::Subscriber goal_sub_;
    ros::Subscriber rviz_goal_sub_;
    ros::Timer timer_;

    sensor_msgs::LaserScan::ConstPtr last_scan_;

    bool active_goal_;
    bool local_goal_active_;
    double target_lat_, target_lon_, target_speed_;
    double target_local_x_, target_local_y_;
    double current_lat_, current_lon_;
    double current_x_, current_y_, current_yaw_;

    double tolerance_, min_speed_, max_angular_speed_;
    double kp_heading_, kp_avoid_;
    double obstacle_safety_dist_, obstacle_critical_dist_, obstacle_stop_dist_;
    double robot_front_, robot_back_, robot_half_width_;

    std::string scan_topic_, odom_topic_, gps_topic_, goal_topic_, cmd_vel_topic_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "waypoint_follower_node");
    WaypointFollowerNode follower;
    ros::spin();
    return 0;
}
