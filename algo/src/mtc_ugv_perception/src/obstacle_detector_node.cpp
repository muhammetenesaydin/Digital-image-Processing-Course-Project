#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>
#include <cmath>

/**
 * @file obstacle_detector_node.cpp
 * @brief LiDAR verisini (/scan) alarak aracın kendi gövdesini (self-filter) filtreler,
 *        fiziksel engelleri tespit eder ve haritada kullanılmak üzere 
 *        3D nokta bulutu (/perception/obstacles) olarak yayınlar.
 */
class ObstacleDetectorNode {
public:
    ObstacleDetectorNode() : nh_("~") {
        // --- 1. Parametreler ---
        nh_.param<std::string>("scan_topic", scan_topic_, "/scan");
        nh_.param<double>("min_range", min_range_, 0.15);      // Minimum geçerli menzil (m)
        nh_.param<double>("max_range", max_range_, 15.0);      // Maksimum geçerli menzil (m)
        
        // Araç Gövde Filtresi (Robotun kendi şasesini engel görmemesi için)
        nh_.param<double>("robot_length_front", robot_front_, 0.45); // base_link'ten burun ucu (+X m)
        nh_.param<double>("robot_length_back", robot_back_, -0.45);  // base_link'ten kuyruk ucu (-X m)
        nh_.param<double>("robot_width", robot_width_, 0.60);        // Toplam robot genişliği (Y ekseni m)

        // --- 2. Yayıncı ve Abone ---
        scan_sub_ = nh_.subscribe(scan_topic_, 10, &ObstacleDetectorNode::scanCallback, this);
        obstacle_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/perception/obstacles", 10);

        ROS_INFO("==================================================");
        ROS_INFO("  [MTC UGV] LiDAR Engel Tespit Dugumu Baslatildi  ");
        ROS_INFO("  LiDAR Konusu: %s", scan_topic_.c_str());
        ROS_INFO("  Yayinlanan Engel Bulutu: /perception/obstacles ");
        ROS_INFO("==================================================");
    }

private:
    void scanCallback(const sensor_msgs::LaserScan::ConstPtr& scan_msg) {
        pcl::PointCloud<pcl::PointXYZ> obstacle_cloud;
        obstacle_cloud.header.frame_id = "base_link";

        double half_width = robot_width_ / 2.0;
        float min_dist_front = 999.0f;

        float current_angle = scan_msg->angle_min;
        for (size_t i = 0; i < scan_msg->ranges.size(); ++i) {
            float r = scan_msg->ranges[i];

            // Geçersiz menzil kontrolü
            if (std::isfinite(r) && r >= min_range_ && r <= max_range_) {
                // Kutupsal koordinattan (r, theta) Kartezyen koordinata (x, y)
                // base_link referansında: +X İleri, +Y Sol
                float x = r * std::cos(current_angle);
                float y = r * std::sin(current_angle);

                // --- 3. Araç Şase Filtresi (Self-Filter) ---
                // Nokta robotun kendi fiziksel sınırları içindeyse bunu atla
                bool inside_robot = (x >= robot_back_ && x <= robot_front_) &&
                                   (y >= -half_width && y <= half_width);

                if (!inside_robot) {
                    pcl::PointXYZ pt;
                    pt.x = x;
                    pt.y = y;
                    pt.z = 0.15f; // LiDAR yüksekliği referansı
                    obstacle_cloud.points.push_back(pt);

                    // Ön bölgedeki en yakın engeli hesapla (30 derece sağ ve sol konisi)
                    if (std::abs(current_angle) < (30.0 * M_PI / 180.0) && x > 0) {
                        if (x < min_dist_front) {
                            min_dist_front = x;
                        }
                    }
                }
            }
            current_angle += scan_msg->angle_increment;
        }

        // --- 4. ROS Nokta Bulutu Mesajını Yayınla ---
        sensor_msgs::PointCloud2 cloud_msg;
        pcl::toROSMsg(obstacle_cloud, cloud_msg);
        cloud_msg.header.stamp = scan_msg->header.stamp;
        cloud_msg.header.frame_id = "base_link";
        obstacle_cloud_pub_.publish(cloud_msg);

        // Kritik mesafe uyarısı
        if (min_dist_front < 1.0f) {
            ROS_WARN_THROTTLE(1.5, "[DIKKAT] On bolgede yaklasan engel var! Mesafe: %.2f m", min_dist_front);
        }
    }

    ros::NodeHandle nh_;
    ros::Subscriber scan_sub_;
    ros::Publisher obstacle_cloud_pub_;

    std::string scan_topic_;
    double min_range_;
    double max_range_;
    double robot_front_;
    double robot_back_;
    double robot_width_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "obstacle_detector_node");
    ObstacleDetectorNode node;
    ros::spin();
    return 0;
}
