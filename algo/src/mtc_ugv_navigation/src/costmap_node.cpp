#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>

#include "mtc_ugv_navigation/costmap.hpp"

/**
 * @file costmap_node.cpp
 * @brief ZED Kamera şerit bulutunu (/perception/lanes) ve LiDAR engel bulutunu (/perception/obstacles)
 *        birleştirerek aracın çevresinde 2D yerel maliyet haritası (OccupancyGrid) üretir.
 */
class CostmapNode {
public:
    CostmapNode() : nh_("~") {
        // --- 1. Parametreler ---
        nh_.param<int>("map_width", map_width_, 160);         // 160 hücre
        nh_.param<int>("map_height", map_height_, 160);       // 160 hücre
        nh_.param<float>("resolution", resolution_, 0.1f);    // 0.1m (10 cm/hücre) = 16m x 16m harita
        nh_.param<float>("inflation_radius", inflation_r_, 0.45f); // 45 cm güvenlik tamponu

        costmap_ = std::make_unique<mtc_ugv_navigation::Costmap>(map_width_, map_height_, resolution_);

        // --- 2. Abonelikler ---
        // A) ZED Kamera Şerit Noktaları
        lane_sub_ = nh_.subscribe("/perception/lanes", 1, &CostmapNode::laneCallback, this);
        // B) LiDAR Engel Noktaları
        obstacle_sub_ = nh_.subscribe("/perception/obstacles", 1, &CostmapNode::obstacleCallback, this);

        // --- 3. Yayıncılar ---
        grid_pub_ = nh_.advertise<nav_msgs::OccupancyGrid>("/costmap/local_grid", 1);
        marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/costmap/markers", 1);

        // 10 Hz Harita Güncelleme Döngüsü
        timer_ = nh_.createTimer(ros::Duration(0.1), &CostmapNode::updateMapLoop, this);

        ROS_INFO("==================================================");
        ROS_INFO("  [MTC UGV] Ortak Costmap / Fuzyon Dugumu Aktif   ");
        ROS_INFO("  Harita Ebat: %.1fm x %.1fm (Cozunurluk: %.2fm)", 
                 map_width_ * resolution_, map_height_ * resolution_, resolution_);
        ROS_INFO("  Yayin: /costmap/local_grid & /costmap/markers   ");
        ROS_INFO("==================================================");
    }

private:
    void laneCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
        last_lane_cloud_ = msg;
    }

    void obstacleCallback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
        last_obstacle_cloud_ = msg;
    }

    void updateMapLoop(const ros::TimerEvent&) {
        // Haritayı temizle
        costmap_->clear();

        // 1. Şerit Çizgilerini Ekle (Sanal Duvar / Aşılmaz Sınır)
        if (last_lane_cloud_) {
            pcl::PointCloud<pcl::PointXYZ> lane_cloud;
            pcl::fromROSMsg(*last_lane_cloud_, lane_cloud);
            for (const auto& pt : lane_cloud.points) {
                costmap_->set_obstacle(pt.x, pt.y, 100);
            }
        }

        // 2. LiDAR Engellerini Ekle (Fiziksel Cisimler)
        if (last_obstacle_cloud_) {
            pcl::PointCloud<pcl::PointXYZ> obst_cloud;
            pcl::fromROSMsg(*last_obstacle_cloud_, obst_cloud);
            for (const auto& pt : obst_cloud.points) {
                costmap_->set_obstacle(pt.x, pt.y, 100);
            }
        }

        // 3. Güvenlik Şişirmesi (Inflation) Uygula
        costmap_->inflate(inflation_r_);

        // 4. ROS Mesajlarını Yayınla
        ros::Time now = ros::Time::now();
        nav_msgs::OccupancyGrid grid_msg = costmap_->to_ros_msg("base_link", now);
        grid_pub_.publish(grid_msg);

        if (marker_pub_.getNumSubscribers() > 0) {
            visualization_msgs::MarkerArray marker_msg = costmap_->to_marker_msg("base_link", now);
            marker_pub_.publish(marker_msg);
        }
    }

    ros::NodeHandle nh_;
    ros::Subscriber lane_sub_;
    ros::Subscriber obstacle_sub_;
    ros::Publisher grid_pub_;
    ros::Publisher marker_pub_;
    ros::Timer timer_;

    int map_width_;
    int map_height_;
    float resolution_;
    float inflation_r_;

    std::unique_ptr<mtc_ugv_navigation::Costmap> costmap_;
    sensor_msgs::PointCloud2::ConstPtr last_lane_cloud_;
    sensor_msgs::PointCloud2::ConstPtr last_obstacle_cloud_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "costmap_node");
    CostmapNode node;
    ros::spin();
    return 0;
}

