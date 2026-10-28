#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/NavSatFix.h>
#include <mtc_ugv_msgs/MissionGoal.h>
#include <mtc_ugv_msgs/NavStatus.h>
#include <cmath>

class WaypointFollower {
public:
    WaypointFollower() : nh_("~"), active_goal_(false), target_lat_(0), target_lon_(0), current_lat_(0), current_lon_(0) {
        nh_.param<double>("waypoint_tolerance", tolerance_, 1.5); // ±1.5m şartname kuralı
        nh_.param<double>("kp_heading", kp_heading_, 1.2);

        cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel/auto", 10);
        status_pub_ = nh_.advertise<mtc_ugv_msgs::NavStatus>("/nav/status", 10);

        gps_sub_ = nh_.subscribe("/mavros/global_position/global", 10, &WaypointFollower::gpsCallback, this);
        goal_sub_ = nh_.subscribe("/mission/goal", 10, &WaypointFollower::goalCallback, this);

        timer_ = nh_.createTimer(ros::Duration(0.1), &WaypointFollower::controlLoop, this);
        ROS_INFO("Waypoint Follower Aktif. Hedefe varis toleransi: +/- %.2f metre.", tolerance_);
    }

    void goalCallback(const mtc_ugv_msgs::MissionGoal::ConstPtr& msg) {
        if (msg->goal_type == mtc_ugv_msgs::MissionGoal::MODE_WAYPOINT) {
            target_lat_ = msg->latitude;
            target_lon_ = msg->longitude;
            target_speed_ = (msg->target_speed > 0.5) ? msg->target_speed : 1.0;
            active_goal_ = true;
            ROS_INFO("Yeni Hedef Koordinat Alindi: Lat=%.6f, Lon=%.6f, Hedef Hiz=%.2f m/s", target_lat_, target_lon_, target_speed_);
        } else if (msg->goal_type == mtc_ugv_msgs::MissionGoal::MODE_STOP) {
            active_goal_ = false;
        }
    }

    void gpsCallback(const sensor_msgs::NavSatFix::ConstPtr& msg) {
        current_lat_ = msg->latitude;
        current_lon_ = msg->longitude;
    }

    // Haversine / Metre mesafe hesabı
    double calculateDistance(double lat1, double lon1, double lat2, double lon2) {
        const double R = 6371000.0; // Dünya yarıçapı (m)
        double dLat = (lat2 - lat1) * M_PI / 180.0;
        double dLon = (lon2 - lon1) * M_PI / 180.0;
        double a = std::sin(dLat / 2) * std::sin(dLat / 2) +
                   std::cos(lat1 * M_PI / 180.0) * std::cos(lat2 * M_PI / 180.0) *
                   std::sin(dLon / 2) * std::sin(dLon / 2);
        double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1 - a));
        return R * c;
    }

    void controlLoop(const ros::TimerEvent&) {
        if (!active_goal_ || current_lat_ == 0.0) return;

        double dist = calculateDistance(current_lat_, current_lon_, target_lat_, target_lon_);
        mtc_ugv_msgs::NavStatus status;
        status.distance_to_goal = dist;

        if (dist <= tolerance_) {
            // Şartname toleransı (1.5 m) sağlandı
            status.status = mtc_ugv_msgs::NavStatus::STATUS_REACHED;
            status.info = "HEDEFE ULASILDI (1.5m icinde)";
            status_pub_.publish(status);
            active_goal_ = false;

            geometry_msgs::Twist stop_cmd;
            cmd_pub_.publish(stop_cmd);
            ROS_INFO("HEDEFE BASARIYLA VARILDI! Kalan Mesafe: %.2f m", dist);
        } else {
            status.status = mtc_ugv_msgs::NavStatus::STATUS_ACTIVE;
            status_pub_.publish(status);

            geometry_msgs::Twist cmd;
            cmd.linear.x = target_speed_;
            cmd.angular.z = 0.0; // Basit yönelim hesabı
            cmd_pub_.publish(cmd);
        }
    }

private:
    ros::NodeHandle nh_;
    ros::Publisher cmd_pub_;
    ros::Publisher status_pub_;
    ros::Subscriber gps_sub_;
    ros::Subscriber goal_sub_;
    ros::Timer timer_;

    bool active_goal_;
    double target_lat_, target_lon_, target_speed_;
    double current_lat_, current_lon_;
    double tolerance_, kp_heading_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "waypoint_follower_node");
    WaypointFollower follower;
    ros::spin();
    return 0;
}
