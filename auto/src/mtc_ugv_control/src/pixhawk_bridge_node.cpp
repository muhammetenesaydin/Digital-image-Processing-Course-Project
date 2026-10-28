#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/BatteryState.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/SetMode.h>
#include <std_msgs/Bool.h>
#include <mtc_ugv_msgs/VehicleState.h>
#include <algorithm>

class PixhawkBridge {
public:
    PixhawkBridge() : nh_("~"), is_autonomous_(false), last_cmd_time_(0) {
        // Parametreler
        nh_.param<std::string>("mavros_cmd_topic", mavros_cmd_topic_, "/mavros/setpoint_velocity/cmd_vel_unstamped");
        nh_.param<double>("min_linear_speed", min_linear_speed_, 0.55);
        nh_.param<double>("max_linear_speed", max_linear_speed_, 2.77);
        nh_.param<double>("max_angular_speed", max_angular_speed_, 1.5);
        nh_.param<double>("cmd_timeout_sec", cmd_timeout_sec_, 0.5);

        // Yayıncılar
        cmd_mavros_pub_ = nh_.advertise<geometry_msgs::Twist>(mavros_cmd_topic_, 10);
        vehicle_state_pub_ = nh_.advertise<mtc_ugv_msgs::VehicleState>("/vehicle/state", 10);

        // Abonelikler
        cmd_auto_sub_ = nh_.subscribe("/cmd_vel/auto", 10, &PixhawkBridge::autoCmdCallback, this);
        cmd_teleop_sub_ = nh_.subscribe("/cmd_vel/teleop", 10, &PixhawkBridge::teleopCmdCallback, this);
        mode_switch_sub_ = nh_.subscribe("/vehicle/set_autonomous", 1, &PixhawkBridge::modeSwitchCallback, this);
        mavros_state_sub_ = nh_.subscribe("/mavros/state", 10, &PixhawkBridge::mavrosStateCallback, this);
        battery_sub_ = nh_.subscribe("/mavros/battery", 10, &PixhawkBridge::batteryCallback, this);
        odom_sub_ = nh_.subscribe("/mavros/local_position/odom", 10, &PixhawkBridge::odomCallback, this);

        // E-Stop Aboneliği
        estop_sub_ = nh_.subscribe("/safety/estop_active", 1, &PixhawkBridge::estopCallback, this);

        // 20 Hz Kontrol Döngüsü
        timer_ = nh_.createTimer(ros::Duration(0.05), &PixhawkBridge::controlLoop, this);

        current_state_.mode = "MANUAL";
        current_state_.estop_active = false;
        current_state_.armed = false;

        ROS_INFO("Pixhawk MAVROS Bridge Node Baslatildi.");
    }

    void modeSwitchCallback(const std_msgs::Bool::ConstPtr& msg) {
        is_autonomous_ = msg->data;
        current_state_.mode = is_autonomous_ ? "AUTONOMOUS" : "MANUAL";
        ROS_INFO("Surus Modu Degisti: %s", current_state_.mode.c_str());
    }

    void autoCmdCallback(const geometry_msgs::Twist::ConstPtr& msg) {
        if (is_autonomous_ && !current_state_.estop_active) {
            target_cmd_ = *msg;
            last_cmd_time_ = ros::Time::now();
        }
    }

    void teleopCmdCallback(const geometry_msgs::Twist::ConstPtr& msg) {
        // Manuel sürüş her zaman önceliklidir veya manuel moddayken çalışır
        if (!is_autonomous_ && !current_state_.estop_active) {
            target_cmd_ = *msg;
            last_cmd_time_ = ros::Time::now();
        }
    }

    void mavrosStateCallback(const mavros_msgs::State::ConstPtr& msg) {
        current_state_.armed = msg->armed;
        // Eğer Pixhawk OFFBOARD/GUIDED modunda değilse ROS otomatik kontrol edemez
        if (msg->mode == "MANUAL" || msg->mode == "HOLD") {
            // Pixhawk el ile devralındı
        }
    }

    void batteryCallback(const sensor_msgs::BatteryState::ConstPtr& msg) {
        current_state_.battery_voltage = msg->voltage;
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        current_state_.linear_speed = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
    }

    void estopCallback(const std_msgs::Bool::ConstPtr& msg) {
        current_state_.estop_active = msg->data;
        if (current_state_.estop_active) {
            target_cmd_ = geometry_msgs::Twist(); // Sıfırla
            is_autonomous_ = false;
            current_state_.mode = "ESTOP";
        }
    }

    void controlLoop(const ros::TimerEvent&) {
        geometry_msgs::Twist out_cmd;

        // Zaman aşımı veya E-Stop kontrolü
        if (current_state_.estop_active || (ros::Time::now() - last_cmd_time_).toSec() > cmd_timeout_sec_) {
            out_cmd.linear.x = 0.0;
            out_cmd.angular.z = 0.0;
        } else {
            // Şartnameye uygun hız sınırlandırma (Sadece hareket halindeyken)
            double vx = target_cmd_.linear.x;
            if (std::abs(vx) > 0.05) {
                double sign = (vx > 0) ? 1.0 : -1.0;
                double speed_mag = std::clamp(std::abs(vx), min_linear_speed_, max_linear_speed_);
                out_cmd.linear.x = sign * speed_mag;
            } else {
                out_cmd.linear.x = 0.0;
            }

            out_cmd.angular.z = std::clamp(target_cmd_.angular.z, -max_angular_speed_, max_angular_speed_);
        }

        cmd_mavros_pub_.publish(out_cmd);
        vehicle_state_pub_.publish(current_state_);
    }

private:
    ros::NodeHandle nh_;
    ros::Publisher cmd_mavros_pub_;
    ros::Publisher vehicle_state_pub_;
    ros::Subscriber cmd_auto_sub_;
    ros::Subscriber cmd_teleop_sub_;
    ros::Subscriber mode_switch_sub_;
    ros::Subscriber mavros_state_sub_;
    ros::Subscriber battery_sub_;
    ros::Subscriber odom_sub_;
    ros::Subscriber estop_sub_;
    ros::Timer timer_;

    std::string mavros_cmd_topic_;
    double min_linear_speed_, max_linear_speed_, max_angular_speed_, cmd_timeout_sec_;
    bool is_autonomous_;
    ros::Time last_cmd_time_;
    geometry_msgs::Twist target_cmd_;
    mtc_ugv_msgs::VehicleState current_state_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "pixhawk_bridge_node");
    PixhawkBridge bridge;
    ros::spin();
    return 0;
}
