#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <mtc_ugv_msgs/VehicleState.h>

class SafetyWatchdog {
public:
    SafetyWatchdog() : nh_("~"), is_autonomous_(false), led_toggle_(false) {
        state_sub_ = nh_.subscribe("/vehicle/state", 10, &SafetyWatchdog::vehicleStateCallback, this);
        light_pub_ = nh_.advertise<std_msgs::Bool>("/safety/status_light", 10);
        estop_pub_ = nh_.advertise<std_msgs::Bool>("/safety/estop_active", 10);

        // 2 Hz LED Flaşör Döngüsü (Otonom Modda Yanıp Sönme için)
        timer_ = nh_.createTimer(ros::Duration(0.25), &SafetyWatchdog::lightLoop, this);
        ROS_INFO("Safety & Status Light Watchdog Aktif.");
    }

    void vehicleStateCallback(const mtc_ugv_msgs::VehicleState::ConstPtr& msg) {
        is_autonomous_ = (msg->mode == "AUTONOMOUS");
        if (msg->battery_voltage > 0.0 && msg->battery_voltage < 21.0) {
            ROS_WARN_THROTTLE(10.0, "Kritik Batarya Seviyesi! (%.2f V)", msg->battery_voltage);
        }
    }

    void lightLoop(const ros::TimerEvent&) {
        std_msgs::Bool light_msg;
        if (is_autonomous_) {
            // Şartname: Otonom modda yanıp sönen (flashing) ışık
            led_toggle_ = !led_toggle_;
            light_msg.data = led_toggle_;
        } else {
            // Şartname: Güç açıkken sürekli yanan (solid ON) ışık
            light_msg.data = true;
        }
        light_pub_.publish(light_msg);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber state_sub_;
    ros::Publisher light_pub_;
    ros::Publisher estop_pub_;
    ros::Timer timer_;
    bool is_autonomous_;
    bool led_toggle_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "safety_watchdog_node");
    SafetyWatchdog watchdog;
    ros::spin();
    return 0;
}
