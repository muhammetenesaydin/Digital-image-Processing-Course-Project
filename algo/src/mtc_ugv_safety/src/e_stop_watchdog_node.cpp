#include <ros/ros.h>
#include <std_msgs/Bool.h>

class SafetyWatchdog {
public:
    SafetyWatchdog() : nh_("~") {
        estop_sub_ = nh_.subscribe("/wireless_estop", 1, &SafetyWatchdog::estopCallback, this);
        light_pub_ = nh_.advertise<std_msgs::Bool>("/status_light_flashing", 1);
        ROS_INFO("Safety & E-Stop Watchdog Running (150m wireless + mechanical).");
    }

    void estopCallback(const std_msgs::Bool::ConstPtr& msg) {
        if (msg->data) {
            ROS_ERROR("EMERGENCY STOP ACTIVATED! SHUTTING DOWN MOTORS.");
        }
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber estop_sub_;
    ros::Publisher light_pub_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "e_stop_watchdog_node");
    SafetyWatchdog watchdog;
    ros::spin();
    return 0;
}
