#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Float64.h>

class MotorController {
public:
    MotorController() : nh_("~") {
        nh_.param<double>("max_linear_speed", max_speed_, 2.77);
        nh_.param<double>("min_linear_speed", min_speed_, 0.55);
        nh_.param<double>("wheel_base", wheel_base_, 0.75);

        cmd_sub_ = nh_.subscribe("/cmd_vel", 10, &MotorController::cmdCallback, this);
        odom_pub_ = nh_.advertise<nav_msgs::Odometry>("/odom", 10);

        ROS_INFO("Motor Controller initialized. Speed limits: %.2f - %.2f m/s", min_speed_, max_speed_);
    }

    void cmdCallback(const geometry_msgs::Twist::ConstPtr& msg) {
        double v = msg->linear.x;
        double w = msg->angular.z;

        // Calculate left & right wheel speeds (Differential / Swerve drive model)
        double v_left = v - (w * wheel_base_ / 2.0);
        double v_right = v + (w * wheel_base_ / 2.0);

        ROS_DEBUG("Motor Command -> Left: %.2f m/s, Right: %.2f m/s", v_left, v_right);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber cmd_sub_;
    ros::Publisher odom_pub_;
    double max_speed_, min_speed_, wheel_base_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "motor_controller_node");
    MotorController controller;
    ros::spin();
    return 0;
}
