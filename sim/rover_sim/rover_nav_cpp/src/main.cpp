#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "rover_nav_cpp/rover_navigator.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rover_nav::RoverNavigator>();

    try {
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(node->get_logger(), "Düğüm istisnası: %s", e.what());
    }

    node->stop();
    rclcpp::shutdown();
    return 0;
}

