#include <iostream>
#include <cmath>

int main() {
    // Start pose: (0, -15), yaw = 0
    double x = 0, y = -15;
    double track_yaw = std::atan2(x, -y);
    std::cout << "At (0, -15): track_yaw = " << track_yaw * 180 / M_PI << " deg (East)" << std::endl;

    // Corner: (19, -9)
    x = 19; y = -9;
    track_yaw = std::atan2(x, -y);
    std::cout << "At (19, -9): track_yaw = " << track_yaw * 180 / M_PI << " deg" << std::endl;

    // East straight: (25, 0)
    x = 25; y = 0;
    track_yaw = std::atan2(x, -y);
    std::cout << "At (25, 0): track_yaw = " << track_yaw * 180 / M_PI << " deg (North)" << std::endl;

    // North straight: (0, 15)
    x = 0; y = 15;
    track_yaw = std::atan2(x, -y);
    std::cout << "At (0, 15): track_yaw = " << track_yaw * 180 / M_PI << " deg (West)" << std::endl;

    // West straight: (-25, 0)
    x = -25; y = 0;
    track_yaw = std::atan2(x, -y);
    std::cout << "At (-25, 0): track_yaw = " << track_yaw * 180 / M_PI << " deg (South)" << std::endl;

    return 0;
}
