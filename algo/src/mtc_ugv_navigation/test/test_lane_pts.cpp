#include <iostream>
#include "mtc_ugv_perception/lane_perception.hpp"

using namespace mtc_ugv_perception;

int main() {
    CameraModel cam;
    cam.configure(1280, 720, 1.91986);
    cam.height = 0.72;

    // Robot at (0, -15), yaw = 0.
    // Line at y = -17 (2m to the right -> py = -2.0)
    // Line at y = -13 (2m to the left -> py = +2.0)
    // In front of robot at px = 3.0m:
    double u_left, v_left, u_right, v_right;
    cam.base_to_pixel(3.0, 2.0, u_left, v_left);
    cam.base_to_pixel(3.0, -2.0, u_right, v_right);

    std::cout << "Left line (px=3, py=+2): u=" << u_left << " v=" << v_left << std::endl;
    std::cout << "Right line (px=3, py=-2): u=" << u_right << " v=" << v_right << std::endl;

    double rx, ry;
    cam.pixel_to_base(u_left, v_left, rx, ry);
    std::cout << "Reconstructed left: px=" << rx << " py=" << ry << std::endl;
    cam.pixel_to_base(u_right, v_right, rx, ry);
    std::cout << "Reconstructed right: px=" << rx << " py=" << ry << std::endl;
    return 0;
}
