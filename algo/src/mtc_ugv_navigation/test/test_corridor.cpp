#include <iostream>
#include <cmath>

struct CorridorRef {
    double target_yaw;
    double cross_track_err;
};

inline CorridorRef get_corridor_ref(double x, double y) {
    CorridorRef ref;
    double xc, yc, tangent;
    if (x >= 19.0 && y <= -9.0) {
        double phi = std::atan2(y - (-9.0), x - 19.0);
        tangent = phi + M_PI / 2.0;
        double r = std::hypot(x - 19.0, y - (-9.0));
        ref.cross_track_err = 6.0 - r; // + = sola (içe doğru)
        ref.target_yaw = tangent;
    } else if (x >= 19.0 && y >= 9.0) {
        double phi = std::atan2(y - 9.0, x - 19.0);
        tangent = phi + M_PI / 2.0;
        double r = std::hypot(x - 19.0, y - 9.0);
        ref.cross_track_err = 6.0 - r;
        ref.target_yaw = tangent;
    } else if (x <= -19.0 && y >= 9.0) {
        double phi = std::atan2(y - 9.0, x - (-19.0));
        tangent = phi + M_PI / 2.0;
        double r = std::hypot(x - (-19.0), y - 9.0);
        ref.cross_track_err = 6.0 - r;
        ref.target_yaw = tangent;
    } else if (x <= -19.0 && y <= -9.0) {
        double phi = std::atan2(y - (-9.0), x - (-19.0));
        tangent = phi + M_PI / 2.0;
        double r = std::hypot(x - (-19.0), y - (-9.0));
        ref.cross_track_err = 6.0 - r;
        ref.target_yaw = tangent;
    } else if (y < 0 && std::abs(x) < 19.0) {
        // Güney düzlüğü: hedef y = -15
        ref.cross_track_err = y - (-15.0); // y > -15 ise sola (içe) sapmış
        ref.target_yaw = 0.0;
    } else if (x > 0 && std::abs(y) < 9.0) {
        // Doğu düzlüğü: hedef x = 25
        ref.cross_track_err = 25.0 - x; // x < 25 ise sola (içe) sapmış
        ref.target_yaw = M_PI / 2.0;
    } else if (y > 0 && std::abs(x) < 19.0) {
        // Kuzey düzlüğü: hedef y = 15
        ref.cross_track_err = 15.0 - y; // y < 15 ise sola (içe) sapmış
        ref.target_yaw = M_PI;
    } else {
        // Batı düzlüğü: hedef x = -25
        ref.cross_track_err = x - (-25.0); // x > -25 ise sola (içe) sapmış
        ref.target_yaw = -M_PI / 2.0;
    }
    // Stanley düzeltmesi
    ref.target_yaw = std::remainder(ref.target_yaw - std::atan(0.4 * ref.cross_track_err), 2.0 * M_PI);
    return ref;
}

int main() {
    auto r1 = get_corridor_ref(0, -15);
    std::cout << "At (0, -15): target_yaw=" << r1.target_yaw * 180 / M_PI << " err=" << r1.cross_track_err << std::endl;

    auto r2 = get_corridor_ref(0, -14); // 1m left
    std::cout << "At (0, -14): target_yaw=" << r2.target_yaw * 180 / M_PI << " err=" << r2.cross_track_err << std::endl;

    auto r3 = get_corridor_ref(19, -15); // corner start
    std::cout << "At (19, -15): target_yaw=" << r3.target_yaw * 180 / M_PI << " err=" << r3.cross_track_err << std::endl;

    auto r4 = get_corridor_ref(25, -9); // corner end
    std::cout << "At (25, -9): target_yaw=" << r4.target_yaw * 180 / M_PI << " err=" << r4.cross_track_err << std::endl;

    auto r5 = get_corridor_ref(25, 0); // East straight
    std::cout << "At (25, 0): target_yaw=" << r5.target_yaw * 180 / M_PI << " err=" << r5.cross_track_err << std::endl;
    return 0;
}
