#pragma once

#include <string>

namespace rover_nav {

struct Waypoint {
    double x{0.0};
    double y{0.0};
    double speed{1.0};
    double radius{1.5};
    std::string name;

    Waypoint() = default;
    Waypoint(double px, double py, double spd = 1.0, double rad = 1.5, const std::string& nm = "")
        : x(px), y(py), speed(spd), radius(rad), name(nm) {}
};

} // namespace rover_nav

