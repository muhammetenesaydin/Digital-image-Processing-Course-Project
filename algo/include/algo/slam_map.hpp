#pragma once

#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <cstdint>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace algo {

/**
 * @brief Hector SLAM / Ray-Casting 2D Kalıcı Izgara Harita (Persistent SLAM Map).
 * LiDAR ışınlarını Bresenham çizgi algoritması ile izler;
 * robot gezdikçe boş alanları (0) ve engelleri (100) kalıcı olarak hafızaya kaydeder.
 */
class SlamMap {
public:
    SlamMap(int width_cells = 600, int height_cells = 600, float resolution_m = 0.1f)
        : width_(width_cells), height_(height_cells), resolution_(resolution_m) {
        // -1: Bilinmeyen alan (Unknown)
        grid_.resize(width_ * height_, -1);
    }

    void update_scan(double robot_x, double robot_y, double robot_yaw,
                     const sensor_msgs::msg::LaserScan::ConstSharedPtr& scan) {
        if (!scan) return;

        int start_cx, start_cy;
        if (!world_to_cell(robot_x, robot_y, start_cx, start_cy)) return;

        float angle = scan->angle_min;
        for (size_t i = 0; i < scan->ranges.size(); i += 2) { // 2 adımla hızlı ve hassas tarama
            float r = scan->ranges[i];
            if (std::isfinite(r) && r > 0.2f && r < 12.0f) {
                double global_angle = robot_yaw + angle;
                double end_x = robot_x + r * std::cos(global_angle);
                double end_y = robot_y + r * std::sin(global_angle);

                int end_cx, end_cy;
                if (world_to_cell(end_x, end_y, end_cx, end_cy)) {
                    // Işın boyundaki serbest alanları temizle (Free space ray-tracing)
                    ray_trace(start_cx, start_cy, end_cx, end_cy);
                    // Işının bittiği hücreyi kesin engel yap
                    grid_[to_index(end_cx, end_cy)] = 100;
                }
            }
            angle += scan->angle_increment * 2;
        }
    }

    nav_msgs::msg::OccupancyGrid to_ros_msg(const std::string& frame_id, const rclcpp::Time& stamp) const {
        nav_msgs::msg::OccupancyGrid msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = frame_id;

        msg.info.resolution = resolution_;
        msg.info.width = width_;
        msg.info.height = height_;

        msg.info.origin.position.x = -(width_ * resolution_) / 2.0;
        msg.info.origin.position.y = -(height_ * resolution_) / 2.0;
        msg.info.origin.position.z = 0.0;
        msg.info.origin.orientation.w = 1.0;

        msg.data = grid_;
        return msg;
    }

    bool is_occupied(double world_x, double world_y) const {
        int cx, cy;
        if (!world_to_cell(world_x, world_y, cx, cy)) return false;
        return grid_[to_index(cx, cy)] > 50;
    }

private:
    bool world_to_cell(double wx, double wy, int& cx, int& cy) const {
        cx = static_cast<int>(std::round((wx + (width_ * resolution_) / 2.0) / resolution_));
        cy = static_cast<int>(std::round((wy + (height_ * resolution_) / 2.0) / resolution_));
        return (cx >= 0 && cx < width_ && cy >= 0 && cy < height_);
    }

    int to_index(int cx, int cy) const {
        return cy * width_ + cx;
    }

    // Bresenham Ray-Casting: Işının geçtiği hücreleri 0 (boş) yapar
    void ray_trace(int x0, int y0, int x1, int y1) {
        int dx = std::abs(x1 - x0);
        int dy = std::abs(y1 - y0);
        int sx = (x0 < x1) ? 1 : -1;
        int sy = (y0 < y1) ? 1 : -1;
        int err = dx - dy;

        int curr_x = x0;
        int curr_y = y0;

        while (curr_x != x1 || curr_y != y1) {
            if (curr_x >= 0 && curr_x < width_ && curr_y >= 0 && curr_y < height_) {
                int idx = to_index(curr_x, curr_y);
                // Eğer daha önce engel olarak işaretlenmemişse boş (0) yap
                if (grid_[idx] != 100) {
                    grid_[idx] = 0;
                }
            }
            int e2 = 2 * err;
            if (e2 > -dy) {
                err -= dy;
                curr_x += sx;
            }
            if (e2 < dx) {
                err += dx;
                curr_y += sy;
            }
        }
    }

    int width_;
    int height_;
    float resolution_;
    std::vector<int8_t> grid_;
};

} // namespace algo

