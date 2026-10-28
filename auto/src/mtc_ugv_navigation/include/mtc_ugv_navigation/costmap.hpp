#pragma once

#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <cstdint>

#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/Point.h>
#include <std_msgs/ColorRGBA.h>

namespace mtc_ugv_navigation {

/**
 * @brief 2D Izgara Harita (Local Occupancy Grid Map).
 * Aracın merkezde (base_link) olduğu yerel koordinat sisteminde çalışır.
 * Hücre Değerleri:
 *   0   : Boş, güvenli sürülebilir alan
 *   100 : Engel veya Şerit Sınırı (Aşılmaz nesne / Duvar)
 *   50  : Güvenlik şişirme bölgesi (Inflation zone - aracın yaklaşmaması gereken tampon)
 */
class Costmap {
public:
    Costmap(int width_cells = 160, int height_cells = 160, float resolution_m = 0.1f)
        : width_(width_cells), height_(height_cells), resolution_(resolution_m) {
        grid_.resize(width_ * height_, 0);
    }

    void clear() {
        std::fill(grid_.begin(), grid_.end(), 0);
    }

    bool metric_to_cell(float x_m, float y_m, int& cx, int& cy) const {
        // Robot merkezde (width_/2, height_/2)
        cx = static_cast<int>(std::round(x_m / resolution_)) + (width_ / 2);
        cy = static_cast<int>(std::round(y_m / resolution_)) + (height_ / 2);
        return (cx >= 0 && cx < width_ && cy >= 0 && cy < height_);
    }

    bool set_obstacle(float x_m, float y_m, int8_t cost = 100) {
        int cx, cy;
        if (!metric_to_cell(x_m, y_m, cx, cy)) {
            return false;
        }
        grid_[to_index(cx, cy)] = cost;
        return true;
    }

    /**
     * @brief Engellerin ve şeritlerin etrafına robot genişliği kadar güvenlik çemberi ekler.
     */
    void inflate(float radius_m) {
        int r_cells = static_cast<int>(std::ceil(radius_m / resolution_));
        if (r_cells <= 0) return;

        std::vector<int8_t> inflated = grid_;

        for (int y = 0; y < height_; ++y) {
            for (int x = 0; x < width_; ++x) {
                if (grid_[to_index(x, y)] == 100) {
                    for (int dy = -r_cells; dy <= r_cells; ++dy) {
                        for (int dx = -r_cells; dx <= r_cells; ++dx) {
                            if (dx * dx + dy * dy <= r_cells * r_cells) {
                                int nx = x + dx;
                                int ny = y + dy;
                                if (nx >= 0 && nx < width_ && ny >= 0 && ny < height_) {
                                    int idx = to_index(nx, ny);
                                    if (inflated[idx] < 100) {
                                        inflated[idx] = 50; // Güvenlik tamponu maliyeti
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        grid_ = std::move(inflated);
    }

    nav_msgs::OccupancyGrid to_ros_msg(const std::string& frame_id, const ros::Time& stamp) const {
        nav_msgs::OccupancyGrid msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = frame_id;

        msg.info.resolution = resolution_;
        msg.info.width = width_;
        msg.info.height = height_;

        // Harita orijini: Robot merkezde olacak şekilde sol alt köşe
        msg.info.origin.position.x = -(width_ * resolution_) / 2.0;
        msg.info.origin.position.y = -(height_ * resolution_) / 2.0;
        msg.info.origin.position.z = 0.0;
        msg.info.origin.orientation.w = 1.0;

        msg.data = grid_;
        return msg;
    }

    visualization_msgs::MarkerArray to_marker_msg(const std::string& frame_id, const ros::Time& stamp) const {
        visualization_msgs::MarkerArray marker_array;

        // 1. Kesin Engeller (Kırmızı Küpler)
        visualization_msgs::Marker obst_marker;
        obst_marker.header.frame_id = frame_id;
        obst_marker.header.stamp = stamp;
        obst_marker.ns = "obstacles";
        obst_marker.id = 0;
        obst_marker.type = visualization_msgs::Marker::CUBE_LIST;
        obst_marker.action = visualization_msgs::Marker::ADD;
        obst_marker.scale.x = resolution_ * 0.9;
        obst_marker.scale.y = resolution_ * 0.9;
        obst_marker.scale.z = 0.2;
        obst_marker.color.r = 1.0f;
        obst_marker.color.g = 0.1f;
        obst_marker.color.b = 0.1f;
        obst_marker.color.a = 0.9f;

        // 2. Güvenlik Şişirme Bölgesi (Sarı / Yarı Saydam Küpler)
        visualization_msgs::Marker inf_marker;
        inf_marker.header.frame_id = frame_id;
        inf_marker.header.stamp = stamp;
        inf_marker.ns = "inflation";
        inf_marker.id = 1;
        inf_marker.type = visualization_msgs::Marker::CUBE_LIST;
        inf_marker.action = visualization_msgs::Marker::ADD;
        inf_marker.scale.x = resolution_ * 0.9;
        inf_marker.scale.y = resolution_ * 0.9;
        inf_marker.scale.z = 0.05;
        inf_marker.color.r = 1.0f;
        inf_marker.color.g = 0.8f;
        inf_marker.color.b = 0.0f;
        inf_marker.color.a = 0.35f;

        float origin_x = -(width_ * resolution_) / 2.0f;
        float origin_y = -(height_ * resolution_) / 2.0f;

        for (int y = 0; y < height_; ++y) {
            for (int x = 0; x < width_; ++x) {
                int8_t val = grid_[to_index(x, y)];
                if (val == 0) continue;

                geometry_msgs::Point p;
                p.x = origin_x + (x + 0.5f) * resolution_;
                p.y = origin_y + (y + 0.5f) * resolution_;

                if (val == 100) {
                    p.z = 0.1f;
                    obst_marker.points.push_back(p);
                } else if (val == 50) {
                    p.z = 0.025f;
                    inf_marker.points.push_back(p);
                }
            }
        }

        marker_array.markers.push_back(obst_marker);
        marker_array.markers.push_back(inf_marker);
        return marker_array;
    }

private:
    int to_index(int cx, int cy) const {
        return cy * width_ + cx;
    }

    int width_;
    int height_;
    float resolution_;
    std::vector<int8_t> grid_;
};

} // namespace mtc_ugv_navigation

