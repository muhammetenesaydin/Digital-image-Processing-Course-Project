#pragma once

#include <vector>
#include <cmath>
#include <algorithm>
#include <string>
#include <cstdint>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace mtc_ugv_navigation {

struct Pose2D {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
};

inline double normalize_angle_pi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

/**
 * @brief Hector SLAM tarzı 2D SLAM (kalıcı olasılıksal ızgara + tarama eşleştirme).
 *
 * Çalışma prensibi (Kohlbrecher et al. "Hector SLAM" ile aynı yöntem):
 *  1. Odometri farkıyla poz tahmini yapılır (SLAM pozu ⊕ odometri deltası).
 *  2. LiDAR uç noktaları, ızgara haritasında bilineer interpolasyonlu doluluk olasılığı
 *     M(P) üzerinde Gauss-Newton ile hizalanır:  min Σ (1 - M(P_i(ξ)))².
 *  3. Eşleştirme, tahmin pozuna yumuşak bir ön bilgi (prior) ile bağlanır; böylece
 *     çevrede özellik azsa (seyrek engel) poz odometriye yakın kalır, kötü koşullanmış
 *     Hessian durumunda eşleştirme reddedilir.
 *  4. Düzeltilmiş pozla harita Bresenham ışın izleme ile güncellenir.
 */
class SlamMap {
public:
    SlamMap(int width_cells = 800, int height_cells = 800, float resolution_m = 0.1f)
        : width_(width_cells), height_(height_cells), resolution_(resolution_m) {
        log_odds_.assign(static_cast<size_t>(width_) * height_, 0.0f);
        prob_.assign(static_cast<size_t>(width_) * height_, 0.5f);
        lane_grid_.assign(static_cast<size_t>(width_) * height_, 0);
    }

    const Pose2D& pose() const { return pose_; }
    bool last_match_ok() const { return matched_; }
    double last_correction_xy() const { return last_corr_xy_; }
    double last_correction_yaw() const { return last_corr_yaw_; }
    int scan_count() const { return scan_count_; }
    bool use_scan_matching{false};  // true: deneysel Hector tarama eslestirme; false: EKF odometrisine tam kilitli (sifir kayma)

    /**
     * @brief Yeni LiDAR taramasını işler ve düzeltilmiş (SLAM) pozu döndürür.
     * @param odom Odometriden gelen anlık poz.
     */
    Pose2D process_scan(const Pose2D& odom, const sensor_msgs::msg::LaserScan& scan) {
        std::lock_guard<std::mutex> lock(map_mutex_);
        std::vector<Pt> pts;
        pts.reserve(scan.ranges.size());
        const float r_lo = scan.range_min + 0.05f;
        const float r_hi = std::min(scan.range_max - 0.2f, 20.0f);
        float angle = scan.angle_min;
        for (size_t i = 0; i < scan.ranges.size(); ++i, angle += scan.angle_increment) {
            float r = scan.ranges[i];
            if (std::isfinite(r) && r > r_lo && r < r_hi) {
                pts.push_back({r * std::cos(angle), r * std::sin(angle)});
            }
        }

        if (!use_scan_matching) {
            // Güvenilir EKF odometrisine tam kilitli haritalama (açısal kayma ve hayalet katmanlar sıfırlanır)
            pose_ = odom;
            prev_odom_ = odom;
            initialized_ = true;
            matched_ = true;
            last_corr_xy_ = 0.0;
            last_corr_yaw_ = 0.0;
        } else {
            if (!initialized_) {
                pose_ = odom;
                prev_odom_ = odom;
                initialized_ = true;
            } else {
                // Odometri deltası (önceki odom çerçevesinde) → SLAM pozuna uygula
                double dx = odom.x - prev_odom_.x;
                double dy = odom.y - prev_odom_.y;
                double c = std::cos(prev_odom_.yaw), s = std::sin(prev_odom_.yaw);
                double lx = c * dx + s * dy;
                double ly = -s * dx + c * dy;
                double lyaw = normalize_angle_pi(odom.yaw - prev_odom_.yaw);

                double cp = std::cos(pose_.yaw), sp = std::sin(pose_.yaw);
                pose_.x += cp * lx - sp * ly;
                pose_.y += sp * lx + cp * ly;
                pose_.yaw = normalize_angle_pi(pose_.yaw + lyaw);
                prev_odom_ = odom;
            }

            matched_ = false;
            last_corr_xy_ = 0.0;
            last_corr_yaw_ = 0.0;
            if (scan_count_ >= 3 && pts.size() >= 20) {
                matched_ = match(pts);
            }
        }

        integrate(pts, scan);
        ++scan_count_;
        return pose_;
    }

    /** Geriye dönük uyumluluk (waypoint düğümü): odometri pozu + tarama ile haritayı günceller. */
    Pose2D update_scan(double ox, double oy, double oyaw,
                       const sensor_msgs::msg::LaserScan::ConstSharedPtr& scan) {
        if (!scan) return pose_;
        return process_scan(Pose2D{ox, oy, oyaw}, *scan);
    }

    nav_msgs::msg::OccupancyGrid to_ros_msg(const std::string& frame_id, const rclcpp::Time& stamp) const {
        std::lock_guard<std::mutex> lock(map_mutex_);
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

        msg.data.resize(log_odds_.size());
        for (size_t i = 0; i < log_odds_.size(); ++i) {
            if (lane_grid_[i] >= 6) {
                // Kamera tarafından en az 6 karede teyit edilen gerçek ince yol sınır çizgisi (Siyah)
                msg.data[i] = 100;
            } else if (std::abs(log_odds_[i]) < 0.05f) {
                msg.data[i] = -1;  // bilinmiyor (gri)
            } else {
                msg.data[i] = static_cast<int8_t>(std::lround(prob_[i] * 100.0f));
            }
        }
        return msg;
    }

    struct Point2D { double x; double y; };

    /** Test/debug: hücre doluluk olasılığı. */
    float prob_at_world(double wx, double wy) const {
        std::lock_guard<std::mutex> lock(map_mutex_);
        int cx, cy;
        if (!world_to_cell(wx, wy, cx, cy)) return 0.5f;
        return prob_[static_cast<size_t>(cy) * width_ + cx];
    }

    /** Kamera şerit veya yol sınır noktalarını haritaya kalıcı olarak ekler (kare başına tekil sayım) */
    void add_lane_points(const std::vector<Point2D>& pts) {
        std::lock_guard<std::mutex> lock(map_mutex_);
        std::vector<int> idx;
        idx.reserve(pts.size());
        for (const auto& p : pts) {
            int cx, cy;
            if (world_to_cell(p.x, p.y, cx, cy)) {
                idx.push_back(cy * width_ + cx);
            }
        }
        std::sort(idx.begin(), idx.end());
        idx.erase(std::unique(idx.begin(), idx.end()), idx.end());
        for (int i : idx) {
            if (lane_grid_[i] < 30) {
                lane_grid_[i]++;
            }
        }
    }

    /** Tekil nokta ekleme */
    void add_lane_point(double wx, double wy) {
        std::lock_guard<std::mutex> lock(map_mutex_);
        int cx, cy;
        if (!world_to_cell(wx, wy, cx, cy)) return;
        size_t idx = static_cast<size_t>(cy) * width_ + cx;
        if (lane_grid_[idx] < 30) {
            lane_grid_[idx]++;
        }
    }

    /** Aracın fiziksel olarak geçtiği alanda yanlış siyah şerit/engel izlerini temizler */
    void clear_robot_footprint(double wx, double wy, double radius_m = 0.55) {
        std::lock_guard<std::mutex> lock(map_mutex_);
        int r_cx, r_cy;
        if (!world_to_cell(wx, wy, r_cx, r_cy)) return;
        const int r_cells = std::max(1, static_cast<int>(std::ceil(radius_m / resolution_)));
        for (int dy = -r_cells; dy <= r_cells; ++dy) {
            for (int dx = -r_cells; dx <= r_cells; ++dx) {
                if (dx * dx + dy * dy > r_cells * r_cells) continue;
                int cx = r_cx + dx;
                int cy = r_cy + dy;
                if (cx < 0 || cx >= width_ || cy < 0 || cy >= height_) continue;
                size_t idx = static_cast<size_t>(cy) * width_ + cx;
                lane_grid_[idx] = 0;
                update_cell(cx, cy, -1.5f);
            }
        }
    }

    /** Kamera şerit veya dış engel noktasını haritaya ekleme (uyumluluk) */
    void add_world_point(double wx, double wy, float delta = 0.85f) {
        (void)delta;
        add_lane_point(wx, wy);
    }

private:
    struct Pt { double x; double y; };

    bool world_to_cell(double wx, double wy, int& cx, int& cy) const {
        cx = static_cast<int>(std::lround(wx / resolution_)) + (width_ / 2);
        cy = static_cast<int>(std::lround(wy / resolution_)) + (height_ / 2);
        return (cx >= 0 && cx < width_ && cy >= 0 && cy < height_);
    }

    void update_cell(int cx, int cy, float delta) {
        if (cx < 0 || cx >= width_ || cy < 0 || cy >= height_) return;
        size_t idx = static_cast<size_t>(cy) * width_ + cx;
        float lo = std::max(-5.0f, std::min(5.0f, log_odds_[idx] + delta));
        log_odds_[idx] = lo;
        prob_[idx] = 1.0f / (1.0f + std::exp(-lo));
    }

    // Bilineer interpolasyon: doluluk olasılığı ve gradyanı (hücre birimi başına).
    bool interp(double gx, double gy, double& m, double& dmx, double& dmy) const {
        int x0 = static_cast<int>(std::floor(gx));
        int y0 = static_cast<int>(std::floor(gy));
        if (x0 < 0 || y0 < 0 || x0 + 1 >= width_ || y0 + 1 >= height_) return false;
        double fx = gx - x0, fy = gy - y0;
        size_t i00 = static_cast<size_t>(y0) * width_ + x0;
        double p00 = prob_[i00];
        double p10 = prob_[i00 + 1];
        double p01 = prob_[i00 + width_];
        double p11 = prob_[i00 + width_ + 1];
        m = (1 - fy) * ((1 - fx) * p00 + fx * p10) + fy * ((1 - fx) * p01 + fx * p11);
        dmx = (1 - fy) * (p10 - p00) + fy * (p11 - p01);
        dmy = (1 - fx) * (p01 - p00) + fx * (p11 - p10);
        return true;
    }

    static bool solve3(double H[3][3], const double b[3], double out[3]) {
        double a[3][4];
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) a[i][j] = H[i][j];
            a[i][3] = b[i];
        }
        for (int col = 0; col < 3; ++col) {
            int piv = col;
            for (int r = col + 1; r < 3; ++r)
                if (std::abs(a[r][col]) > std::abs(a[piv][col])) piv = r;
            if (std::abs(a[piv][col]) < 1e-9) return false;
            if (piv != col) for (int j = 0; j < 4; ++j) std::swap(a[piv][j], a[col][j]);
            for (int r = col + 1; r < 3; ++r) {
                double f = a[r][col] / a[col][col];
                for (int j = col; j < 4; ++j) a[r][j] -= f * a[col][j];
            }
        }
        for (int i = 2; i >= 0; --i) {
            double s = a[i][3];
            for (int j = i + 1; j < 3; ++j) s -= a[i][j] * out[j];
            out[i] = s / a[i][i];
        }
        return true;
    }

    // Gauss-Newton tarama eşleştirme (Hector). Başarılıysa pose_ güncellenir.
    bool match(const std::vector<Pt>& pts) {
        const Pose2D pred = pose_;
        Pose2D xi = pose_;
        const double lam_xy = 4.0;    // konum ön bilgi ağırlığı
        const double lam_yaw = 40.0;  // yön ön bilgi ağırlığı
        int hits_final = 0;
        int used_final = 0;

        for (int it = 0; it < 10; ++it) {
            double H[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
            double b[3] = {0, 0, 0};
            int used = 0, hits = 0;
            double cy = std::cos(xi.yaw), sy = std::sin(xi.yaw);

            for (const auto& p : pts) {
                double wx = xi.x + cy * p.x - sy * p.y;
                double wy = xi.y + sy * p.x + cy * p.y;
                double gx = wx / resolution_ + width_ / 2.0;
                double gy = wy / resolution_ + height_ / 2.0;
                double m, dmx, dmy;
                if (!interp(gx, gy, m, dmx, dmy)) continue;
                dmx /= resolution_;
                dmy /= resolution_;
                double dpx = -sy * p.x - cy * p.y;
                double dpy = cy * p.x - sy * p.y;
                double J[3] = {dmx, dmy, dmx * dpx + dmy * dpy};
                double r = 1.0 - m;
                for (int i = 0; i < 3; ++i) {
                    b[i] += J[i] * r;
                    for (int j = 0; j < 3; ++j) H[i][j] += J[i] * J[j];
                }
                ++used;
                if (m > 0.6) ++hits;
            }
            used_final = used;
            hits_final = hits;
            if (used < 20) return false;

            // Tahmin pozuna yumuşak bağ (MAP)
            H[0][0] += lam_xy;
            H[1][1] += lam_xy;
            H[2][2] += lam_yaw;
            b[0] -= lam_xy * (xi.x - pred.x);
            b[1] -= lam_xy * (xi.y - pred.y);
            b[2] -= lam_yaw * normalize_angle_pi(xi.yaw - pred.yaw);

            double d[3];
            if (!solve3(H, b, d)) return false;
            xi.x += d[0];
            xi.y += d[1];
            xi.yaw = normalize_angle_pi(xi.yaw + d[2]);
            if (std::hypot(d[0], d[1]) < 1e-3 && std::abs(d[2]) < 1e-3) break;
        }

        double corr_xy = std::hypot(xi.x - pred.x, xi.y - pred.y);
        double corr_yaw = std::abs(normalize_angle_pi(xi.yaw - pred.yaw));
        // Yetersiz harita örtüşmesi veya aşırı büyük düzeltme → reddet
        if (hits_final < 15 || hits_final < 0.15 * static_cast<double>(used_final)) return false;
        if (corr_xy > 0.5 || corr_yaw > 0.25) return false;

        pose_ = xi;
        last_corr_xy_ = corr_xy;
        last_corr_yaw_ = corr_yaw;
        return true;
    }

    void integrate(const std::vector<Pt>& pts, const sensor_msgs::msg::LaserScan& scan) {
        (void)scan;
        int r_cx, r_cy;
        if (!world_to_cell(pose_.x, pose_.y, r_cx, r_cy)) return;
        double cy = std::cos(pose_.yaw), sy = std::sin(pose_.yaw);
        for (const auto& p : pts) {
            double wx = pose_.x + cy * p.x - sy * p.y;
            double wy = pose_.y + sy * p.x + cy * p.y;
            int h_cx, h_cy;
            if (!world_to_cell(wx, wy, h_cx, h_cy)) continue;
            ray_trace_free(r_cx, r_cy, h_cx, h_cy);
            update_cell(h_cx, h_cy, 0.85f);
        }
    }

    void ray_trace_free(int x0, int y0, int x1, int y1) {
        int dx = std::abs(x1 - x0);
        int dy = std::abs(y1 - y0);
        int sx = (x0 < x1) ? 1 : -1;
        int sy = (y0 < y1) ? 1 : -1;
        int err = dx - dy;
        int cx = x0, cy = y0;
        while (cx != x1 || cy != y1) {
            size_t idx = static_cast<size_t>(cy) * width_ + cx;
            // Zemindeki şerit çizgisini havadan geçen LiDAR ışını silmesin (en az 6 kare teyitli)
            if (lane_grid_[idx] < 6) {
                update_cell(cx, cy, -0.4f);
            }
            int e2 = 2 * err;
            if (e2 > -dy) { err -= dy; cx += sx; }
            if (e2 < dx) { err += dx; cy += sy; }
        }
    }

    int width_;
    int height_;
    float resolution_;
    std::vector<float> log_odds_;
    std::vector<float> prob_;
    std::vector<uint8_t> lane_grid_;
    mutable std::mutex map_mutex_;

    Pose2D pose_;
    Pose2D prev_odom_;
    bool initialized_{false};
    bool matched_{false};
    double last_corr_xy_{0.0};
    double last_corr_yaw_{0.0};
    int scan_count_{0};
};

} // namespace mtc_ugv_navigation
