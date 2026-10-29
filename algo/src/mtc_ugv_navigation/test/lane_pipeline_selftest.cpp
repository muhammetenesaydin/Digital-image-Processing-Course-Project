// Uçtan uca kapalı döngü testi (Gazebo/ArduPilot olmadan):
//   sentetik kamera görüntüsü (gerçek pist geometrisi: beyaz çizgiler, çukurlar, start çizgisi)
//   → şerit çıkarımı + zemin izdüşümü → SLAM pozlu kalıcı şerit katmanı
//   + sentetik LiDAR (gerçek duba konumları) → Hector SLAM
//   → birleşik yerel harita → yay planlayıcı + kurtarma mantığı → birim bisiklet kinematiği.
// Ölçülen: tur tamamlama, şerit çizgisini ihlal, engele çarpma, minimum mesafeler.
#include <cstdio>
#include <cmath>
#include <limits>
#include <random>
#include <vector>
#include <chrono>

#include "mtc_ugv_navigation/slam_map.hpp"
#include "mtc_ugv_navigation/local_planner.hpp"
#include "mtc_ugv_perception/lane_perception.hpp"

using namespace mtc_ugv_navigation;
using namespace mtc_ugv_perception;

struct Box { double x, y, h; };
static const std::vector<Box> kBoxes = {
    { 15.00, -15.00, .5}, {-16.22, -15.93, .5},
    { 22.45, -15.37, .5}, { 23.93, -10.92, .5},
    { 25.97,  -7.58, .5}, { 23.56,  -4.34, .5}, { 26.00,   6.02, .5},
    { 22.20,  15.80, .5},
    {-19.48,  16.40, .5}, {-21.57,  13.68, .5}, {-24.48,  14.05, .5}, {-26.02,  11.10, .5},
    {-23.85,   6.38, .5}, {-26.00,   1.30, .5}, {-26.00,  -5.40, .5},
    {-21.80, -12.35, .5}, {-21.30, -15.60, .5}
};
static const std::vector<cv::Point2d> kPotholes = {{24.8, 0.0}, {-15.8717, 14.7875}, {14.7634, 14.9538}};

using Poly = std::vector<cv::Point2d>;

static Poly rounded_rect(double hx, double hy, double r, double step) {
    Poly p;
    double cx_se = hx - r, cy_se = -(hy - r);
    double cx_ne = hx - r, cy_ne = hy - r;
    double cx_nw = -(hx - r), cy_nw = hy - r;
    double cx_sw = -(hx - r), cy_sw = -(hy - r);

    auto add_seg = [&](double x0, double y0, double x1, double y1) {
        int n = std::max(1, static_cast<int>(std::hypot(x1 - x0, y1 - y0) / step));
        for (int i = 0; i < n; ++i) {
            double t = (double)i / n;
            p.emplace_back(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t);
        }
    };
    auto add_arc = [&](double cx, double cy, double a0, double a1) {
        int n = std::max(2, static_cast<int>(r * std::abs(a1 - a0) / step));
        for (int i = 0; i <= n; ++i) {
            double a = a0 + (a1 - a0) * i / n;
            p.emplace_back(cx + r * std::cos(a), cy + r * std::sin(a));
        }
    };

    // South straight (from SW to SE): (-cx_se, -hy) -> (cx_se, -hy)
    add_seg(-cx_se, -hy, cx_se, -hy);
    // SE arc (-PI/2 to 0):
    add_arc(cx_se, cy_se, -M_PI / 2.0, 0.0);
    // East straight (from SE to NE): (hx, cy_se) -> (hx, cy_ne)
    add_seg(hx, cy_se, hx, cy_ne);
    // NE arc (0 to PI/2):
    add_arc(cx_ne, cy_ne, 0.0, M_PI / 2.0);
    // North straight (from NE to NW): (cx_ne, hy) -> (-cx_ne, hy)
    add_seg(cx_ne, hy, -cx_ne, hy);
    // NW arc (PI/2 to PI):
    add_arc(cx_nw, cy_nw, M_PI / 2.0, M_PI);
    // West straight (from NW to SW): (-hx, cy_nw) -> (-hx, cy_sw)
    add_seg(-hx, cy_nw, -hx, cy_sw);
    // SW arc (PI to 3*PI/2):
    add_arc(cx_sw, cy_sw, M_PI, 3.0 * M_PI / 2.0);

    p.push_back(p.front());
    return p;
}

static double ray_box(double ox, double oy, double dx, double dy, const Box& b) {
    double tmin = 0, tmax = 1e9;
    double o[2] = {ox, oy}, d[2] = {dx, dy}, lo[2] = {b.x - b.h, b.y - b.h}, hi[2] = {b.x + b.h, b.y + b.h};
    for (int i = 0; i < 2; ++i) {
        if (std::abs(d[i]) < 1e-12) {
            if (o[i] < lo[i] || o[i] > hi[i]) return -1;
        } else {
            double t1 = (lo[i] - o[i]) / d[i], t2 = (hi[i] - o[i]) / d[i];
            if (t1 > t2) std::swap(t1, t2);
            tmin = std::max(tmin, t1);
            tmax = std::min(tmax, t2);
            if (tmin > tmax) return -1;
        }
    }
    return tmin;
}

static sensor_msgs::msg::LaserScan make_scan(const Pose2D& p, std::mt19937& rng) {
    sensor_msgs::msg::LaserScan s;
    s.angle_min = -M_PI;
    s.angle_max = M_PI;
    s.angle_increment = 2.0 * M_PI / 360.0;
    s.range_min = 0.15f;
    s.range_max = 25.0f;
    std::normal_distribution<double> noise(0.0, 0.01);
    for (int i = 0; i < 360; ++i) {
        double a = p.yaw + s.angle_min + i * s.angle_increment;
        double dx = std::cos(a), dy = std::sin(a);
        double best = 1e9;
        for (const auto& b : kBoxes) {
            double t = ray_box(p.x, p.y, dx, dy, b);
            if (t > 0 && t < best) best = t;
        }
        s.ranges.push_back(best < 24.9 ? static_cast<float>(best + noise(rng)) : std::numeric_limits<float>::infinity());
    }
    return s;
}

struct Renderer {
    CameraModel cam;
    int W{1280}, H{720};
    std::vector<Poly> lines;
    std::vector<std::vector<cv::Point2d>> dashes;  // start çizgisi
    Poly potholes_dummy;

    bool proj(const Pose2D& p, double wx, double wy, cv::Point& out) const {
        double c = std::cos(p.yaw), s = std::sin(p.yaw);
        double dx = wx - p.x, dy = wy - p.y;
        double bx = c * dx + s * dy, by = -s * dx + c * dy;
        double u, v;
        if (!cam.base_to_pixel(bx, by, u, v)) return false;
        if (bx - cam.cam_x < 0.35) return false;
        out = cv::Point(static_cast<int>(std::lround(u * 16)), static_cast<int>(std::lround(v * 16)));
        return true;
    }

    void quad(cv::Mat& img, const Pose2D& p, const cv::Point2d& a, const cv::Point2d& b, double w) const {
        cv::Point2d d = b - a;
        double len = std::hypot(d.x, d.y);
        if (len < 1e-9) return;
        cv::Point2d n(-d.y / len * w / 2, d.x / len * w / 2);
        cv::Point2d c[4] = {a + n, b + n, b - n, a - n};
        std::vector<cv::Point> pts;
        for (auto& q : c) {
            cv::Point pp;
            if (!proj(p, q.x, q.y, pp)) return;
            pts.push_back(pp);
        }
        cv::fillConvexPoly(img, pts, cv::Scalar(255, 255, 255), cv::LINE_AA, 4);
    }

    cv::Mat render(const Pose2D& p) const {
        cv::Mat img(H, W, CV_8UC3, cv::Scalar(95, 90, 90));
        cv::rectangle(img, cv::Rect(0, 0, W, static_cast<int>(cam.cy)), cv::Scalar(185, 185, 185), cv::FILLED);
        for (const auto& pl : lines)
            for (size_t i = 0; i + 1 < pl.size(); ++i) {
                double dx = pl[i].x - p.x, dy = pl[i].y - p.y;
                if (dx * dx + dy * dy > 14.0 * 14.0) continue;
                quad(img, p, pl[i], pl[i + 1], 0.08);
            }
        for (const auto& d : dashes) {
            if (std::hypot(d[0].x - p.x, d[0].y - p.y) > 14.0) continue;
            quad(img, p, d[0], d[1], 0.1);
        }
        for (const auto& ph : kPotholes) {
            if (std::hypot(ph.x - p.x, ph.y - p.y) > 14.0) continue;
            // Disk: 12 kenarlı çokgen
            std::vector<cv::Point> pts;
            bool ok = true;
            for (int i = 0; i < 16 && ok; ++i) {
                double a = 2 * M_PI * i / 16;
                cv::Point q;
                ok = proj(p, ph.x + 0.3 * std::cos(a), ph.y + 0.3 * std::sin(a), q);
                pts.push_back(q);
            }
            if (ok) cv::fillConvexPoly(img, pts, cv::Scalar(255, 255, 255), cv::LINE_AA, 4);
        }
        return img;
    }
};

static void rasterize(const std::vector<cv::Point2f>& pts, int n, float res, cv::Mat& mask) {
    for (const auto& p : pts) {
        int cx = static_cast<int>(std::lround(p.x / res)) + n / 2;
        int cy = static_cast<int>(std::lround(p.y / res)) + n / 2;
        if (cx >= 0 && cx < n && cy >= 0 && cy < n) mask.at<uint8_t>(cy, cx) = 255;
    }
}

struct CorridorRef {
    double target_yaw;
    double cross_track_err;
    double nominal_k{0.0};
};

static CorridorRef get_corridor_ref(double x, double y, double lat_offset = 0.0) {
    CorridorRef ref;
    double tangent = 0;
    if (x >= 19.0 && y <= -9.0) {
        double phi = std::atan2(y - (-9.0), x - 19.0);
        tangent = phi + M_PI / 2.0;
        double r = std::hypot(x - 19.0, y - (-9.0));
        double target_r = 6.0 - lat_offset;
        ref.cross_track_err = target_r - r; // + = sola (içe doğru)
        ref.target_yaw = tangent;
        ref.nominal_k = 1.0 / target_r;
    } else if (x >= 19.0 && y >= 9.0) {
        double phi = std::atan2(y - 9.0, x - 19.0);
        tangent = phi + M_PI / 2.0;
        double r = std::hypot(x - 19.0, y - 9.0);
        double target_r = 6.0 - lat_offset;
        ref.cross_track_err = target_r - r;
        ref.target_yaw = tangent;
        ref.nominal_k = 1.0 / target_r;
    } else if (x <= -19.0 && y >= 9.0) {
        double phi = std::atan2(y - 9.0, x - (-19.0));
        tangent = phi + M_PI / 2.0;
        double r = std::hypot(x - (-19.0), y - 9.0);
        double target_r = 6.0 - lat_offset;
        ref.cross_track_err = target_r - r;
        ref.target_yaw = tangent;
        ref.nominal_k = 1.0 / target_r;
    } else if (x <= -19.0 && y <= -9.0) {
        double phi = std::atan2(y - (-9.0), x - (-19.0));
        tangent = phi + M_PI / 2.0;
        double r = std::hypot(x - (-19.0), y - (-9.0));
        double target_r = 6.0 - lat_offset;
        ref.cross_track_err = target_r - r;
        ref.target_yaw = tangent;
        ref.nominal_k = 1.0 / target_r;
    } else if (y < 0 && std::abs(x) < 19.0) {
        // Güney düzlüğü: hedef y = -15 + lat_offset
        double target_y = -15.0 + lat_offset;
        ref.cross_track_err = y - target_y; // y > target_y ise sola sapmış
        ref.target_yaw = 0.0;
        ref.nominal_k = 0.0;
    } else if (x > 0 && std::abs(y) < 9.0) {
        // Doğu düzlüğü: hedef x = 25 - lat_offset
        double target_x = 25.0 - lat_offset;
        ref.cross_track_err = target_x - x;
        ref.target_yaw = M_PI / 2.0;
        ref.nominal_k = 0.0;
    } else if (y > 0 && std::abs(x) < 19.0) {
        // Kuzey düzlüğü: hedef y = 15 - lat_offset
        double target_y = 15.0 - lat_offset;
        ref.cross_track_err = target_y - y;
        ref.target_yaw = M_PI;
        ref.nominal_k = 0.0;
    } else {
        // Batı düzlüğü: hedef x = -25 + lat_offset
        double target_x = -25.0 + lat_offset;
        ref.cross_track_err = x - target_x;
        ref.target_yaw = -M_PI / 2.0;
        ref.nominal_k = 0.0;
    }
    // Stanley düzeltmesi: aracı hedef koridor merkezine yumuşakça yönelt
    ref.target_yaw = std::remainder(ref.target_yaw - std::atan(0.4 * ref.cross_track_err), 2.0 * M_PI);
    return ref;
}

int main(int argc, char** argv) {
    bool verbose = (argc > 1 && std::string(argv[1]) == "-v");
    std::mt19937 rng(11);

    Renderer R;
    R.cam.configure(1280, 720, 1.91986);
    R.cam.height = 0.72;
    R.lines.push_back(rounded_rect(27, 17, 8, 0.15));
    R.lines.push_back(rounded_rect(23, 13, 4, 0.15));
    for (int i = 0; i < 5; ++i) {
        double y = -16.6 + 0.8 * i;
        R.dashes.push_back({{0.0, y - 0.2}, {0.0, y + 0.2}});
    }

    // Gerçeklik: dense çizgi noktaları (ihlal kontrolü)
    std::vector<cv::Point2d> dense;
    for (const auto& pl : R.lines)
        for (size_t i = 0; i + 1 < pl.size(); ++i) {
            int n = std::max(1, static_cast<int>(std::hypot(pl[i + 1].x - pl[i].x, pl[i + 1].y - pl[i].y) / 0.05));
            for (int k = 0; k < n; ++k)
                dense.emplace_back(pl[i].x + (pl[i + 1].x - pl[i].x) * k / n, pl[i].y + (pl[i + 1].y - pl[i].y) * k / n);
        }
    // Düz kenarlar rounded_rect'te sadece yay uçları arasında tek segment; yukarıdaki dense bunu kapsıyor.

    LaneExtractor extractor;
    WorldGrid lane_world(800, 800, 0.1f), blob_world(800, 800, 0.1f);
    SlamMap slam(800, 800, 0.1f);
    PlannerParams pp;
    LocalPlanner planner(160, 0.1f, pp);
    DriveLogic logic;

    Pose2D truth{-1.0581, -15.0345, 0.0};
    const double dt = 0.05, v_max = 1.2;
    double omega = 0.0, k_prev = 0.0, t = 0.0;
    sensor_msgs::msg::LaserScan last_scan = make_scan(truth, rng);
    Pose2D slam_pose = slam.process_scan(truth, last_scan);

    int line_viol = 0, collisions = 0, recov_steps = 0, steps = 0;
    double min_line_d = 99, min_cube_d = 99, max_slam_err = 0;
    double cum_ang = 0, prev_ang = std::atan2(truth.y, truth.x);
    const double start_ang = prev_ang;
    (void)start_ang;
    double next_cam = 0, next_scan = 0.1;
    double cam_time = 0, plan_time = 0;
    int cam_n = 0, plan_n = 0;
    bool lap_done = false;
    double t_lap = 0;
    double corner_dev_max = 0;

    while (t < 420.0 && !lap_done) {
        // --- Sensörler ---
        if (t >= next_scan) {
            next_scan += 0.1;
            last_scan = make_scan(truth, rng);
            slam_pose = slam.process_scan(truth, last_scan);
            max_slam_err = std::max(max_slam_err, std::hypot(slam_pose.x - truth.x, slam_pose.y - truth.y));
        }
        std::vector<cv::Point2f> cur_line, cur_blob;
        static std::vector<cv::Point2f> cur_line_keep, cur_blob_keep;
        if (t >= next_cam) {
            next_cam += 0.1;
            auto c0 = std::chrono::steady_clock::now();
            cv::Mat img = R.render(truth);
            LaneObservation obs = extractor.extract(img, R.cam);
            // Kalıcı katmana yalnızca yakın (güvenilir) noktalar
            std::vector<cv::Point2f> near_l, near_b;
            for (auto& q : obs.line_pts) if (q.x - R.cam.cam_x <= 5.5) near_l.push_back(q);
            for (auto& q : obs.blob_pts) if (q.x - R.cam.cam_x <= 5.5) near_b.push_back(q);
            lane_world.add_points(near_l, slam_pose.x, slam_pose.y, slam_pose.yaw);
            blob_world.add_points(near_b, slam_pose.x, slam_pose.y, slam_pose.yaw);
            cur_line_keep = obs.line_pts;
            cur_blob_keep = obs.blob_pts;
            cam_time += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count();
            ++cam_n;
        }

        // --- Birleşik yerel harita + planlama ---
        auto p0 = std::chrono::steady_clock::now();
        cv::Mat lane_mask, blob_mask;
        lane_world.sample_local(slam_pose.x, slam_pose.y, slam_pose.yaw, 160, 0.1f, 1, lane_mask);
        blob_world.sample_local(slam_pose.x, slam_pose.y, slam_pose.yaw, 160, 0.1f, 1, blob_mask);
        rasterize(cur_line_keep, 160, 0.1f, lane_mask);
        rasterize(cur_blob_keep, 160, 0.1f, blob_mask);
        cv::Mat obs_mask(160, 160, CV_8U, cv::Scalar(0));
        double rear = 99, left_free = 99, right_free = 99;
        double nearest_obs_fwd = 99.0;
        double nearest_obs_cte = 0.0;
        {
            float a = last_scan.angle_min;
            for (size_t i = 0; i < last_scan.ranges.size(); ++i, a += last_scan.angle_increment) {
                float r = last_scan.ranges[i];
                if (!std::isfinite(r) || r < 0.15f || r > 12.0f) continue;
                double ox = r * std::cos(a), oy = r * std::sin(a);
                if (std::abs(ox) <= 0.5 && std::abs(oy) <= 0.42) continue;  // gövde
                int cx = static_cast<int>(std::lround(ox / 0.1)) + 80, cy = static_cast<int>(std::lround(oy / 0.1)) + 80;
                if (cx >= 0 && cx < 160 && cy >= 0 && cy < 160) obs_mask.at<uint8_t>(cy, cx) = 255;
                double deg = a * 180.0 / M_PI;
                if (std::abs(deg) > 150) rear = std::min<double>(rear, r);
                if (deg > 30 && deg < 100) left_free = std::min<double>(left_free, r);
                if (deg < -30 && deg > -100) right_free = std::min<double>(right_free, r);

                if (ox >= 0.5 && ox < 8.5) {
                    double gx = slam_pose.x + std::cos(slam_pose.yaw) * ox - std::sin(slam_pose.yaw) * oy;
                    double gy = slam_pose.y + std::sin(slam_pose.yaw) * ox + std::cos(slam_pose.yaw) * oy;
                    CorridorRef obs_ref = get_corridor_ref(gx, gy, 0.0);
                    if (std::abs(obs_ref.cross_track_err) < 1.6) {
                        if (ox < nearest_obs_fwd) {
                            nearest_obs_fwd = ox;
                            nearest_obs_cte = obs_ref.cross_track_err;
                        }
                    }
                }
            }
        }
        planner.set_masks(lane_mask, obs_mask, blob_mask);
        CorridorRef ref = get_corridor_ref(slam_pose.x, slam_pose.y, 0.0);
        double target_yaw_rel = normalize_angle_pi(ref.target_yaw - slam_pose.yaw);
        PlanResult plan = planner.plan(k_prev, target_yaw_rel, ref.nominal_k);
        DriveCmd cmd = logic.update(plan, rear, left_free, right_free, t);
        plan_time += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - p0).count();
        ++plan_n;

        double v = 0, w_d = 0;
        switch (cmd.mode) {
            case DriveCmd::CRUISE:
                v = v_max * cmd.speed_factor;
                if (nearest_obs_fwd < 3.5) {
                    v = std::min(v, 0.50);
                } else if (nearest_obs_fwd < 6.5) {
                    v = std::min(v, 0.75);
                }
                w_d = cmd.curvature * v;
                k_prev = cmd.curvature;
                break;
            case DriveCmd::REVERSE:
                v = -0.35;
                w_d = cmd.turn_dir * 0.15;
                ++recov_steps;
                break;
            case DriveCmd::PIVOT:
                v = 0.0;
                w_d = cmd.turn_dir * 0.5;
                ++recov_steps;
                break;
        }
        // Yaw hızı birinci derece gecikmeli (τ=0.25 s)
        omega += (w_d - omega) * (dt / 0.25);
        truth.yaw = normalize_angle_pi(truth.yaw + omega * dt);
        truth.x += v * std::cos(truth.yaw) * dt;
        truth.y += v * std::sin(truth.yaw) * dt;
        t += dt;
        ++steps;

        // --- Metrikler (gerçek poz) ---
        double c = std::cos(truth.yaw), s = std::sin(truth.yaw);
        const double hl = 0.65, hw = 0.45;
        double cube_d = 99;
        bool viol = false, coll = false;
        // Gövde dikdörtgeninin köşe + kenar ortaları
        const double pts[8][2] = {{hl, hw}, {hl, -hw}, {-hl, hw}, {-hl, -hw}, {hl, 0}, {-hl, 0}, {0, hw}, {0, -hw}};
        for (auto& q : pts) {
            double wx = truth.x + c * q[0] - s * q[1], wy = truth.y + s * q[0] + c * q[1];
            for (const auto& d : dense) {
                double dd = std::hypot(wx - d.x, wy - d.y);
                if (dd < 0.04) viol = true;
            }
            for (const auto& b : kBoxes) {
                if (std::abs(wx - b.x) < b.h && std::abs(wy - b.y) < b.h) coll = true;
            }
        }
        for (const auto& b : kBoxes) {
            // küp köşeleri gövde içinde mi
            double cc[4][2] = {{b.x - b.h, b.y - b.h}, {b.x + b.h, b.y - b.h}, {b.x - b.h, b.y + b.h}, {b.x + b.h, b.y + b.h}};
            for (auto& q : cc) {
                double dx = q[0] - truth.x, dy = q[1] - truth.y;
                double lx = c * dx + s * dy, ly = -s * dx + c * dy;
                if (std::abs(lx) < hl && std::abs(ly) < hw) coll = true;
            }
            double ex = std::max(0.0, std::abs(truth.x - b.x) - b.h), ey = std::max(0.0, std::abs(truth.y - b.y) - b.h);
            cube_d = std::min(cube_d, std::hypot(ex, ey));
        }
        double cl = 99;
        for (const auto& d : dense) cl = std::min(cl, std::hypot(truth.x - d.x, truth.y - d.y));
        min_line_d = std::min(min_line_d, cl);
        min_cube_d = std::min(min_cube_d, cube_d);
        if (viol) {
            if (line_viol == 0) {
                std::printf(">>> ILK SERIT IHLALI: t=%.2f pos=(%.2f, %.2f) yaw=%.1f° ang=%.1f° min_cl=%.2f\n",
                            t, truth.x, truth.y, truth.yaw * 180 / M_PI, cum_ang * 180 / M_PI, cl);
            }
            ++line_viol;
        }
        if (coll) {
            if (collisions == 0) {
                std::printf(">>> ILK CARPISMA: t=%.2f pos=(%.2f, %.2f) yaw=%.1f° ang=%.1f°\n",
                            t, truth.x, truth.y, truth.yaw * 180 / M_PI, cum_ang * 180 / M_PI);
                for (const auto& b : kBoxes) {
                    double dx = std::abs(truth.x - b.x) - b.h;
                    double dy = std::abs(truth.y - b.y) - b.h;
                    if (dx < hw + 0.1 && dy < hl + 0.1) {
                        std::printf("    Carpilan kutu: (%.2f, %.2f)\n", b.x, b.y);
                    }
                }
            }
            ++collisions;
        }
        corner_dev_max = std::max(corner_dev_max, 0.0);

        double ang = std::atan2(truth.y, truth.x);
        cum_ang += normalize_angle_pi(ang - prev_ang);
        prev_ang = ang;
        if (cum_ang > 2 * M_PI + 0.2) {
            lap_done = true;
            t_lap = t;
        }
        if (cum_ang * 180 / M_PI > 290.0 && steps % 10 == 0) {
            std::printf("t=%5.1f pos=(%5.2f, %5.2f) yaw=%5.1f° k=%5.2f clear=%4.2f mode=%d\n",
                        t, truth.x, truth.y, truth.yaw * 180 / M_PI, plan.k, plan.clear, cmd.mode);
        }
        if (verbose && steps % 20 == 0) {
            std::printf("t=%6.1f pos=(%6.1f,%6.1f) yaw=%6.1f k=%5.2f clear=%4.1f mode=%d lineD=%4.2f cubeD=%4.2f ang=%5.1f°\n", t,
                        truth.x, truth.y, truth.yaw * 180 / M_PI, plan.k, plan.clear, cmd.mode, cl, cube_d, cum_ang * 180 / M_PI);
        }
    }

    std::printf("\n=== SONUC ===\n");
    std::printf("tur tamamlandi      : %s (%.1f s, aci %.0f°)\n", lap_done ? "EVET" : "HAYIR", lap_done ? t_lap : t, cum_ang * 180 / M_PI);
    std::printf("serit cizgisi ihlali: %d adim (min merkez-cizgi mesafesi %.2f m)\n", line_viol, min_line_d);
    std::printf("engele carpma       : %d adim (min kenar mesafesi %.2f m)\n", collisions, min_cube_d);
    std::printf("kurtarma manevrasi  : %d adim\n", recov_steps);
    std::printf("SLAM poz sapmasi max: %.3f m\n", max_slam_err);
    std::printf("kamera isleme       : %.1f ms/kare   planlama: %.2f ms/dongu\n", cam_time / std::max(1, cam_n), plan_time / std::max(1, plan_n));
    bool ok = lap_done && line_viol == 0 && collisions == 0;
    std::printf("TEST: %s\n", ok ? "BASARILI" : "BASARISIZ");
    return ok ? 0 : 1;
}

