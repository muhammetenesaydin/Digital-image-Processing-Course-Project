// SLAM kendi kendini test: Gazebo pistindeki gerçek duba konumlarıyla sentetik LiDAR ışını atar,
// gürültülü/kayan odometri ile pistin turunu atar ve Hector tarzı SLAM'in poz hatasını
// ham odometrinin hatasıyla karşılaştırır.
#include <cstdio>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include "mtc_ugv_navigation/slam_map.hpp"

using namespace mtc_ugv_navigation;

struct Box { double x, y, h; };  // h: yarı kenar (1x1 küp -> 0.5)

static const std::vector<Box> kBoxes = {
    {15, -15, .5}, {-19.48, 16.40, .5}, {-21.58, 13.97, .5}, {-23.32, 6.39, .5}, {-23.92, 6.38, .5},
    {-25.85, 1.56, .5}, {-26.36, 1.11, .5}, {-25.23, 1.06, .5}, {-26.56, -5.36, .5}, {-25.35, -5.50, .5},
    {-21.31, -16.18, .5}, {-21.29, -15.58, .5}, {22.45, -15.37, .5}, {23.93, -10.92, .5}, {26.32, 6.02, .5},
    {25.97, -7.58, .5}, {23.56, -4.34, .5}, {22.67, 16.63, .5}, {22.69, 16.03, .5}, {-25.95, -5.39, .5},
    {-21.55, 13.39, .5}, {-26.02, 11.10, .5}, {-24.48, 14.05, .5}, {-21.79, -12.42, .5}, {-21.23, -12.72, .5},
    {-22.38, -11.96, .5}, {-21.25, -15.06, .5}, {25.78, 6.02, .5}, {-16.22, -15.93, .5},
};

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
        // 4 duvarlı varsayımsal çevre yok: pist açık alan (gerçek dünya gibi)
        s.ranges.push_back(best < 24.9 ? static_cast<float>(best + noise(rng)) : std::numeric_limits<float>::infinity());
    }
    return s;
}

int main() {
    std::mt19937 rng(7);
    std::normal_distribution<double> n_trans(0.0, 0.01), n_yaw(0.0, 0.004);

    // Pist merkez hattı: (-1,-15) -> (25,-15) -> (25,15) -> (-25,15) -> (-25,-15) -> (-1,-15)
    std::vector<std::pair<double, double>> wp = {{-1, -15}, {25, -15}, {25, 15}, {-25, 15}, {-25, -15}, {-1, -15}};

    Pose2D truth{wp[0].first, wp[0].second, 0.0};
    Pose2D odom = truth;
    SlamMap slam(800, 800, 0.1f);

    double sum_odom = 0, sum_slam = 0;
    int n = 0, accepted = 0, scans = 0;
    const double v = 1.0, dt = 0.1;

    auto step = [&](double fwd, double dyaw) {
        // Gerçek hareket
        truth.yaw = normalize_angle_pi(truth.yaw + dyaw);
        truth.x += fwd * std::cos(truth.yaw);
        truth.y += fwd * std::sin(truth.yaw);
        // Kayan odometri: %1 ölçek hatası + yön gürültüsü + sabit yön kayması
        double f = fwd * 1.01 + n_trans(rng) * std::abs(fwd);
        double dy = dyaw + n_yaw(rng) + 0.0003;
        odom.yaw = normalize_angle_pi(odom.yaw + dy);
        odom.x += f * std::cos(odom.yaw);
        odom.y += f * std::sin(odom.yaw);

        auto scan = make_scan(truth, rng);
        // Gazebo odometrisi gibi: SLAM'e odom pozu verilir; SLAM kendi ⊕ deltası ile ilerler.
        Pose2D est = slam.process_scan(odom, scan);
        ++scans;
        if (slam.last_match_ok()) ++accepted;
        double eo = std::hypot(odom.x - truth.x, odom.y - truth.y);
        double es = std::hypot(est.x - truth.x, est.y - truth.y);
        sum_odom += eo;
        sum_slam += es;
        ++n;
        return std::make_pair(eo, es);
    };

    std::pair<double, double> last{0, 0};
    for (size_t i = 0; i + 1 < wp.size(); ++i) {
        double tx = wp[i + 1].first - wp[i].first, ty = wp[i + 1].second - wp[i].second;
        double seg = std::hypot(tx, ty);
        double hd = std::atan2(ty, tx);
        // yerinde dönüş
        double dyaw_total = normalize_angle_pi(hd - truth.yaw);
        int turn_steps = std::max(1, static_cast<int>(std::abs(dyaw_total) / 0.1));
        for (int k = 0; k < turn_steps; ++k) last = step(0.0, dyaw_total / turn_steps);
        int steps = static_cast<int>(seg / (v * dt));
        for (int k = 0; k < steps; ++k) last = step(v * dt, 0.0);
    }

    std::printf("tarama: %d  eslestirme kabul: %d (%.0f%%)\n", scans, accepted, 100.0 * accepted / scans);
    std::printf("ortalama konum hatasi  odometri: %.3f m   SLAM: %.3f m\n", sum_odom / n, sum_slam / n);
    std::printf("tur sonu konum hatasi  odometri: %.3f m   SLAM: %.3f m\n", last.first, last.second);
    bool ok = (sum_slam / n) < (sum_odom / n);
    std::printf("SONUC: %s\n", ok ? "BASARILI (SLAM odometriden daha dogru)" : "BASARISIZ");
    return ok ? 0 : 1;
}
