#pragma once

#include <vector>
#include <cmath>
#include <algorithm>

#include <opencv2/opencv.hpp>

namespace mtc_ugv_navigation {

struct PlannerParams {
    double arc_length{3.5};        // m: manevra ve engel algılama horizonu
    double ds{0.15};               // m: yay örnekleme adımı
    double s_start{0.20};          // m: ilk kontrol noktası
    double k_max{1.6};             // 1/m: çevik dönüş kabiliyeti
    double k_step{0.05};           // 1/m: hassas yay arama
    // Sert güvenlik yarıçapları
    double r_lane{0.50};
    double r_obstacle{0.60};
    // Yumuşak güvenlik
    double safe_lane{0.55};        // 0.55m: şerit çizgisine yaklaşma toleransı
    double safe_obstacle{2.2};     // 2.2m: engelden yumuşakça erkenden kaçınma
    // Çukur / start çizgisi
    double r_blob{0.30};
    double safe_blob{0.9};
    double w_collision{8.0};
    double w_lane{2.0};
    double w_obstacle{5.0};        // Engelden kaçınma maliyetini baskın yap
    double w_blob{0.6};
    double w_curv{0.03};
    double w_smooth{0.10};
    double w_heading{1.0};         // Engelin üstüne zorlamak yerine kaçışa izin ver
    double s_lookahead{2.0};       // yön kontrolü için bakış mesafesi (m)
};

struct PlanResult {
    bool valid{false};
    double k{0.0};            // seçilen eğrilik (1/m), + = sola
    double clear{0.0};        // seçilen yayın çarpışmasız uzunluğu (m)
    double cost{0.0};
    double min_dist_lane{99.0};
    double min_dist_obs{99.0};
    std::vector<cv::Point2f> path;  // base_link, seçilen yay
};

/**
 * @brief Birleşik yerel harita üzerinde yay tabanlı (DWA/VFH benzeri) yerel planlayıcı.
 *
 * İki ayrı engel katmanı kullanır:
 *  - Şerit katmanı (kameradan; beyaz/sarı çizgiler ve çukur lekeleri): robot gövdesi çizgiyi
 *    ASLA geçmemeli (r_lane) ve çizgilerden uzaklaştıkça ceza azalır → şerit ortalama.
 *  - Engel katmanı (LiDAR): sert yarıçap r_obstacle + yumuşak ceza → engelden kaçış.
 * Aday yaylardan en düşük maliyetli olan seçilir; waypoint gerekmez. Şerit çizgisi de engel
 * olduğundan, engelden kaçarken şerit dışına çıkan yaylar elenir.
 */
class LocalPlanner {
public:
    LocalPlanner(int n = 160, float res = 0.1f, PlannerParams p = PlannerParams())
        : n_(n), res_(res), p_(p) {}

    PlannerParams& params() { return p_; }
    int size() const { return n_; }
    float resolution() const { return res_; }

    /** Maskeler: base_link merkezli n×n, sıfır olmayan = dolu. */
    void set_masks(const cv::Mat& lane_mask, const cv::Mat& obstacle_mask,
                   const cv::Mat& blob_mask = cv::Mat()) {
        raw_lane_ = lane_mask;
        raw_obs_ = obstacle_mask;
        compute_dist(lane_mask, dist_lane_);
        compute_dist(obstacle_mask, dist_obs_);
        compute_dist(blob_mask, dist_blob_);
    }

    double dist_lane(double x, double y) const { return sample(dist_lane_, x, y); }
    double dist_obstacle(double x, double y) const { return sample(dist_obs_, x, y); }
    double dist_blob(double x, double y) const { return sample(dist_blob_, x, y); }

    bool find_corridor_gap(double lookahead, double& target_y, double& gap_width) const {
        // base_link x = lookahead kesitinde y koordinatını tara (-2.2m .. +2.2m)
        const double y_min = -2.2, y_max = 2.2, dy = 0.05;
        const double min_clear_lane = 0.45; // robot yarı genişliği + min pay (şerit dışına taşmayı önle)
        const double min_clear_obs  = 0.38; // engel güvenliği

        struct Gap { double start, end, width, center; };
        std::vector<Gap> gaps;
        double cur_start = -999.0;

        for (double y = y_min; y <= y_max + 1e-4; y += dy) {
            double dl = dist_lane(lookahead, y);
            double dobs = dist_obstacle(lookahead, y);
            bool free = (dl >= min_clear_lane && dobs >= min_clear_obs);
            if (free) {
                if (cur_start < -900.0) cur_start = y;
            } else {
                if (cur_start > -900.0) {
                    double w = y - cur_start;
                    if (w >= 0.30) { // en az robotun geçebileceği genişlik
                        gaps.push_back({cur_start, y, w, (cur_start + y) / 2.0});
                    }
                    cur_start = -999.0;
                }
            }
        }
        if (cur_start > -900.0) {
            double w = y_max - cur_start;
            if (w >= 0.30) gaps.push_back({cur_start, y_max, w, (cur_start + y_max) / 2.0});
        }

        if (gaps.empty()) return false;

        // En uygun aralığı seç: genişlik ve merkeze yakınlık (simetrik)
        int best_idx = 0;
        double best_score = -1e9;
        for (size_t i = 0; i < gaps.size(); ++i) {
            double score = gaps[i].width * 2.0 - std::abs(gaps[i].center) * 0.8;
            if (score > best_score) {
                best_score = score;
                best_idx = static_cast<int>(i);
            }
        }

        target_y = gaps[best_idx].center;
        gap_width = gaps[best_idx].width;
        return true;
    }

    PlanResult plan(double k_prev, double target_yaw_rel = 0.0, double nominal_k = 0.0) const {
        PlanResult best;
        best.cost = 1e18;
        const double hw = 0.36;  // gerçek robot yarı genişliği (0.30m gövde + tekerlek)
        const double hl = 0.55;  // gerçek robot yarı uzunluğu (m)
        const double margin_lane = 0.10; // şerit çizgisine izin verilen min pay (m)
        const double margin_obs  = 0.28; // LiDAR engeline izin verilen min pay (m)

        double gap_y = 0.0, gap_w = 0.0;
        bool has_gap = find_corridor_gap(p_.s_lookahead, gap_y, gap_w);
        double k_gap = 0.0;
        if (has_gap) {
            k_gap = 2.0 * gap_y / (p_.s_lookahead * p_.s_lookahead + gap_y * gap_y);
        }

        for (double k = -p_.k_max; k <= p_.k_max + 1e-9; k += p_.k_step) {
            if (std::abs(k) < 1e-6) k = 0.0;
            double clear = p_.arc_length;
            double prox_l = 0.0, prox_o = 0.0, prox_b = 0.0;
            int cnt = 0;
            double min_l = 99.0, min_o = 99.0;
            bool hit = false;
            for (double s = p_.s_start; s <= p_.arc_length + 1e-9; s += p_.ds) {
                double x, y;
                arc_point(k, s, x, y);
                double psi = k * s;
                double cpsi = std::cos(psi), spsi = std::sin(psi);

                // Gövde kontrol noktaları: merkez, ön burun, ön-sol, ön-sağ, arka-sol, arka-sağ
                const double check_pts[6][2] = {
                    {x, y},
                    {x + hl * cpsi, y + hl * spsi},
                    {x + hl * cpsi - hw * spsi, y + hl * spsi + hw * cpsi},
                    {x + hl * cpsi + hw * spsi, y + hl * spsi - hw * cpsi},
                    {x - hl * cpsi - hw * spsi, y - hl * spsi + hw * cpsi},
                    {x - hl * cpsi + hw * spsi, y - hl * spsi - hw * cpsi}
                };

                double step_dl = 99.0, step_do = 99.0;
                bool step_coll = false;
                for (int pi = 0; pi < 6; ++pi) {
                    double dl = dist_lane(check_pts[pi][0], check_pts[pi][1]);
                    double dobs = dist_obstacle(check_pts[pi][0], check_pts[pi][1]);
                    step_dl = std::min(step_dl, dl);
                    step_do = std::min(step_do, dobs);
                    if (dl < margin_lane || dobs < margin_obs) {
                        step_coll = true;
                    }
                }

                min_l = std::min(min_l, step_dl);
                min_o = std::min(min_o, step_do);
                if (step_coll) {
                    clear = std::max(0.0, s - p_.ds);
                    hit = true;
                    break;
                }
                prox_l += pen(step_dl, margin_lane, p_.safe_lane);
                prox_o += pen(step_do, margin_obs, p_.safe_obstacle);
                prox_b += pen(dist_blob(x, y), p_.r_blob, p_.safe_blob);
                ++cnt;
            }
            if (cnt > 0) {
                prox_l /= cnt;
                prox_o /= cnt;
                prox_b /= cnt;
            }
            // Bakış noktasındaki yay yönelimi ile hedef koridor yönü arasındaki fark
            double d_yaw = k * p_.s_lookahead;
            double target_d_yaw = target_yaw_rel + nominal_k * p_.s_lookahead;
            double err_yaw = std::remainder(d_yaw - target_d_yaw, 2.0 * M_PI);
            double cost_heading = p_.w_heading * (1.0 - std::cos(err_yaw));
            double cost_gap = has_gap ? 2.0 * std::abs(k - k_gap) : 0.0;

            double cost = p_.w_collision * (p_.arc_length - clear) / p_.arc_length
                        + p_.w_lane * prox_l + p_.w_obstacle * prox_o + p_.w_blob * prox_b
                        + p_.w_curv * std::abs(k) + p_.w_smooth * std::abs(k - k_prev)
                        + cost_heading + cost_gap;
            if (hit) cost += 50.0;  // Çarpışan/şerit dışına çıkan yayları kesinlikle ele!
            if (cost < best.cost - 1e-4 || (std::abs(cost - best.cost) <= 1e-4 && std::abs(k) < std::abs(best.k))) {
                best.valid = true;
                best.k = k;
                best.clear = clear;
                best.cost = cost;
                best.min_dist_lane = min_l;
                best.min_dist_obs = min_o;
            }
        }
        if (best.valid) {
            double last_x = 0.0, last_y = 0.0;
            double s_arc = std::max(best.clear, 0.3);
            for (double s = 0.0; s <= s_arc + 1e-9; s += 0.15) {
                arc_point(best.k, s, last_x, last_y);
                best.path.emplace_back(static_cast<float>(last_x), static_cast<float>(last_y));
            }
            // Görsel planlanan yolu RViz'de ileriye doğru 5 metreye kadar uzat (düzgün önizleme)
            double psi_end = best.k * s_arc;
            double c_end = std::cos(psi_end), s_end = std::sin(psi_end);
            for (double s = s_arc + 0.20; s <= 5.0; s += 0.20) {
                double ext_s = s - s_arc;
                double px = last_x + ext_s * c_end;
                double py = last_y + ext_s * s_end;
                best.path.emplace_back(static_cast<float>(px), static_cast<float>(py));
            }
        }
        return best;
    }

    static void arc_point(double k, double s, double& x, double& y) {
        if (std::abs(k) < 1e-6) {
            x = s;
            y = 0.0;
        } else {
            x = std::sin(k * s) / k;
            y = (1.0 - std::cos(k * s)) / k;
        }
    }

private:
    static double pen(double d, double r, double safe) {
        if (d >= safe) return 0.0;
        double t = (safe - d) / std::max(1e-3, safe - r);
        t = std::min(1.5, std::max(0.0, t));
        return t * t;
    }

    void compute_dist(const cv::Mat& mask, cv::Mat& dist) const {
        // distanceTransform: sıfır olmayan piksellerin en yakın SIFIR piksele uzaklığını verir.
        // Bizde engel = sıfır olmalı → maskeyi tersle.
        cv::Mat inv;
        if (mask.empty()) {
            dist = cv::Mat(n_, n_, CV_32F, cv::Scalar(99.0f));
            return;
        }
        cv::Mat any;
        cv::compare(mask, 0, any, cv::CMP_NE);  // 255 = engel
        if (cv::countNonZero(any) == 0) {
            dist = cv::Mat(n_, n_, CV_32F, cv::Scalar(99.0f));
            return;
        }
        cv::bitwise_not(any, inv);              // engel = 0
        cv::distanceTransform(inv, dist, cv::DIST_L2, 3);
        dist *= res_;
    }

    double sample(const cv::Mat& d, double x, double y) const {
        if (d.empty()) return 99.0;
        int cx = static_cast<int>(std::lround(x / res_)) + n_ / 2;
        int cy = static_cast<int>(std::lround(y / res_)) + n_ / 2;
        if (cx < 0 || cx >= n_ || cy < 0 || cy >= n_) return 99.0;
        return d.at<float>(cy, cx);
    }

    int n_;
    float res_;
    PlannerParams p_;
    cv::Mat raw_lane_, raw_obs_;
    cv::Mat dist_lane_, dist_obs_, dist_blob_;
};

struct DriveCmd {
    enum Mode { CRUISE, REVERSE, PIVOT } mode{CRUISE};
    double speed_factor{0.0};  // 0..1 (CRUISE) — gaz oranı
    double curvature{0.0};     // 1/m (CRUISE), + = sola
    double turn_dir{0.0};      // +1 sola / -1 sağa (REVERSE, PIVOT)
};

/**
 * @brief Planlayıcı çıktısını sürüş komutuna çevirir; tıkanınca (tüm yaylar < clear_min)
 * kurtarma manevrası (geri vites ya da yerinde dönüş) uygular. Kurtarma süresi boyunca
 * dönüş yönü kilitli kalır (salınım yok).
 */
class DriveLogic {
public:
    double clear_min{0.25};        // m: bunun altı = tıkandı
    double clear_full_speed{2.5};  // m: bunun üstü = tam hız
    double min_speed_factor{0.25};
    double curve_slowdown{0.5};    // |k|/k_max ile hız düşüşü
    double rear_free_needed{0.8};  // m: geri gitmek için arkada gereken boşluk
    double reverse_time{0.5};      // s
    double pivot_time{0.4};        // s
    double k_max{1.6};

    DriveCmd update(const PlanResult& plan, double rear_clear, double left_free, double right_free, double t) {
        DriveCmd cmd;
        if (mode_ != DriveCmd::CRUISE) {
            if (t < until_) {
                cmd.mode = mode_;
                cmd.turn_dir = dir_;
                return cmd;
            }
            mode_ = DriveCmd::CRUISE;
            // Kurtarmadan çıkışta kısa süre yeniden tetiklenmeyi engelle
            cooldown_until_ = t + 0.4;
        }

        if (!plan.valid || (plan.clear < clear_min && t >= cooldown_until_)) {
            dir_ = (left_free >= right_free) ? 1.0 : -1.0;
            if (rear_clear > rear_free_needed) {
                mode_ = DriveCmd::REVERSE;
                until_ = t + reverse_time;
            } else {
                mode_ = DriveCmd::PIVOT;
                until_ = t + pivot_time;
            }
            cmd.mode = mode_;
            cmd.turn_dir = dir_;
            return cmd;
        }

        cmd.mode = DriveCmd::CRUISE;
        cmd.curvature = plan.k;
        double sf = (plan.clear - clear_min) / std::max(0.1, clear_full_speed - clear_min);
        sf = std::min(1.0, std::max(min_speed_factor, sf));
        sf *= (1.0 - curve_slowdown * std::min(1.0, std::abs(plan.k) / k_max));
        if (plan.min_dist_obs < 3.0) {
            sf *= std::min(1.0, std::max(0.35, plan.min_dist_obs / 3.0));
        }
        cmd.speed_factor = std::max(min_speed_factor, sf);
        return cmd;
    }

    DriveCmd::Mode mode() const { return mode_; }

private:
    DriveCmd::Mode mode_{DriveCmd::CRUISE};
    double until_{0.0};
    double cooldown_until_{0.0};
    double dir_{1.0};
};

} // namespace mtc_ugv_navigation
