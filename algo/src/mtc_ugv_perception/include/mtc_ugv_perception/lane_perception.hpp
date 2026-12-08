#pragma once

#include <vector>
#include <cmath>
#include <algorithm>
#include <cstdint>

#include <opencv2/opencv.hpp>

namespace mtc_ugv_perception {

/**
 * @brief Pinhole kamera + düz zemin varsayımı (kamera eğimsiz, yatay bakıyor).
 * Gazebo modelindeki ZED kamerası: base_link'e göre x=0.76 m, zemin üstü ≈0.72 m,
 * yatay görüş açısı 1.91986 rad (110°), 1280x720.
 *
 * base_link çerçevesi: +x ileri, +y sol.
 */
struct CameraModel {
    double fx{448.0}, fy{448.0}, cx{640.0}, cy{360.0};
    double cam_x{0.76};      // base_link'e göre kamera x konumu (m)
    double height{0.72};     // kameranın ZEMİNDEN yüksekliği (m)
    double max_depth{9.0};   // en uzak güvenilir zemin derinliği (m)
    double min_dv{3.0};      // ufuk çizgisinin en az bu kadar piksel altı

    void configure(int width, int height_px, double hfov_rad) {
        cx = width / 2.0;
        cy = height_px / 2.0;
        fx = (width / 2.0) / std::tan(hfov_rad / 2.0);
        fy = fx;
    }

    double depth_at_row(double v) const {
        double dv = v - cy;
        if (dv < min_dv) return max_depth;
        return std::min(max_depth, fy * height / dv);
    }

    bool pixel_to_base(double u, double v, double& x, double& y) const {
        double dv = v - cy;
        if (dv < min_dv) return false;
        double d = fy * height / dv;
        if (d > max_depth) return false;
        x = cam_x + d;
        y = -(u - cx) * d / fx;
        return true;
    }

    bool base_to_pixel(double x, double y, double& u, double& v) const {
        double d = x - cam_x;
        if (d <= 0.05) return false;
        u = cx - fx * y / d;
        v = cy + fy * height / d;
        return true;
    }
};

struct LaneObservation {
    std::vector<cv::Point2f> line_pts;  // şerit çizgisi (uzun/ince) noktaları, base_link (m)
    std::vector<cv::Point2f> blob_pts;  // çukur / start çizgisi gibi kompakt beyaz lekeler
    cv::Mat mask;                       // hata ayıklama: tüm görüntü boyutunda ikili maske
    int row0{0};                        // maskenin başladığı görüntü satırı
};

/**
 * @brief Beyaz/sarı şerit çıkarımı + zemin izdüşümü.
 * Çukur gibi kompakt (<~1 m) lekeler şerit çizgisinden ayrılır; böylece şerit merkezi
 * tahmini bozulmaz ama yine de engel olarak haritaya işlenir.
 */
class LaneExtractor {
public:
    int white_sat_max{65};
    int white_val_min{160};
    bool use_yellow{true};
    double blob_max_extent{1.1};   // m: bu değerin altındaki lekeler "blob"
    int min_area_px{4};

    LaneObservation extract(const cv::Mat& bgr, const CameraModel& cam) const {
        LaneObservation obs;
        const int H = bgr.rows, W = bgr.cols;
        int r0 = std::max(0, static_cast<int>(std::ceil(cam.cy + cam.min_dv + 1.0)));
        if (r0 >= H) return obs;
        obs.row0 = r0;

        cv::Mat roi = bgr(cv::Rect(0, r0, W, H - r0));
        cv::Mat hsv;
        cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);

        cv::Mat mask, white;
        cv::inRange(hsv, cv::Scalar(0, 0, white_val_min), cv::Scalar(180, white_sat_max, 255), white);
        mask = white;
        if (use_yellow) {
            cv::Mat yellow;
            cv::inRange(hsv, cv::Scalar(15, 70, 80), cv::Scalar(38, 255, 255), yellow);
            cv::bitwise_or(white, yellow, mask);
        }

        // Morfolojik filtre: Kesik şerit piksellerini birleştir, tekil parazitleri temizle
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

        obs.mask = mask;

        cv::Mat labels, stats, cents;
        int n = cv::connectedComponentsWithStats(mask, labels, stats, cents, 8, CV_32S);
        for (int id = 1; id < n; ++id) {
            int area = stats.at<int>(id, cv::CC_STAT_AREA);
            if (area < min_area_px) continue;
            int bx = stats.at<int>(id, cv::CC_STAT_LEFT);
            int by = stats.at<int>(id, cv::CC_STAT_TOP);
            int bw = stats.at<int>(id, cv::CC_STAT_WIDTH);
            int bh = stats.at<int>(id, cv::CC_STAT_HEIGHT);

            double v_top = r0 + by, v_bot = r0 + by + bh - 1;
            double d_far = cam.depth_at_row(v_top);
            double d_near = cam.depth_at_row(v_bot);
            double d_mid = cam.depth_at_row(0.5 * (v_top + v_bot));
            double fwd_ext = d_far - d_near;
            double lat_ext = bw * d_mid / cam.fx;
            bool blob = (fwd_ext < blob_max_extent && lat_ext < blob_max_extent);
            // Ufka dayanan (kesilmiş) bileşen blob olamaz
            if (v_top <= cam.cy + cam.min_dv + 1.5) blob = false;

            auto& dst = blob ? obs.blob_pts : obs.line_pts;
            int y = by;
            while (y < by + bh) {
                double v = r0 + y;
                double d = cam.depth_at_row(v);
                int row_step = std::max(1, static_cast<int>(0.05 * cam.fy * cam.height / (d * d)));
                int col_step = std::max(1, static_cast<int>(0.04 * cam.fx / d));

                // Bu satırdaki bileşenin yatay genişliğini (metre) ölç:
                // Gerçek şerit çizgisi incedir (<= 0.60m); güneşli zemin/engel yüzeyi gibi geniş blokları ele!
                int x_min = bx + bw, x_max = bx - 1;
                for (int x = bx; x < bx + bw; ++x) {
                    if (labels.at<int>(y, x) == id) {
                        if (x < x_min) x_min = x;
                        if (x > x_max) x_max = x;
                    }
                }
                const double run_width_m = (x_max >= x_min) ? ((x_max - x_min + 1) * d / cam.fx) : 0.0;
                if (!blob && run_width_m > 0.60) {
                    y += row_step;
                    continue;
                }

                for (int x = std::max(bx, x_min); x <= x_max; x += col_step) {
                    if (labels.at<int>(y, x) != id) continue;
                    double px, py;
                    if (cam.pixel_to_base(x, v, px, py)) dst.emplace_back(static_cast<float>(px), static_cast<float>(py));
                }
                y += row_step;
            }
        }
        return obs;
    }
};

/**
 * @brief Dünya çerçevesinde (SLAM çerçevesi) kalıcı ikili/sayaç ızgarası.
 * Kameranın göremediği yakın bölgedeki (kör nokta) ve geride kalan şeritleri hatırlar.
 */
class WorldGrid {
public:
    WorldGrid(int w = 800, int h = 800, float res = 0.1f)
        : w_(w), h_(h), res_(res), hits_(h, w, CV_8U, cv::Scalar(0)) {}

    bool to_cell(double wx, double wy, int& cx, int& cy) const {
        cx = static_cast<int>(std::lround(wx / res_)) + w_ / 2;
        cy = static_cast<int>(std::lround(wy / res_)) + h_ / 2;
        return cx >= 0 && cx < w_ && cy >= 0 && cy < h_;
    }

    /** Aynı karede bir hücreyi en fazla bir kez say (gürültü ve çift sayım önleme). */
    void add_points(const std::vector<cv::Point2f>& base_pts, double px, double py, double yaw) {
        double c = std::cos(yaw), s = std::sin(yaw);
        std::vector<int> idx;
        idx.reserve(base_pts.size());
        for (const auto& p : base_pts) {
            double wx = px + c * p.x - s * p.y;
            double wy = py + s * p.x + c * p.y;
            int cx, cy;
            if (to_cell(wx, wy, cx, cy)) idx.push_back(cy * w_ + cx);
        }
        std::sort(idx.begin(), idx.end());
        idx.erase(std::unique(idx.begin(), idx.end()), idx.end());
        uint8_t* data = hits_.ptr<uint8_t>();
        for (int i : idx) {
            if (data[i] < 30) ++data[i];
        }
    }

    uint8_t at_world(double wx, double wy) const {
        int cx, cy;
        if (!to_cell(wx, wy, cx, cy)) return 0;
        return hits_.at<uint8_t>(cy, cx);
    }

    /** Zamanla eski/hayalet izleri silmek için periyodik sönümleme (decay). */
    void decay(uint8_t amount = 1) {
        uint8_t* data = hits_.ptr<uint8_t>();
        const int total = w_ * h_;
        for (int i = 0; i < total; ++i) {
            if (data[i] > 0) {
                data[i] = (data[i] > amount) ? (data[i] - amount) : 0;
            }
        }
    }

    /** Robot çevresindeki yerel (base_link) ızgarayı örnekler: hits >= thr olan hücreler 255. */
    void sample_local(double px, double py, double yaw, int n, float res, int thr, cv::Mat& out) const {
        out = cv::Mat(n, n, CV_8U, cv::Scalar(0));
        double c = std::cos(yaw), s = std::sin(yaw);
        for (int cy = 0; cy < n; ++cy) {
            double ly = (cy - n / 2) * res;
            for (int cx = 0; cx < n; ++cx) {
                double lx = (cx - n / 2) * res;
                // Robotun tam gövde alanındaki eski izlerin yerel haritaya kör engel basmasını engelle
                if (std::abs(lx) <= 0.48 && std::abs(ly) <= 0.35) continue;
                double wx = px + c * lx - s * ly;
                double wy = py + s * lx + c * ly;
                if (at_world(wx, wy) >= thr) out.at<uint8_t>(cy, cx) = 255;
            }
        }
    }

    const cv::Mat& hits() const { return hits_; }
    int width() const { return w_; }
    int height() const { return h_; }
    float resolution() const { return res_; }

private:
    int w_, h_;
    float res_;
    cv::Mat hits_;
};

} // namespace mtc_ugv_perception

