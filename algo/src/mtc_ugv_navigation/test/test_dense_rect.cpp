#include <iostream>
#include <vector>
#include "mtc_ugv_perception/lane_perception.hpp"

using namespace mtc_ugv_perception;

using Poly = std::vector<cv::Point2d>;

static Poly dense_rounded_rect(double hx, double hy, double r, double step) {
    Poly p;
    // 4 köşe merkezi:
    // SE: (hx - r, -(hy - r))
    // NE: (hx - r, hy - r)
    // NW: (-(hx - r), hy - r)
    // SW: (-(hx - r), -(hy - r))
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
        for (int i = 0; i < n; ++i) {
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

struct Pose2D { double x, y, yaw; };
struct Renderer {
    CameraModel cam;
    int W{1280}, H{720};
    std::vector<Poly> lines;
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
                quad(img, p, pl[i], pl[i + 1], 0.08);
            }
        return img;
    }
};

int main() {
    Renderer R;
    R.cam.configure(1280, 720, 1.91986);
    R.cam.height = 0.72;
    R.lines.push_back(dense_rounded_rect(27, 17, 8, 0.20));
    R.lines.push_back(dense_rounded_rect(23, 13, 4, 0.20));

    Pose2D truth{0.0, -15.0, 0.0};
    cv::Mat img = R.render(truth);

    LaneExtractor ext;
    auto obs = ext.extract(img, R.cam);
    std::cout << "Obs line_pts size: " << obs.line_pts.size() << std::endl;
    std::cout << "Obs blob_pts size: " << obs.blob_pts.size() << std::endl;

    double min_x = 99, max_x = -99, min_y = 99, max_y = -99;
    for (auto& pt : obs.line_pts) {
        min_x = std::min<double>(min_x, pt.x);
        max_x = std::max<double>(max_x, pt.x);
        min_y = std::min<double>(min_y, pt.y);
        max_y = std::max<double>(max_y, pt.y);
    }
    std::cout << "Line pts x range: [" << min_x << ", " << max_x << "] y range: [" << min_y << ", " << max_y << "]" << std::endl;

    WorldGrid lane_world(800, 800, 0.1f);
    lane_world.add_points(obs.line_pts, truth.x, truth.y, truth.yaw);

    cv::Mat local;
    lane_world.sample_local(truth.x, truth.y, truth.yaw, 160, 0.1f, 1, local);
    std::cout << "Nonzero in sampled local: " << cv::countNonZero(local) << std::endl;

    return 0;
}
