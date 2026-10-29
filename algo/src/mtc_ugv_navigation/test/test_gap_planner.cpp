#include <iostream>
#include <cmath>
#include <vector>
#include <algorithm>
#include <opencv2/opencv.hpp>

// Test gap finder on a 160x160 grid (0.1m/pixel, robot at 80, 80)
// Robot frame: +x forward (col > 80), +y left (row > 80)

struct GapResult {
    double target_x{2.5};
    double target_y{0.0};
    double max_width{0.0};
    bool found{false};
};

inline GapResult find_best_gap(const cv::Mat& lane_mask, const cv::Mat& obs_mask, double lookahead = 2.5) {
    GapResult res;
    res.target_x = lookahead;
    int col = 80 + static_cast<int>(std::lround(lookahead / 0.1));
    if (col < 0 || col >= 160) return res;

    // Search along this column from row 30 (-5m) to 130 (+5m)
    // Find free intervals where NEITHER lane nor obstacle is present
    // Robot half-width is 0.45m -> gap must be at least 1.1m (11 pixels)
    int min_gap_px = 11;
    int best_start = -1, best_len = 0;
    int cur_start = -1, cur_len = 0;

    // Identify lane boundaries on left and right
    int lane_left = 130, lane_right = 30;
    for (int r = 80; r < 140; ++r) {
        if (lane_mask.at<uint8_t>(r, col) > 0) { lane_left = r; break; }
    }
    for (int r = 80; r >= 20; --r) {
        if (lane_mask.at<uint8_t>(r, col) > 0) { lane_right = r; break; }
    }

    // Now look for obstacle-free gaps BETWEEN lane_right and lane_left
    double best_dist_to_center = 99.0;
    for (int r = lane_right + 2; r <= lane_left - 2; ++r) {
        bool blocked = (obs_mask.at<uint8_t>(r, col) > 0);
        if (!blocked) {
            if (cur_start < 0) { cur_start = r; cur_len = 1; }
            else { ++cur_len; }
        } else {
            if (cur_len >= min_gap_px) {
                int mid = cur_start + cur_len / 2;
                double d_mid = std::abs(mid - 80);
                if (cur_len > best_len || (cur_len >= best_len - 3 && d_mid < best_dist_to_center)) {
                    best_len = cur_len;
                    best_start = cur_start;
                    best_dist_to_center = d_mid;
                }
            }
            cur_start = -1;
            cur_len = 0;
        }
    }
    if (cur_len >= min_gap_px) {
        int mid = cur_start + cur_len / 2;
        double d_mid = std::abs(mid - 80);
        if (cur_len > best_len || (cur_len >= best_len - 3 && d_mid < best_dist_to_center)) {
            best_len = cur_len;
            best_start = cur_start;
        }
    }

    if (best_len >= min_gap_px) {
        res.found = true;
        int mid_r = best_start + best_len / 2;
        res.target_y = (mid_r - 80) * 0.1;
        res.max_width = best_len * 0.1;
    }
    return res;
}

int main() {
    cv::Mat lane(160, 160, CV_8U, cv::Scalar(0));
    cv::Mat obs(160, 160, CV_8U, cv::Scalar(0));

    // Outer lane at y = -2.0 (row 60), Inner lane at y = +2.0 (row 100)
    for (int c = 0; c < 160; ++c) {
        lane.at<uint8_t>(60, c) = 255;
        lane.at<uint8_t>(100, c) = 255;
    }

    // Case 1: Empty corridor -> target should be y = 0.0
    auto g1 = find_best_gap(lane, obs, 2.5);
    std::cout << "Empty corridor: found=" << g1.found << " target_y=" << g1.target_y << " width=" << g1.max_width << std::endl;

    // Case 2: Obstacle at center y = 0.0 (row 75 to 85)
    for (int r = 75; r <= 85; ++r) {
        for (int c = 95; c <= 115; ++c) obs.at<uint8_t>(r, c) = 255;
    }
    auto g2 = find_best_gap(lane, obs, 2.5);
    std::cout << "Obstacle at center: found=" << g2.found << " target_y=" << g2.target_y << " width=" << g2.max_width << std::endl;

    return 0;
}
