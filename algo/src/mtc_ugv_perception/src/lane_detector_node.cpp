#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>

/**
 * @file lane_detector_node.cpp
 * @brief ZED Stereo Kameradan gelen görüntü üzerinden yol şeritlerini tespit eder
 *        ve bunları haritaya işlenebilmesi için 3D nokta bulutuna (PointCloud2) dönüştürür.
 */
class LaneDetectorNode {
public:
    LaneDetectorNode() : nh_("~") {
        // --- 1. Parametreler ---
        nh_.param<std::string>("camera_topic", camera_topic_, "/zed/zed_node/left/image_rect_color");
        nh_.param<int>("white_val_min", white_val_min_, 190);       // Beyaz şerit için V parlaklık eşiği
        nh_.param<int>("white_sat_max", white_sat_max_, 60);        // Beyaz şerit için S doygunluk tavanı
        nh_.param<double>("camera_height", camera_height_, 0.50);   // Yerden kamera yüksekliği (metre)
        nh_.param<double>("camera_pitch_deg", camera_pitch_deg_, 15.0); // Kameranın aşağı eğim açısı (derece)
        nh_.param<double>("max_detection_dist", max_dist_, 8.0);    // İleriye dönük maksimum algılama mesafesi (m)

        // --- 2. Yayıncılar ve Aboneler ---
        img_sub_ = nh_.subscribe(camera_topic_, 1, &LaneDetectorNode::imageCallback, this);
        lane_cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/perception/lanes", 1);
        debug_img_pub_ = nh_.advertise<sensor_msgs::Image>("/perception/lane_debug", 1);

        ROS_INFO("==================================================");
        ROS_INFO("  [MTC UGV] ZED Serit Tespit Dugumu Baslatildi    ");
        ROS_INFO("  Kamera Konusu: %s", camera_topic_.c_str());
        ROS_INFO("  Yayinlanan Serit Bulutu: /perception/lanes     ");
        ROS_INFO("==================================================");
    }

private:
    void imageCallback(const sensor_msgs::Image::ConstPtr& msg) {
        // ROS Image mesajını OpenCV formatına (BGR8) çevir
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR_THROTTLE(2.0, "cv_bridge donusum hatasi: %s", e.what());
            return;
        }

        cv::Mat frame = cv_ptr->image;
        int img_h = frame.rows;
        int img_w = frame.cols;

        // --- 3. ROI (Ilgi Alani): Yalnizca Yol Zeminine Odaklanma ---
        // Goruntunun ust yarisinda gokyuzu ve binalar bulunur, alt %55'lik kisim zemin yoludur
        int roi_y = static_cast<int>(img_h * 0.45);
        cv::Rect roi_rect(0, roi_y, img_w, img_h - roi_y);
        cv::Mat roi = frame(roi_rect);

        // --- 4. Renk Filtreleme (HSV ile Beyaz ve Sari Serit Ayirma) ---
        cv::Mat hsv;
        cv::cvtColor(roi, hsv, cv::COLOR_BGR2HSV);

        // Beyaz renk maskesi (Dusuk doygunluk, yuksek parlaklik)
        cv::Mat white_mask;
        cv::inRange(hsv, cv::Scalar(0, 0, white_val_min_), cv::Scalar(180, white_sat_max_, 255), white_mask);

        // Sari renk maskesi (H: 15-35, S: 80-255, V: 90-255)
        cv::Mat yellow_mask;
        cv::inRange(hsv, cv::Scalar(15, 80, 90), cv::Scalar(35, 255, 255), yellow_mask);

        // Beyaz ve sari seritleri birlestir
        cv::Mat combined_mask;
        cv::bitwise_or(white_mask, yellow_mask, combined_mask);

        // Gurultuleri temizlemek icin Morfolojik Acma (Opening) islemi
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
        cv::morphologyEx(combined_mask, combined_mask, cv::MORPH_OPEN, kernel);

        // --- 5. Piksel Koordinatlarindan Metrik Koordinata (base_link) Projeksiyon ---
        // Aracın merkezinde duran 'base_link' govdesine gore:
        // +X: Ileri yon (metre)
        // +Y: Sol yon (metre)
        // +Z: Yukari yon (metre)
        pcl::PointCloud<pcl::PointXYZ> lane_cloud;
        lane_cloud.header.frame_id = "base_link";

        int roi_h = roi_rect.height;
        for (int r = 0; r < roi_h; r += 3) {
            for (int c = 0; c < img_w; c += 3) {
                if (combined_mask.at<uchar>(r, c) > 0) {
                    // Zemine gore yaklasik mesafe izdusumu (Perspektif donusum yaklasimi)
                    // r_norm: alt kenar 0.0 (en yakin), ust kenar 1.0 (en uzak)
                    double r_norm = 1.0 - (static_cast<double>(r) / roi_h);
                    
                    // Mesafe: 0.6 metreden max_dist_ metreye kadar olcekleme
                    double x_m = 0.6 + (r_norm * r_norm * (max_dist_ - 0.6));
                    
                    // Yanal konum: Merkeze gore sag (-) ve sol (+) yayilma
                    double c_norm = (static_cast<double>(c) / img_w) - 0.5;
                    double y_m = -c_norm * (x_m * 1.1); // Perspektif genislemesi

                    if (x_m > 0.5 && x_m <= max_dist_) {
                        pcl::PointXYZ pt;
                        pt.x = static_cast<float>(x_m);
                        pt.y = static_cast<float>(y_m);
                        pt.z = 0.0f; // Zemin duzlemi
                        lane_cloud.points.push_back(pt);
                    }
                }
            }
        }

        // --- 6. Nokta Bulutunu ROS Mesaji Olarak Yayinla ---
        sensor_msgs::PointCloud2 cloud_msg;
        pcl::toROSMsg(lane_cloud, cloud_msg);
        cloud_msg.header.stamp = msg->header.stamp;
        cloud_msg.header.frame_id = "base_link";
        lane_cloud_pub_.publish(cloud_msg);

        // --- 7. Debug Goruntusunu Yayinla (RViz veya rqt_image_view icin) ---
        if (debug_img_pub_.getNumSubscribers() > 0) {
            cv::Mat debug_colored;
            cv::cvtColor(combined_mask, debug_colored, cv::COLOR_GRAY2BGR);
            
            // Orijinal ROI uzerine yesil serit bindirme
            cv::Mat overlay;
            roi.copyTo(overlay);
            overlay.setTo(cv::Scalar(0, 255, 0), combined_mask);
            cv::addWeighted(roi, 0.6, overlay, 0.4, 0.0, roi);

            cv_bridge::CvImage debug_bridge;
            debug_bridge.header = msg->header;
            debug_bridge.encoding = sensor_msgs::image_encodings::BGR8;
            debug_bridge.image = frame; // Tam cerceveyi goster
            debug_img_pub_.publish(debug_bridge.toImageMsg());
        }
    }

    ros::NodeHandle nh_;
    ros::Subscriber img_sub_;
    ros::Publisher lane_cloud_pub_;
    ros::Publisher debug_img_pub_;

    std::string camera_topic_;
    int white_val_min_;
    int white_sat_max_;
    double camera_height_;
    double camera_pitch_deg_;
    double max_dist_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "lane_detector_node");
    LaneDetectorNode node;
    ros::spin();
    return 0;
}
