#pragma once

#include <opencv2/core.hpp>
#include <opencv2/aruco.hpp>
#include <array>
#include <string>
#include <vector>

namespace dental_cv {
struct Marker {
  int id = -1;
  cv::Point2f center;
  std::vector<cv::Point2f> corners;
};
struct Blemish {
  cv::Point center;
  cv::Rect box;
  double area = 0.0;
  bool has_xyz = false;
  cv::Vec3d xyz_m{0, 0, 0};
};
std::vector<Marker> detect_aruco(const cv::Mat &bgr, const std::string &dictionary_name);
bool four_marker_homography(const std::vector<Marker> &markers, cv::Mat &image_to_unit);
bool board_tooth_quad(const std::vector<Marker> &markers, const std::vector<double> &unit_xyxy,
                      std::vector<cv::Point2f> &quad);
cv::Rect manual_roi(const cv::Size &size, const std::vector<double> &xywh_norm);
std::vector<Blemish> detect_blemishes(const cv::Mat &bgr, const cv::Mat &mask,
                                     int dark_threshold, double min_area_px, double max_area_px);
void annotate_markers(cv::Mat &bgr, const std::vector<Marker> &markers);
void annotate_blemishes(cv::Mat &bgr, const std::vector<Blemish> &spots);
std::string json_escape(const std::string &text);
std::string marker_json(const Marker &marker);
}
