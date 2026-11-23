#pragma once

#include <opencv2/core.hpp>
#include <string>
#include <stdexcept>
#include <vector>

namespace dental_perception {
struct Transform {
  cv::Matx33d rotation = cv::Matx33d::eye();
  cv::Vec3d translation{0, 0, 0};
  cv::Vec3d point(const cv::Vec3d &p) const {
    return rotation * p + translation;
  }
  Transform inverse() const {
    return {rotation.t(), -(rotation.t() * translation)};
  }
  Transform operator*(const Transform &b) const {
    return {rotation * b.rotation, point(b.translation)};
  }
};
struct Camera {
  cv::Matx33d k = cv::Matx33d::eye();
  cv::Mat distortion;
  int width = 0, height = 0;
  void validate() const;
};
struct Marker {
  int id;
  Transform jaw_from_marker;
};
struct JawEstimate {
  Transform camera_from_jaw;
  double reprojection_px;
  int markers;
  int depth_support_markers = 0;
};
struct MarkersNotVisible : std::runtime_error {
  int visible;
  explicit MarkersNotVisible(int seen, int required)
      : std::runtime_error("Visible jaw markers: "+std::to_string(seen)+"; need "+std::to_string(required)), visible(seen) {}
};
struct Tooth {
  std::string id;
  Transform camera_from_tooth;
};
struct Finding {
  std::string tooth_id;
  cv::Point2d pixel;
  cv::Vec3d point, normal;
  double confidence;
};
struct Inspection {
  std::vector<Finding> findings;
  cv::Mat overlay;
};
struct Settings {
  double crown_half_size_m = 0.003;
  double crown_margin_m = 0.0004;
  double depth_tolerance_m = 0.004;
  int minimum_tooth_pixels = 16;
  int minimum_depth_pixels = 6;
  int minimum_blob_pixels = 3;
  double black_threshold = 70;
};
// Shared, resolution-aware camera diagnostic banner; never modifies detector input.
void draw_hud(cv::Mat &image, const std::string &title, const std::string &detail,
              const cv::Scalar &accent);
JawEstimate localise(const cv::Mat &bgr, const Camera &camera,
                     const std::vector<Marker> &layout, double marker_size_m,
                     int minimum_markers, double maximum_reprojection_px,
                     cv::Mat *overlay = nullptr, double jaw_yaw_offset_rad = 0.,
                     const Transform *base_from_camera = nullptr, double table_height_m = 0.,
                     const cv::Mat *registered_depth_m = nullptr, double depth_tolerance_m = .01);
Inspection inspect(const cv::Mat &bgr, const cv::Mat &depth_m,
                   const Camera &camera, const std::vector<Tooth> &teeth,
                   const Settings &settings = {}, cv::Mat *diagnostic_overlay = nullptr);
} // namespace dental_perception
