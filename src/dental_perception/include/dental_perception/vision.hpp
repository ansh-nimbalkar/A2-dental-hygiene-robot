#pragma once
#include <utility>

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
  double geometry_error_m = 0, depth_bias_m = 0;
  bool inspection_ready = true;
};
struct MarkersNotVisible : std::runtime_error {
  int visible;
  explicit MarkersNotVisible(int seen, int required, const std::string &detail = "")
      : std::runtime_error(detail.empty() ? "Visible jaw markers: "+std::to_string(seen)+"; need "+std::to_string(required) : detail), visible(seen) {}
};
struct TapeColours {
  cv::Scalar green_low{35,80,50}, green_high{100,255,255};
  cv::Scalar orange_low{160,65,60}, orange_high{20,255,255};
};
// Raw HSV/chromatic mask; each caller retains its existing morphology and
// metric geometry checks. Mirrored by Python rack_colour.colour_masks().
cv::Mat tape_colour_mask(const cv::Mat &image, const cv::Scalar &low,
                         const cv::Scalar &high, bool green);
// Grounded v12 pose: orange perimeter, green front-left L. At least three
// observed edges; independent depth determines close-view inspection readiness.
JawEstimate localise_jaw_edges(const cv::Mat &image, const cv::Mat &depth, const Camera &camera,
                               const Transform &base_from_camera, double support_height_m,
                               const TapeColours &colours, cv::Mat &overlay, bool depth_verification=true);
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
  double depth_reference_bias_m = 0.;
  int depth_reference_patches = 0;
  double crown_depth_reference_bias_m = 0.;
  int crown_depth_reference_teeth = 0;
  int rgb_only_teeth = 0;  // Clean teeth checked in RGB after jaw-base validation.
  int target_depth_teeth = 0;  // Stained teeth with measured local depth support.
};
struct Settings {
  double crown_half_size_m = 0.003;
  double crown_margin_m = 0.0004;
  double depth_tolerance_m = 0.004;
  int minimum_tooth_pixels = 16;
  int minimum_depth_pixels = 6;
  int minimum_blob_pixels = 3;
  double black_threshold = 70;
  bool depth_verification = true;
};
// Three distinct, registered observations. Invalid depth requires a valid majority;
// persistent surface bias is deliberately preserved for the existing depth gate.
std::pair<cv::Mat,cv::Mat> median_rgbd(const std::vector<cv::Mat> &rgb,
                                      const std::vector<cv::Mat> &depth,
                                      double maximum_spread_m=.004);
cv::Mat median_rgb(const std::vector<cv::Mat> &rgb);
// Diagnostic geometry and its original colour-image pixels. Never modifies depth.
std::vector<cv::Point3f> depth_cloud_points(const cv::Mat &depth_m,
                                          const Camera &camera,int stride=1,
                                          std::vector<cv::Point> *source_pixels=nullptr);
// Shared, resolution-aware camera diagnostic banner; never modifies detector input.
void draw_hud(cv::Mat &image, const std::string &title, const std::string &detail,
              const cv::Scalar &accent);
JawEstimate localise(const cv::Mat &bgr, const Camera &camera,
                     const std::vector<Marker> &layout, double marker_size_m,
                     int minimum_markers, double maximum_reprojection_px,
                     cv::Mat *overlay = nullptr, double jaw_yaw_offset_rad = 0.,
                     const Transform *base_from_camera = nullptr, double table_height_m = 0.,
                     const cv::Mat *registered_depth_m = nullptr, double depth_tolerance_m = .01);
// With an independently validated jaw base, clean teeth use RGB only; local
// measured depth is required only on teeth containing detected black blemishes.
Inspection inspect(const cv::Mat &bgr, const cv::Mat &depth_m,
                   const Camera &camera, const std::vector<Tooth> &teeth,
                   const Settings &settings = {}, cv::Mat *diagnostic_overlay = nullptr,
                   const Transform *camera_from_jaw = nullptr);
} // namespace dental_perception
