#include "dental_cv_nodes_cpp/vision.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iterator>
#include <map>
#include <sstream>
#include <stdexcept>

namespace dental_cv {
std::vector<Marker> detect_aruco(const cv::Mat &bgr, const std::string &dictionary_name) {
  cv::aruco::PREDEFINED_DICTIONARY_NAME code;
  if (dictionary_name == "DICT_5X5_50") code = cv::aruco::DICT_5X5_50;
  else if (dictionary_name == "DICT_4X4_50") code = cv::aruco::DICT_4X4_50;
  else if (dictionary_name == "DICT_ARUCO_ORIGINAL") code = cv::aruco::DICT_ARUCO_ORIGINAL;
  else throw std::invalid_argument("Unsupported ArUco dictionary: " + dictionary_name);

  cv::Mat gray;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  auto dict = cv::aruco::getPredefinedDictionary(code);
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  cv::aruco::detectMarkers(gray, dict, corners, ids);
  std::vector<Marker> out;
  for (size_t i = 0; i < ids.size(); ++i) {
    cv::Point2f center(0, 0);
    for (auto p : corners[i]) center += p;
    center *= (1.f / static_cast<float>(corners[i].size()));
    out.push_back({ids[i], center, corners[i]});
  }
  std::sort(out.begin(), out.end(), [](const Marker &a, const Marker &b) {return a.id < b.id;});
  return out;
}

bool four_marker_homography(const std::vector<Marker> &markers, cv::Mat &image_to_unit) {
  // Printed-board coordinate system, not current image ordering:
  // ID 0 = board top-left, 1 = top-right, 2 = bottom-left, 3 = bottom-right.
  std::map<int, cv::Point2f> by_id;
  for (const auto &m : markers) by_id[m.id] = m.center;
  if (!(by_id.count(0) && by_id.count(1) && by_id.count(2) && by_id.count(3))) return false;
  const cv::Point2f src[] = {by_id.at(0), by_id.at(1), by_id.at(3), by_id.at(2)};
  if (std::abs(cv::contourArea(std::vector<cv::Point2f>(std::begin(src), std::end(src)))) < 100.0) return false;
  const cv::Point2f dst[] = {{0,0},{1,0},{1,1},{0,1}};
  image_to_unit = cv::getPerspectiveTransform(src, dst);
  return true;
}

bool board_tooth_quad(const std::vector<Marker> &markers, const std::vector<double> &rect,
                      std::vector<cv::Point2f> &quad) {
  if (rect.size() != 4) return false;
  cv::Mat h;
  if (!four_marker_homography(markers, h)) return false;
  cv::Mat inv = h.inv();
  std::vector<cv::Point2f> unit = {
    {static_cast<float>(rect[0]), static_cast<float>(rect[1])},
    {static_cast<float>(rect[2]), static_cast<float>(rect[1])},
    {static_cast<float>(rect[2]), static_cast<float>(rect[3])},
    {static_cast<float>(rect[0]), static_cast<float>(rect[3])}
  };
  cv::perspectiveTransform(unit, quad, inv);
  return true;
}

cv::Rect manual_roi(const cv::Size &sz, const std::vector<double> &roi) {
  if (roi.size() != 4) throw std::invalid_argument("roi_xywh_norm requires [x,y,width,height]");
  int x0 = std::clamp(static_cast<int>(roi[0] * sz.width), 0, sz.width - 1);
  int y0 = std::clamp(static_cast<int>(roi[1] * sz.height), 0, sz.height - 1);
  int x1 = std::clamp(static_cast<int>((roi[0] + roi[2]) * sz.width), x0 + 1, sz.width);
  int y1 = std::clamp(static_cast<int>((roi[1] + roi[3]) * sz.height), y0 + 1, sz.height);
  return {x0, y0, x1-x0, y1-y0};
}

std::vector<Blemish> detect_blemishes(const cv::Mat &bgr, const cv::Mat &roi_mask,
                                     int threshold, double min_area, double max_area) {
  cv::Mat gray, blurred, binary;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  cv::GaussianBlur(gray, blurred, {5,5}, 0);
  cv::inRange(blurred, cv::Scalar(0), cv::Scalar(std::clamp(threshold,0,255)), binary);
  cv::bitwise_and(binary, roi_mask, binary);
  const auto kernel = cv::getStructuringElement(cv::MORPH_RECT, {3,3});
  cv::morphologyEx(binary, binary, cv::MORPH_OPEN, kernel);
  cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, kernel);
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  std::vector<Blemish> out;
  for (const auto &cnt : contours) {
    double area = cv::contourArea(cnt);
    if (area < min_area || area > max_area) continue;
    const cv::Moments moments = cv::moments(cnt);
    if (moments.m00 < 1.0) continue;
    Blemish b;
    b.center = {static_cast<int>(std::lround(moments.m10/moments.m00)),
                static_cast<int>(std::lround(moments.m01/moments.m00))};
    b.box = cv::boundingRect(cnt);
    b.area = area;
    out.push_back(b);
  }
  std::sort(out.begin(), out.end(), [](const Blemish &a, const Blemish &b) {return a.area > b.area;});
  return out;
}

void annotate_markers(cv::Mat &bgr, const std::vector<Marker> &marks) {
  for (const auto &m : marks) {
    std::vector<cv::Point> poly;
    for (auto p : m.corners) poly.emplace_back(cv::Point(cvRound(p.x),cvRound(p.y)));
    cv::polylines(bgr, poly, true, {0,220,0}, 2);
    cv::circle(bgr, m.center, 4, {0,0,255}, -1);
    cv::putText(bgr, "ID " + std::to_string(m.id), m.center+cv::Point2f(-30,-12),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, {0,255,255}, 2);
  }
}
void annotate_blemishes(cv::Mat &bgr, const std::vector<Blemish> &spots) {
  for (const auto &spot : spots) {
    cv::rectangle(bgr, spot.box, {0,0,255}, 2);
    cv::circle(bgr, spot.center, 4, {0,255,255}, -1);
    const std::string label = spot.has_xyz ? "blemish z=" + cv::format("%.3fm",spot.xyz_m[2]) : "blemish 2D";
    cv::putText(bgr,label,{spot.box.x,std::max(18,spot.box.y-8)},cv::FONT_HERSHEY_SIMPLEX,.52,{0,0,255},2);
  }
}
std::string json_escape(const std::string &s) {
  std::ostringstream out;
  for (unsigned char c : s) {
    switch (c) {
      case '"': out << "\\\""; break;
      case '\\': out << "\\\\"; break;
      case '\n': out << "\\n"; break;
      case '\r': out << "\\r"; break;
      case '\t': out << "\\t"; break;
      default: if (c < 0x20) {out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<unsigned>(c) << std::dec;}
               else out << static_cast<char>(c);
    }
  }
  return out.str();
}
std::string marker_json(const Marker &m) {
  std::ostringstream s; s << std::fixed << std::setprecision(3);
  s << "{\"id\":" << m.id << ",\"center_px\":[" << m.center.x << ',' << m.center.y
    << "],\"corners_px\":[";
  for (size_t j=0;j<m.corners.size();++j) {
    if (j) s<<',';
    s<<'['<<m.corners[j].x<<','<<m.corners[j].y<<']';
  }
  s << "],\"label_source\":\"aruco_decoded\"}";
  return s.str();
}
} // namespace dental_cv
