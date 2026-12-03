#include "dental_perception/vision.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <set>
#include <sstream>
#include <stdexcept>

namespace dental_perception {
namespace {
// Projection of millimetre-quantised depth can straddle an existing band by
// a few micrometres. This 0.01 mm allowance is not a new surface tolerance.
constexpr double depth_boundary_epsilon_m=1e-5;
double median(std::vector<double> v) {
  if (v.empty())
    throw std::runtime_error("No measured samples");
  auto mid = v.begin() + v.size() / 2;
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}
std::vector<cv::Point2f> project(const std::vector<cv::Point3d> &p,
                                 const Camera &camera) {
  std::vector<cv::Point2d> precise;
  cv::projectPoints(p, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), camera.k,
                    camera.distortion, precise);
  std::vector<cv::Point2f> image;
  for (const auto &v : precise)
    image.emplace_back(v.x, v.y);
  return image;
}
cv::Vec3d ray(const cv::Point2d &pixel, const Camera &camera) {
  std::vector<cv::Point2d> undistorted;
  cv::undistortPoints(std::vector<cv::Point2d>{pixel}, undistorted, camera.k,
                      camera.distortion);
  return {undistorted[0].x, undistorted[0].y, 1};
}
struct SurfaceSample {
  cv::Point pixel;
  cv::Vec3d local;
  double offset;
};
struct CrownDepth {
  int bright_pixels=0;
  std::vector<SurfaceSample> valid;
};
bool on_crown(const SurfaceSample &sample,double half) {
  return std::abs(sample.local[0])<=half && std::abs(sample.local[1])<=half;
}
// Only distributed crown evidence may establish the optional shared depth datum.
// Individual targets use the simpler measured-sample check below, not this hull.
bool distributed_surface(const std::vector<SurfaceSample> &samples,double half) {
  if(samples.size()<6)return false;
  std::vector<cv::Point2f> xy,hull;
  for(const auto &sample:samples)xy.emplace_back(sample.local[0],sample.local[1]);
  cv::convexHull(xy,hull);
  if(hull.size()<3 || cv::contourArea(hull)<half*half)return false;
  const auto bounds=cv::minAreaRect(hull).size;
  return std::min(bounds.width,bounds.height)>=.8*half &&
         cv::pointPolygonTest(hull,{0,0},true)>=-.0001;
}
} // namespace
cv::Mat median_rgb(const std::vector<cv::Mat> &rgb) {
  if(rgb.size()!=3 || rgb[0].empty())throw std::runtime_error("RGB fusion requires three observations");
  for(const auto &image:rgb)
    if(image.type()!=CV_8UC3 || image.size()!=rgb[0].size())
      throw std::runtime_error("RGB fusion image sizes/types disagree");
  cv::Mat image,upper;
  cv::min(rgb[0],rgb[1],image);cv::max(rgb[0],rgb[1],upper);
  cv::min(upper,rgb[2],upper);cv::max(image,upper,image);
  return image;
}
std::pair<cv::Mat,cv::Mat> median_rgbd(const std::vector<cv::Mat> &rgb,
                                      const std::vector<cv::Mat> &depth,double maximum_spread_m) {
  if(rgb.size()!=3 || depth.size()!=3 || rgb[0].empty() ||
     !std::isfinite(maximum_spread_m) || maximum_spread_m<=0)
    throw std::runtime_error("RGB-D fusion requires three observations");
  for(int i=0;i<3;++i)
    if(rgb[i].type()!=CV_8UC3 || depth[i].type()!=CV_32FC1 ||
       rgb[i].size()!=rgb[0].size() || depth[i].size()!=rgb[0].size())
      throw std::runtime_error("RGB-D fusion image sizes/types disagree");
  // OpenCV min/max use vectorised image operations; keep the per-pixel depth
  // majority check scalar without repeated Mat::at or per-channel access.
  cv::Mat image=median_rgb(rgb),surface(rgb[0].size(),CV_32FC1,cv::Scalar(0));
  for(int y=0;y<image.rows;++y){
    const auto *a=depth[0].ptr<float>(y),*b=depth[1].ptr<float>(y),*c=depth[2].ptr<float>(y);
    auto *out=surface.ptr<float>(y);
    for(int x=0;x<image.cols;++x){
      float values[3];int count=0;
      for(float z:{a[x],b[x],c[x]})if(std::isfinite(z)&&z>0)values[count++]=z;
      if(count==3){
        std::sort(values,values+3);
        if(std::min(values[1]-values[0],values[2]-values[1])<=maximum_spread_m)out[x]=values[1];
      }else if(count==2&&std::abs(values[0]-values[1])<=maximum_spread_m)out[x]=(values[0]+values[1])*.5f;
    }
  }
  return {image,surface};
}
std::vector<cv::Point3f> depth_cloud_points(const cv::Mat &depth,const Camera &camera,int stride,
                                          std::vector<cv::Point> *source_pixels) {
  camera.validate();
  if(source_pixels)source_pixels->clear();
  if(depth.type()!=CV_32FC1 || depth.cols!=camera.width || depth.rows!=camera.height || stride<1)
    throw std::runtime_error("Diagnostic depth/intrinsics/stride mismatch");
  const std::size_t capacity=std::size_t((depth.cols+stride-1)/stride)*((depth.rows+stride-1)/stride);
  std::vector<cv::Point3f> points;points.reserve(capacity);
  if(source_pixels)source_pixels->reserve(capacity);
  // RealSense colour-aligned CameraInfo normally has zero distortion. Avoid a
  // million redundant undistortion solves for the full-resolution preview.
  if(cv::norm(camera.distortion,cv::NORM_INF)<1e-12){
    for(int y=0;y<depth.rows;y+=stride){
      const auto *row=depth.ptr<float>(y);
      for(int x=0;x<depth.cols;x+=stride){
        const float z=row[x];if(!std::isfinite(z)||z<=0)continue;
        const cv::Point3f p((x-camera.k(0,2))*z/camera.k(0,0),(y-camera.k(1,2))*z/camera.k(1,1),z);
        if(!std::isfinite(p.x)||!std::isfinite(p.y))continue;
        points.push_back(p);if(source_pixels)source_pixels->emplace_back(x,y);
      }
    }
    return points;
  }
  std::vector<cv::Point2d> pixels,normalized;
  std::vector<float> ranges;
  pixels.reserve(capacity);ranges.reserve(capacity);
  for(int y=0;y<depth.rows;y+=stride)for(int x=0;x<depth.cols;x+=stride){
    const float z=depth.at<float>(y,x);
    if(std::isfinite(z)&&z>0){pixels.emplace_back(x,y);ranges.push_back(z);}
  }
  if(pixels.empty())return points;
  cv::undistortPoints(pixels,normalized,camera.k,camera.distortion);
  for(std::size_t i=0;i<ranges.size();++i){
    const cv::Point3f point(normalized[i].x*ranges[i],normalized[i].y*ranges[i],ranges[i]);
    if(std::isfinite(point.x)&&std::isfinite(point.y)&&std::isfinite(point.z)){
      points.push_back(point);
      if(source_pixels)source_pixels->emplace_back(cvRound(pixels[i].x),cvRound(pixels[i].y));
    }
  }
  return points;
}
void draw_hud(cv::Mat &image,const std::string &title,const std::string &detail,
              const cv::Scalar &accent) {
  if(image.empty())return;
  const double font=std::clamp(image.cols/1600.,.38,.65);
  const int line_height=std::max(15,cvRound(25*font)),pad=8;
  std::vector<std::string> lines;
  std::istringstream paragraphs(detail);std::string paragraph;
  while(std::getline(paragraphs,paragraph) && lines.size()<3){
    std::istringstream words(paragraph);std::string word,line;
    while(words>>word){
      const auto candidate=line.empty()?word:line+" "+word;
      if(!line.empty() && cv::getTextSize(candidate,cv::FONT_HERSHEY_SIMPLEX,font,1,nullptr).width>image.cols-2*pad-6){
        lines.push_back(line);line=word;
        if(lines.size()>=3)break;
      }else line=candidate;
    }
    if(!line.empty() && lines.size()<3)lines.push_back(line);
  }
  const int height=std::min(image.rows,2*pad+line_height*(1+static_cast<int>(lines.size())));
  auto panel=image(cv::Rect(0,0,image.cols,height));
  cv::Mat shade(panel.size(),panel.type(),cv::Scalar(24,29,38));
  cv::addWeighted(panel,.15,shade,.85,0,panel);
  cv::rectangle(image,{0,0},{4,height-1},accent,cv::FILLED);
  cv::putText(image,title,{pad,pad+line_height-3},cv::FONT_HERSHEY_SIMPLEX,font,
              accent,1,cv::LINE_AA);
  int y=pad+2*line_height-3;
  for(const auto &line:lines){
    cv::putText(image,line,{pad,y},cv::FONT_HERSHEY_SIMPLEX,font,cv::Scalar(235,240,247),1,cv::LINE_AA);
    y+=line_height;
  }
}
void Camera::validate() const {
  if (width <= 0 || height <= 0 || !cv::checkRange(cv::Mat(k)) ||
      k(0, 0) <= 1 || k(1, 1) <= 1 || k(0, 2) < 0 || k(0, 2) >= width ||
      k(1, 2) < 0 || k(1, 2) >= height || !cv::checkRange(distortion))
    throw std::runtime_error("Invalid camera intrinsics/resolution");
}
JawEstimate localise(const cv::Mat &bgr, const Camera &camera,
                     const std::vector<Marker> &layout, double size,
                     int minimum_markers, double max_error, cv::Mat *overlay,
                     double jaw_yaw_offset, const Transform *base_from_camera,
                     double table_height, const cv::Mat *depth, double depth_tolerance) {
  camera.validate();
  if (bgr.cols != camera.width || bgr.rows != camera.height || size <= 0 ||
      !std::isfinite(jaw_yaw_offset))
    throw std::runtime_error("Localisation image/intrinsics mismatch");
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  auto parameters = cv::aruco::DetectorParameters::create();
  parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  parameters->cornerRefinementWinSize = 5;
  parameters->cornerRefinementMinAccuracy = .01;
  cv::aruco::detectMarkers(
      bgr, cv::aruco::getPredefinedDictionary(cv::aruco::DICT_ARUCO_ORIGINAL),
      corners, ids, parameters);
  if (overlay) {
    *overlay = bgr.clone();
    cv::aruco::drawDetectedMarkers(*overlay, corners, ids);
  }
  std::map<int, Transform> wanted;
  for (const auto &m : layout)
    wanted.emplace(m.id, m.jaw_from_marker);
  std::set<int> seen;
  std::vector<cv::Point3d> object;
  std::vector<cv::Point2f> pixels;
  const double h = size / 2;
  const std::vector<cv::Vec3d> square{
      {-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  for (std::size_t i = 0; i < ids.size(); ++i) {
    if (!wanted.count(ids[i]))
      continue;
    if (!seen.insert(ids[i]).second)
      throw std::runtime_error("Duplicate marker ID");
    for (int c = 0; c < 4; ++c) {
      auto p = wanted.at(ids[i]).point(square[c]);
      object.emplace_back(p[0], p[1], p[2]);
      pixels.push_back(corners[i][c]);
    }
  }
  if (static_cast<int>(seen.size()) < minimum_markers)
    throw MarkersNotVisible(static_cast<int>(seen.size()), minimum_markers);
  int depth_support = 0;
  if (depth) {
    std::ostringstream depth_details;
    if (!base_from_camera || depth->type()!=CV_32FC1 || depth->size()!=bgr.size() ||
        !std::isfinite(depth_tolerance) || depth_tolerance<=0)
      throw std::runtime_error("Jaw localisation requires registered metric depth and timestamped robot TF");
    cv::Mat grey; cv::cvtColor(bgr,grey,cv::COLOR_BGR2GRAY);
    for (std::size_t index=0;index<ids.size();++index) {
      if (!wanted.count(ids[index])) continue;
      std::vector<cv::Point> polygon;
      for (const auto &point:corners[index]) polygon.emplace_back(cvRound(point.x),cvRound(point.y));
      cv::Mat mask=cv::Mat::zeros(bgr.size(),CV_8U);
      cv::fillConvexPoly(mask,polygon,255);cv::erode(mask,mask,cv::Mat());
      const auto bounds=cv::boundingRect(polygon)&cv::Rect(0,0,bgr.cols,bgr.rows);
      std::vector<cv::Point2d> samples;std::vector<double> distances;
      for (int y=bounds.y;y<bounds.y+bounds.height;++y)
        for (int x=bounds.x;x<bounds.x+bounds.width;++x) {
          const double z=depth->at<float>(y,x);
          // White cells provide depth even when black ink has missing returns.
          if(mask.at<unsigned char>(y,x) && grey.at<unsigned char>(y,x)>110 && std::isfinite(z) && z>0) {
            samples.emplace_back(x,y);distances.push_back(z);
          }
        }
      if (samples.size()<8) {
        depth_details << "; ID " << ids[index] << ": " << samples.size() << " valid white pixels";
        continue;
      }
      std::vector<cv::Point2d> rays;cv::undistortPoints(samples,rays,camera.k,camera.distortion);
      std::vector<double> residuals;
      const double expected=table_height+wanted.at(ids[index]).translation[2];
      for(std::size_t i=0;i<rays.size();++i) {
        auto point=base_from_camera->point(cv::Vec3d(rays[i].x,rays[i].y,1)*distances[i]);
        residuals.push_back(point[2]-expected);
      }
      const double offset=median(residuals);
      std::vector<double> deviations;for(double value:residuals)deviations.push_back(std::abs(value-offset));
      const double spread=median(deviations);
      depth_details << "; ID " << ids[index] << cv::format(": offset %+.1f mm, MAD %.1f mm",offset*1000,spread*1000);
      if(std::abs(offset)<=depth_tolerance && spread<=depth_tolerance*.5) ++depth_support;
    }
    if(depth_support<minimum_markers)
      throw std::runtime_error("Insufficient marker/table depth support: "+std::to_string(depth_support)+
                               "/"+std::to_string(seen.size())+" markers within "+
                               cv::format("%.1f mm",depth_tolerance*1000)+depth_details.str());
  }
  cv::Vec3d rvec, tvec;
  cv::Matx33d rotation;
  if (base_from_camera) {
    if (!std::isfinite(table_height))
      throw std::runtime_error("Non-finite table height");
    std::vector<cv::Point2d> measured;
    cv::Point2d object_mean{}, measured_mean{};
    for (std::size_t i = 0; i < object.size(); ++i) {
      const auto direction = base_from_camera->rotation * ray(pixels[i], camera);
      if (std::abs(direction[2]) < 1e-6)
        throw std::runtime_error("Marker ray is parallel to the table");
      const double distance = (table_height + object[i].z - base_from_camera->translation[2]) / direction[2];
      if (distance <= 0)
        throw std::runtime_error("Marker table intersection is behind the camera");
      const auto point = base_from_camera->translation + direction * distance;
      measured.emplace_back(point[0], point[1]);
      object_mean += cv::Point2d(object[i].x, object[i].y);
      measured_mean += measured.back();
    }
    object_mean *= 1. / object.size();
    measured_mean *= 1. / measured.size();
    double dot = 0, cross = 0;
    for (std::size_t i = 0; i < object.size(); ++i) {
      const auto a = cv::Point2d(object[i].x, object[i].y) - object_mean;
      const auto b = measured[i] - measured_mean;
      dot += a.dot(b); cross += a.x*b.y - a.y*b.x;
    }
    if (std::hypot(dot, cross) < 1e-10)
      throw std::runtime_error("Degenerate table marker layout");
    const double yaw = std::atan2(cross, dot), c = std::cos(yaw), s = std::sin(yaw);
    const Transform base_from_layout{{c,-s,0,s,c,0,0,0,1},
        {measured_mean.x-c*object_mean.x+s*object_mean.y,
         measured_mean.y-s*object_mean.x-c*object_mean.y, table_height}};
    const auto fitted = base_from_camera->inverse() * base_from_layout;
    rotation = fitted.rotation; tvec = fitted.translation;
    cv::Rodrigues(rotation, rvec);
  } else {
    cv::Mat inliers;
    if (!cv::solvePnPRansac(object, pixels, camera.k, camera.distortion, rvec,
                          tvec, false, 150, max_error, .995, inliers,
                          cv::SOLVEPNP_ITERATIVE) &&
      // A valid planar board can fail RANSAC's minimal-sample initialisation.
      // The full-board fallback still passes all facing/reprojection checks below.
      !cv::solvePnP(object, pixels, camera.k, camera.distortion, rvec, tvec,
                    false, cv::SOLVEPNP_SQPNP))
      throw std::runtime_error("Jaw PnP failed");
    cv::solvePnPRefineLM(object, pixels, camera.k, camera.distortion, rvec, tvec);
    cv::Rodrigues(rvec, rotation);
  }
  if (!cv::checkRange(cv::Mat(rotation)) || !cv::checkRange(cv::Mat(tvec)) ||
      (rotation * cv::Vec3d(0, 0, 1)).dot(-tvec) <= 0)
    throw std::runtime_error("Jaw pose has an invalid/back-facing solution");
  for (const auto &p : object)
    if ((rotation * cv::Vec3d(p.x, p.y, p.z) + tvec)[2] <= 0)
      throw std::runtime_error("Jaw solution is behind the camera");
  std::vector<cv::Point2d> projected;
  cv::projectPoints(object, rvec, tvec, camera.k, camera.distortion, projected);
  double sum = 0, worst = 0;
  for (std::size_t i = 0; i < pixels.size(); ++i) {
    const double error =
        cv::norm(projected[i] - cv::Point2d(pixels[i].x, pixels[i].y));
    sum += error * error;
    worst = std::max(worst, error);
  }
  const double rms = std::sqrt(sum / pixels.size());
  if (rms > max_error || worst > 2.5 * max_error)
    throw std::runtime_error(cv::format("Jaw reprojection RMS %.2f px, max %.2f px exceeds limits %.2f/%.2f px",
                                      rms, worst, max_error, 2.5*max_error));
  const double c = std::cos(jaw_yaw_offset), s = std::sin(jaw_yaw_offset);
  const cv::Matx33d offset{c, -s, 0, s, c, 0, 0, 0, 1};
  Transform jaw{rotation * offset, tvec};
  if (overlay) {
    cv::Vec3d jaw_rvec;
    cv::Rodrigues(jaw.rotation, jaw_rvec);
    if (!base_from_camera)
      cv::drawFrameAxes(*overlay, camera.k, camera.distortion, jaw_rvec, tvec, .03);
  }
  return {jaw, rms, static_cast<int>(seen.size()), depth_support};
}
Inspection inspect(const cv::Mat &bgr, const cv::Mat &depth,
                   const Camera &camera, const std::vector<Tooth> &teeth,
                   const Settings &s, cv::Mat *diagnostic_overlay,
                   const Transform *camera_from_jaw) {
  camera.validate();
  if (bgr.type() != CV_8UC3 || (s.depth_verification &&
      (depth.type() != CV_32FC1 || bgr.size() != depth.size())) || bgr.cols != camera.width ||
      bgr.rows != camera.height || teeth.empty())
    throw std::runtime_error(
        "RGB/depth/intrinsics are not registered or no teeth requested");
  cv::Mat grey;
  cv::cvtColor(bgr, grey, cv::COLOR_BGR2GRAY);
  std::vector<cv::Mat> masks;
  std::vector<std::vector<cv::Point>> crown_polygons;
  std::vector<double> brightness;
  const double h = s.crown_half_size_m - s.crown_margin_m;
  if (h <= 0)
    throw std::runtime_error("Invalid crown margin");
  for (const auto &tooth : teeth) {
    const auto &t = tooth.camera_from_tooth;
    const cv::Vec3d n = t.rotation * cv::Vec3d(0, 0, 1);
    if (n.dot(-t.translation) <= 0)
      throw std::runtime_error("Tooth is back-facing: " + tooth.id);
    std::vector<cv::Point3d> points;
    for (const auto &p : std::vector<cv::Vec3d>{
             {-h, -h, 0}, {h, -h, 0}, {h, h, 0}, {-h, h, 0}}) {
      auto q = t.point(p);
      if (q[2] <= 0)
        throw std::runtime_error("Tooth is behind camera: " + tooth.id);
      points.emplace_back(q[0], q[1], q[2]);
    }
    auto projected = project(points, camera);
    std::vector<cv::Point> polygon;
    for (auto p : projected) {
      if (p.x < 1 || p.y < 1 || p.x >= bgr.cols - 1 || p.y >= bgr.rows - 1)
        throw std::runtime_error("Tooth outside the image: " + tooth.id);
      polygon.emplace_back(cvRound(p.x), cvRound(p.y));
    }
    cv::Mat mask = cv::Mat::zeros(bgr.size(), CV_8U);
    cv::fillConvexPoly(mask, polygon, 255);
    if (cv::countNonZero(mask) < s.minimum_tooth_pixels)
      throw std::runtime_error("Insufficient tooth image resolution: " +
                               tooth.id);
    const auto bounds=cv::boundingRect(polygon);
    for (int y = bounds.y; y < bounds.y+bounds.height; ++y)
      for (int x = bounds.x; x < bounds.x+bounds.width; ++x)
        if (mask.at<unsigned char>(y, x))
          brightness.push_back(grey.at<unsigned char>(y, x));
    masks.push_back(mask);
    crown_polygons.push_back(polygon);
  }
  // Keep a white reference even when a requested tooth is mostly ink.
  auto white_index = brightness.begin() +
                     static_cast<std::ptrdiff_t>(brightness.size() * 0.95);
  std::nth_element(brightness.begin(), white_index, brightness.end());
  const double white = *white_index;
  if (white < 110)
    throw std::runtime_error("Teeth are too dark for a reliable inspection");
  const double threshold = std::min(s.black_threshold, white * .40);
  Inspection result;
  result.overlay = bgr.clone();
  for (std::size_t i = 0; i < crown_polygons.size(); ++i) {
    cv::polylines(result.overlay, std::vector<std::vector<cv::Point>>{crown_polygons[i]},
                  true, cv::Scalar(0, 190, 0), 1);
    const auto bounds = cv::boundingRect(crown_polygons[i]);
    const auto &id = teeth[i].id;
    cv::putText(result.overlay, id.substr(id.size() > 2 ? id.size()-2 : 0),
                {bounds.x, bounds.y-2}, cv::FONT_HERSHEY_SIMPLEX, std::clamp(bgr.cols/2000.,.3,.55),
                cv::Scalar(0, 190, 0), 1);
  }
  if (diagnostic_overlay)
    *diagnostic_overlay = result.overlay;
  if(camera_from_jaw && s.depth_verification){
    // Independent flat regions verified against the v12 CAD: base top Z=5 mm.
    // Estimate a shared normal-depth datum, never an arbitrary tooth correction.
    // Raw cloud and TF remain unchanged so hand-eye errors stay visible in RViz.
    const auto &jaw=*camera_from_jaw;
    const auto normal=jaw.rotation*cv::Vec3d(0,0,1);
    if(normal.dot(-jaw.translation)<=0 ||
       !cv::checkRange(cv::Mat(jaw.rotation)) || !cv::checkRange(cv::Mat(jaw.translation)))
      throw std::runtime_error("Invalid jaw base depth reference transform");
    std::vector<double> patch_offsets;
    for(const auto &centre:std::vector<cv::Vec3d>{{-.03,-.014,.005},{.03,-.014,.005},
                                                 {-.075,0,.005},{.075,0,.005}}){
      std::vector<cv::Point3d> corners;
      for(const auto &delta:std::vector<cv::Vec3d>{{-.006,-.003,0},{.006,-.003,0},
                                                  {.006,.003,0},{-.006,.003,0}}){
        const auto p=jaw.point(centre+delta);
        if(p[2]<=0)throw std::runtime_error("Jaw base depth reference behind camera");
        corners.emplace_back(p[0],p[1],p[2]);
      }
      std::vector<cv::Point> polygon;bool visible=true;
      for(const auto &p:project(corners,camera)){
        if(p.x<1 || p.y<1 || p.x>=bgr.cols-1 || p.y>=bgr.rows-1)visible=false;
        polygon.emplace_back(cvRound(p.x),cvRound(p.y));
      }
      if(!visible)continue;
      cv::Mat mask=cv::Mat::zeros(bgr.size(),CV_8U);cv::fillConvexPoly(mask,polygon,255);
      const auto bounds=cv::boundingRect(polygon);std::vector<double> offsets;int bright=0;
      for(int y=bounds.y;y<bounds.y+bounds.height;++y)for(int x=bounds.x;x<bounds.x+bounds.width;++x){
        if(!mask.at<unsigned char>(y,x) || grey.at<unsigned char>(y,x)<white*.75)continue;
        ++bright;const float z=depth.at<float>(y,x);
        if(std::isfinite(z)&&z>0)offsets.push_back(normal.dot(ray({double(x),double(y)},camera)*z-jaw.point(centre)));
      }
      bool supported=offsets.size()>=10 && offsets.size()>=.5*bright;
      if(supported){
        const double offset=median(offsets);std::vector<double> deviations;
        for(double v:offsets)deviations.push_back(std::abs(v-offset));
        supported=median(deviations)<=s.depth_tolerance_m*.5+1e-6;
        if(supported)patch_offsets.push_back(offset);
      }
      cv::polylines(result.overlay,std::vector<std::vector<cv::Point>>{polygon},true,
                    supported?cv::Scalar(220,190,50):cv::Scalar(0,165,255),1);
    }
    if(patch_offsets.size()<3)
      throw std::runtime_error("Insufficient stable jaw-base depth reference: "+
          std::to_string(patch_offsets.size())+"/4 patches; need 3");
    const double centre=median(patch_offsets);
    std::vector<double> coherent;
    for(double v:patch_offsets)
      if(std::abs(v-centre)<=.75*s.depth_tolerance_m+1e-6)coherent.push_back(v);
    // Centre the already-coherent patch estimates. With four patches, an
    // upper median can add a whole depth step (e.g. 6.9,6.9,8.9,8.9 -> 8.9).
    // Keep the existing outlier/coherence checks, but use the midpoint median.
    std::sort(coherent.begin(),coherent.end());
    const double bias=coherent.empty()?centre:
        (coherent[(coherent.size()-1)/2]+coherent[coherent.size()/2])*.5;
    if(coherent.size()<3 || std::abs(bias)>.012+1e-6)
      throw std::runtime_error(cv::format("Jaw-base depth datum inconsistent: offset %.1f mm, %zu/4 coherent patches, range %.1f mm; check camera/workcell alignment",
          bias*1000.,coherent.size(),(*std::max_element(patch_offsets.begin(),patch_offsets.end())-
                      *std::min_element(patch_offsets.begin(),patch_offsets.end()))*1000.));
    result.depth_reference_bias_m=bias;result.depth_reference_patches=coherent.size();
  }
  // Cache only observed bright-pixel measurements. No depth hole filling,
  // per-tooth pose adjustment or camera calibration correction is performed.
  std::vector<CrownDepth> crown_depth(teeth.size());
  if(s.depth_verification)for(std::size_t i=0;i<teeth.size();++i){
    const auto &t=teeth[i].camera_from_tooth;const auto inv=t.inverse();
    const auto normal=t.rotation*cv::Vec3d(0,0,1);
    const auto bounds=cv::boundingRect(crown_polygons[i]);
    for(int y=bounds.y;y<bounds.br().y;++y)for(int x=bounds.x;x<bounds.br().x;++x){
      if(!masks[i].at<uchar>(y,x) || grey.at<uchar>(y,x)<white*.75)continue;
      ++crown_depth[i].bright_pixels;
      const double z=depth.at<float>(y,x);if(!std::isfinite(z)||z<=0)continue;
      const auto point=ray({double(x),double(y)},camera)*z;
      crown_depth[i].valid.push_back({{x,y},inv.point(point),normal.dot(point-t.translation)});
    }
  }
  double surface_reference=result.depth_reference_bias_m;
  if(s.depth_verification && camera_from_jaw && teeth.size()>=3){
    // Thin raised crowns can have a different stereo bias from the wide base.
    // A majority of separated, independently measured crowns may establish one
    // shared datum. Its bounded difference from the base must still distinguish
    // the crowns from the CAD arch support, 9 mm below their tops.
    struct Reference {std::size_t tooth;double offset;};
    std::vector<Reference> candidates;
    const double base_difference=std::min(.006,1.5*s.depth_tolerance_m);
    for(std::size_t i=0;i<teeth.size();++i){
      const auto &t=teeth[i].camera_from_tooth;
      if((t.rotation*cv::Vec3d(0,0,1)).dot(camera_from_jaw->rotation*cv::Vec3d(0,0,1))<.999)continue;
      const auto &measured=crown_depth[i];std::vector<double> offsets;
      std::vector<SurfaceSample> coverage;
      for(const auto &sample:measured.valid)
        if(on_crown(sample,s.crown_half_size_m)){
          offsets.push_back(sample.offset);coverage.push_back(sample);
        }
      const bool dense=offsets.size()>=.5*measured.bright_pixels;
      if(!dense){
        // Sparse evidence may establish the SHARED datum only when it spans
        // this crown, is the majority of its measured returns and remains in
        // the existing base-relative height band. The 60%/20 mm multi-crown
        // consensus below still applies independently.
        offsets.clear();std::vector<SurfaceSample> support;
        for(const auto &sample:measured.valid)
          if(on_crown(sample,s.crown_half_size_m) &&
             std::abs(sample.offset-result.depth_reference_bias_m)<=base_difference+1e-6 &&
             std::abs(sample.offset)<=.012+1e-6){
            offsets.push_back(sample.offset);support.push_back(sample);
          }
        if(offsets.size()<.6*measured.valid.size() ||
           !distributed_surface(support,s.crown_half_size_m))continue;
      }
      if(static_cast<int>(offsets.size())<s.minimum_depth_pixels)continue;
      const double offset=median(offsets);std::vector<double> deviations;
      for(double v:offsets)deviations.push_back(std::abs(v-offset));
      // Avoid a 6 mm bootstrap cliff when well-observed crowns share a
      // differential stereo bias (lab: base 8.9 mm, crowns about 2 mm).
      // Only dense, distributed evidence may use the existing 7.5 mm outer
      // height band. Sparse evidence keeps its narrower band; the independent
      // majority/span, MAD, absolute-bias and per-target checks still apply.
      const double reference_limit=dense && distributed_surface(coverage,s.crown_half_size_m)
          ?std::min(.0075,2*s.depth_tolerance_m):base_difference;
      if(median(deviations)>s.depth_tolerance_m*.5+1e-6 ||
         std::abs(offset-result.depth_reference_bias_m)>reference_limit+1e-6 || std::abs(offset)>.012+1e-6)continue;
      candidates.push_back({i,offset});
    }
    std::vector<Reference> best;
    for(const auto &anchor:candidates){
      std::vector<Reference> coherent;
      for(const auto &v:candidates)if(std::abs(v.offset-anchor.offset)<=.75*s.depth_tolerance_m+1e-6)coherent.push_back(v);
      if(coherent.size()>best.size())best=std::move(coherent);
    }
    double span=0.;
    for(const auto &a:best)for(const auto &b:best)
      span=std::max(span,cv::norm(teeth[a.tooth].camera_from_tooth.translation-teeth[b.tooth].camera_from_tooth.translation));
    if(best.size()>=std::max<std::size_t>(3,(3*teeth.size()+4)/5) && span>=.020){
      std::vector<double> offsets;for(const auto &v:best)offsets.push_back(v.offset);
      surface_reference=median(offsets);
      result.crown_depth_reference_bias_m=surface_reference;
      result.crown_depth_reference_teeth=best.size();
    }
  }
  for (std::size_t i = 0; i < teeth.size(); ++i) {
    const auto &tooth = teeth[i];
    const auto &t = tooth.camera_from_tooth;
    const auto inv = t.inverse();
    const cv::Vec3d n = t.rotation * cv::Vec3d(0, 0, 1);
    const auto &mask = masks[i];
    const auto bounds=cv::boundingRect(crown_polygons[i]);
    // Classify RGB first. With an independently validated jaw base, a clean
    // crown does not need stereo returns. Ambiguous shadows still fail rather
    // than silently becoming a clean result, even when their depth is missing.
    cv::Mat dark, ambiguous, labels, stats, centroids;
    const auto gray_region=grey(bounds),mask_region=mask(bounds);
    cv::compare(gray_region, threshold, dark, cv::CMP_LT);
    cv::bitwise_and(dark, mask_region, dark);
    cv::compare(gray_region, white*.60, ambiguous, cv::CMP_LT);
    cv::bitwise_and(ambiguous, mask_region, ambiguous);
    const int count=cv::connectedComponentsWithStats(ambiguous,labels,stats,centroids,8,CV_32S);
    std::vector<int> stains;
    for(int c=1;c<count;++c){
      if(stats.at<int>(c,cv::CC_STAT_AREA)<s.minimum_blob_pixels)continue;
      cv::Mat core;cv::bitwise_and(dark,labels==c,core);
      if(cv::countNonZero(core)<s.minimum_blob_pixels)
        throw std::runtime_error("Shadow/illumination is ambiguous on "+tooth.id+
                                 "; gray region has no reliable black core");
      stains.push_back(c);
    }
    if((camera_from_jaw || !s.depth_verification) && stains.empty()){
      ++result.rgb_only_teeth;
      continue;
    }
    if(!s.depth_verification)++result.rgb_only_teeth;
    double tooth_reference=surface_reference,offset=0.;
    int reference_pixels=0;
    std::vector<double> residuals;
    if(s.depth_verification){
    std::vector<double> valid_offsets;
    std::vector<SurfaceSample> support;
    const auto &measured=crown_depth[i];reference_pixels=measured.bright_pixels;
    // Differential stereo bias need not be identical on every crown. Choose
    // the closer independently established datum using this tooth's median,
    // without fitting a new datum or displacing the CAD target.
    std::vector<double> crown_offsets;
    for(const auto &sample:measured.valid)
      if(on_crown(sample,s.crown_half_size_m))crown_offsets.push_back(sample.offset);
    if(camera_from_jaw && !crown_offsets.empty()){
      const double centre=median(crown_offsets);
      if(std::abs(centre-result.depth_reference_bias_m)<std::abs(centre-tooth_reference))
        tooth_reference=result.depth_reference_bias_m;
    }
    // Ink often has weak/biasing IR depth. Estimate its surface from bright,
    // unmarked crown pixels, rather than requiring depth through the stain.
    for(const auto &sample:measured.valid){
      valid_offsets.push_back(sample.offset-tooth_reference);
      // Independent of the shared crown datum: the CAD arch is 9 mm below
      // the crown. A 7.5 mm base-relative band excludes that lower surface,
      // including a single bad tooth surrounded by otherwise valid crowns.
      const bool height_supported=!camera_from_jaw ||
          std::abs(sample.offset-result.depth_reference_bias_m)<=.0075+1e-6;
      if(height_supported && on_crown(sample,s.crown_half_size_m) &&
         std::abs(sample.offset-tooth_reference)<=s.depth_tolerance_m+depth_boundary_epsilon_m){
        residuals.push_back(sample.offset-tooth_reference);support.push_back(sample);
      }
    }
    // Referenced targets need a small measured sample set, not a percentage of
    // the projected area or a spatial hull. Require at least half of that tooth's
    // actual crown returns to agree, so a few good pixels cannot hide a wrong
    // surface. Legacy inspection without a jaw reference retains its density gate.
    const int required_depth=std::max(s.minimum_depth_pixels,static_cast<int>(std::ceil(
        camera_from_jaw?.5*crown_offsets.size():.15*reference_pixels)));
    if (static_cast<int>(residuals.size()) < required_depth) {
      cv::polylines(result.overlay, std::vector<std::vector<cv::Point>>{crown_polygons[i]},
                    true, cv::Scalar(0, 165, 255), 2);
      if(diagnostic_overlay)*diagnostic_overlay=result.overlay;
      const std::string offset_text = valid_offsets.empty() ? "unavailable" :
          cv::format("%.3f mm", median(valid_offsets) * 1000.);
      const std::string base_offset=valid_offsets.empty() ? "unavailable" :
          cv::format("%.3f mm",(median(valid_offsets)+tooth_reference-result.depth_reference_bias_m)*1000.);
      throw std::runtime_error("Insufficient registered surface depth: " +
                               tooth.id + " (valid " + std::to_string(valid_offsets.size()) +
                               "/" + std::to_string(reference_pixels) + " bright reference pixels" +
                               ", on crown " + std::to_string(residuals.size()) +
                               ", required " + std::to_string(required_depth) +
                               ", median normal offset " + offset_text +
                               (camera_from_jaw?", base-relative offset "+base_offset:"")+
                               cv::format(", tolerance %.1f mm, base datum %.1f mm, crown datum %.1f mm/%d teeth; target-only depth %s)",
                                   s.depth_tolerance_m*1000.,result.depth_reference_bias_m*1000.,
                                   surface_reference*1000.,result.crown_depth_reference_teeth,
                                   camera_from_jaw?"enabled":"disabled"));
    }
    offset = median(residuals);
    std::vector<double> deviation;
    for (double v : residuals)
      deviation.push_back(std::abs(v - offset));
    const double spread=median(deviation);
    // RealSense 16-bit depth is millimetre-quantised; floating-point conversion
    // must not turn an exactly-at-limit MAD into a spurious instability.
    if (spread > s.depth_tolerance_m * .5 + 1e-6)
      throw std::runtime_error("Unstable tooth depth: " + tooth.id +
          cv::format(" (MAD %.3f mm, limit %.1f mm, median offset %.1f mm, %zu bright samples)",
                     spread*1000.,s.depth_tolerance_m*500.,offset*1000.,residuals.size()));
    if(camera_from_jaw)++result.target_depth_teeth;
    // Blue dots are actual accepted bright-pixel depth, not interpolated cloud.
    for(std::size_t j=0;j<support.size();j+=std::max<std::size_t>(1,support.size()/32))
      cv::circle(result.overlay,support[j].pixel,1,cv::Scalar(255,200,40),-1);
    }
    // Hysteresis: grow a gray stain body only when it contains several truly
    // black pixels. A fragmented core must not disappear into a clean result.
    for (int c : stains) {
      const auto component=labels==c;
      const cv::Point2d pixel(bounds.x+centroids.at<double>(c, 0),
                              bounds.y+centroids.at<double>(c, 1));
      const auto direction = ray(pixel, camera);
      const double denominator = n.dot(direction);
      if (std::abs(denominator) < 1e-6)
        throw std::runtime_error("Grazing surface ray");
      // The v12 crown tops are known flat CAD surfaces with verified tooth TF.
      // Referenced depth validates their presence; it must not jitter a brush
      // target above/below that surface. Legacy unreferenced inspection still
      // uses its measured plane.
      const double distance = (n.dot(t.translation) + (camera_from_jaw || !s.depth_verification?0.:offset)) / denominator;
      const cv::Vec3d point = direction * distance;
      auto local = inv.point(point);
      if (distance <= 0 || std::abs(local[0]) > s.crown_half_size_m ||
          std::abs(local[1]) > s.crown_half_size_m)
        throw std::runtime_error(
            "Blemish does not intersect its tooth surface");
      if(s.depth_verification){
      const double z = depth.at<float>(cvRound(pixel.y), cvRound(pixel.x));
      if (std::isfinite(z) && z > 0 &&
          std::abs(n.dot(direction*z-t.translation)-tooth_reference-offset) > s.depth_tolerance_m+depth_boundary_epsilon_m)
        throw std::runtime_error(
            "Blemish depth contradicts the measured tooth plane");
      }
      const double mean = cv::mean(gray_region, component)[0];
      const double confidence =
          std::clamp(.70 + .20 * (white - mean) / white +
                         .09 * std::min(1.0, double(residuals.size()) /
                                                 std::max(1,reference_pixels)),
                     .0, .99);
      result.findings.push_back({tooth.id, pixel, point, n, confidence});
      cv::circle(result.overlay, pixel, 5, cv::Scalar(0, 0, 255), 2);
      cv::drawMarker(result.overlay,pixel,cv::Scalar(0,0,255),cv::MARKER_CROSS,9,1);
      const auto label=tooth.id+cv::format(" %.0f%%",confidence*100);
      const double label_font=std::clamp(bgr.cols/1600.,.35,.65);
      const int label_width=cv::getTextSize(label,cv::FONT_HERSHEY_SIMPLEX,label_font,1,nullptr).width;
      const cv::Point label_at(std::clamp(cvRound(pixel.x)+8,2,std::max(2,bgr.cols-label_width-4)),
                                std::clamp(cvRound(pixel.y)-8,14,bgr.rows-4));
      cv::putText(result.overlay,label,label_at,cv::FONT_HERSHEY_SIMPLEX,label_font,
                  cv::Scalar(20,20,20),3,cv::LINE_AA);
      cv::putText(result.overlay,label,label_at,cv::FONT_HERSHEY_SIMPLEX,label_font,
                  cv::Scalar(90,100,255),1,cv::LINE_AA);
    }
  }
  return result;
}
} // namespace dental_perception
