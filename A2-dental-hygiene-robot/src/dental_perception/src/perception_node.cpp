#include <memory>
#include <string>

#include "dental_interfaces/action/inspect_teeth.hpp"
#include "dental_interfaces/msg/dental_finding_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <cv_bridge/cv_bridge.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>
#include <cmath>
#include <atomic>
#include <thread>
#include <mutex>
#include <vector>
#include <algorithm>
#include <climits>
#include <cstdint>
#include <stdexcept>

class PerceptionNode : public rclcpp::Node {
 public:
  using Inspect = dental_interfaces::action::InspectTeeth;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Inspect>;
  using Finding = dental_interfaces::msg::DentalFinding;

  PerceptionNode() : Node("perception") {
    const auto rgb_topic = declare_parameter<std::string>(
        "rgb_topic", "/camera/color/image_raw");
    const auto depth_topic = declare_parameter<std::string>(
        "depth_topic", "/camera/aligned_depth_to_color/image_raw");
    const auto camera_info_topic = declare_parameter<std::string>(
        "camera_info_topic", "/camera/color/camera_info");

    rgb_depth_tolerance_s_ = declare_parameter<double>("rgb_depth_tolerance_s", 0.05);
    // 3e: how long an inspection waits for a fresh colour/depth pair.
    frame_timeout_s_ = declare_parameter<double>("frame_timeout_s", 2.0);

    // Step 5: colour masks in OpenCV HSV (H 0-179, S and V 0-255). A low hue
    // above the high hue wraps through 0, so red can also be masked.
    // TODO(david): tune on robot. Defaults assume pink disclosing-dye plaque.
    plaque_hsv_low_ = hsv_parameter("plaque_hsv_low", {140, 80, 60});
    plaque_hsv_high_ = hsv_parameter("plaque_hsv_high", {175, 255, 255});
    // TODO(david): enable once a stain colour is chosen that the mask can
    // separate from plaque (handoff: only label what can be told apart).
    stain_enabled_ = declare_parameter<bool>("stain_enabled", false);
    stain_hsv_low_ = hsv_parameter("stain_hsv_low", {10, 80, 30});
    stain_hsv_high_ = hsv_parameter("stain_hsv_high", {30, 255, 180});
    // TODO(david): tune on robot from the camera's inspection height.
    min_blob_area_px_ = declare_parameter<int>("min_blob_area_px", 40);
    full_confidence_area_px_ = declare_parameter<int>("full_confidence_area_px", 400);

    // Step 6: depth range the camera measures reliably, and the window and
    // depth gate used to fit a surface normal. The gate keeps the gum, which
    // sits several mm behind a crown, out of the plane fit.
    // TODO(david): tune on robot; 10 px / 4 mm tested best in simulation.
    min_depth_m_ = declare_parameter<double>("min_depth_m", 0.10);
    max_depth_m_ = declare_parameter<double>("max_depth_m", 1.00);
    normal_window_px_ = declare_parameter<int>("normal_window_px", 10);
    normal_depth_gate_m_ = declare_parameter<double>("normal_depth_gate_m", 0.004);

    // Step 4: tooth landmarks published by dental_workcell. Neighbouring
    // crown centres are about 14 mm apart, hence the 10 mm match radius.
    tooth_frames_ = declare_parameter<std::vector<std::string>>(
        "tooth_frames",
        std::vector<std::string>{"tooth_01", "tooth_02", "tooth_03", "tooth_04", "tooth_05",
                                 "tooth_06", "tooth_07", "tooth_08", "tooth_09", "tooth_10"});
    tooth_match_radius_m_ = declare_parameter<double>("tooth_match_radius_m", 0.010);
    tf_timeout_s_ = declare_parameter<double>("tf_timeout_s", 0.2);

    // Step 4: TF2 listener, same as the Lab 2 listener stub.
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // These are actual sensor input endpoints. They do NOT generate test data.
    // 3e: execute() reads the latest_ pointers from another thread, so every
    // read and write holds data_mutex_.
    rgb_sub_ = create_subscription<sensor_msgs::msg::Image>(
        rgb_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(data_mutex_);
          latest_rgb_ = msg;
        });

    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        depth_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(data_mutex_);
          latest_depth_ = msg;
        });

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        camera_info_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(data_mutex_);
          latest_camera_info_ = msg;
        });

    status_timer_ = create_wall_timer(
        std::chrono::seconds(2),
        [this]() {
          std::lock_guard<std::mutex> lock(data_mutex_);
          RCLCPP_INFO(get_logger(), "rgb: %s, depth: %s, info: %s",
              latest_rgb_ ? "yes" : "no",
              latest_depth_ ? "yes" : "no",
              latest_camera_info_ ? "yes" : "no");
          if (latest_rgb_ && latest_depth_) {
            rclcpp::Time rgb_time(latest_rgb_->header.stamp);
            rclcpp::Time depth_time(latest_depth_->header.stamp);
            double gap = std::abs((rgb_time - depth_time).seconds());
            RCLCPP_INFO(get_logger(), "gap pair: %.3f s (%s)", gap,
                gap <= rgb_depth_tolerance_s_ ? "ok" : "too far");

            std::string why;
            if (pair_is_usable(why)) {
              RCLCPP_INFO(get_logger(), "pair usable");
            } else {
              RCLCPP_WARN(get_logger(), "pair not usable: %s", why.c_str());
            }
          }
        });

    findings_pub_ = create_publisher<dental_interfaces::msg::DentalFindingArray>(
        "/dental/perception/findings", rclcpp::QoS(10));
    // Step 7: colour image with the detected blobs drawn on, for checking the
    // mask live in rqt_image_view or RViz.
    debug_image_pub_ = create_publisher<sensor_msgs::msg::Image>(
        "/dental/perception/debug_image", rclcpp::QoS(1));

    // InspectTeeth action server: validates requests, runs each in its own thread.
    inspect_server_ = rclcpp_action::create_server<Inspect>(
        this, "/dental/perception/inspect",
        [this](const rclcpp_action::GoalUUID &,
               std::shared_ptr<const Inspect::Goal> goal) {
          // Step 4: a region must be one of the known tooth frames.
          if (!goal->region_id.empty() &&
              std::find(tooth_frames_.begin(), tooth_frames_.end(), goal->region_id) ==
                  tooth_frames_.end()) {
            RCLCPP_WARN(get_logger(), "Rejected InspectTeeth: bad region_id '%s'",
                goal->region_id.c_str());
            return rclcpp_action::GoalResponse::REJECT;
          }
          if (busy_.exchange(true)) {
            RCLCPP_WARN(get_logger(), "Rejected InspectTeeth: already inspecting");
            return rclcpp_action::GoalResponse::REJECT;
          }
          RCLCPP_INFO(get_logger(), "Accepted InspectTeeth for '%s'",
              goal->region_id.empty() ? "all teeth" : goal->region_id.c_str());
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        // 3f: accept cancels; execute() checks is_canceling() between stages.
        [](const std::shared_ptr<GoalHandle>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle> goal_handle) {
          std::thread([this, goal_handle]() { execute(goal_handle); }).detach();
        });

    RCLCPP_INFO(get_logger(), "Perception node ready");
  }

 private:
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_;

  sensor_msgs::msg::Image::ConstSharedPtr latest_rgb_;
  sensor_msgs::msg::Image::ConstSharedPtr latest_depth_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr latest_camera_info_;

  rclcpp::TimerBase::SharedPtr status_timer_;
  double rgb_depth_tolerance_s_{0.05};
  std::atomic<bool> busy_{false};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Publisher<dental_interfaces::msg::DentalFindingArray>::SharedPtr findings_pub_;
  rclcpp_action::Server<Inspect>::SharedPtr inspect_server_;

  // 3e
  std::mutex data_mutex_;
  double frame_timeout_s_{2.0};

  // Step 4
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::vector<std::string> tooth_frames_;
  double tooth_match_radius_m_{0.010};
  double tf_timeout_s_{0.2};

  // Step 5
  cv::Scalar plaque_hsv_low_, plaque_hsv_high_;
  bool stain_enabled_{false};
  cv::Scalar stain_hsv_low_, stain_hsv_high_;
  int min_blob_area_px_{40};
  int full_confidence_area_px_{400};

  // Step 6
  double min_depth_m_{0.10};
  double max_depth_m_{1.00};
  int normal_window_px_{10};
  double normal_depth_gate_m_{0.004};

  // Step 7
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_pub_;

  // Reads an [H, S, V] parameter into an OpenCV colour.
  cv::Scalar hsv_parameter(const std::string & name, const std::vector<int64_t> & fallback)
  {
    const auto values = declare_parameter<std::vector<int64_t>>(name, fallback);
    if (values.size() != 3) {
      throw std::invalid_argument(name + " must have three values [H, S, V]");
    }
    return cv::Scalar(static_cast<double>(values[0]), static_cast<double>(values[1]),
                      static_cast<double>(values[2]));
  }

  // helper func usable depth and rgb & camera info. Caller holds data_mutex_.
  bool pair_is_usable(std::string & why)
  {
    if (!latest_rgb_ || !latest_depth_ || !latest_camera_info_) {
      why = "missing colour, depth or camera_info";
      return false;
    }
    if (latest_rgb_->width != latest_depth_->width ||
        latest_rgb_->height != latest_depth_->height) {
      why = "colour and depth sizes differ (is align_depth enabled?)";
      return false;
    }
    // lecture 5 (16UC1 to get to metres), 32FC1 (in metres)
    if (latest_depth_->encoding != "16UC1" &&
        latest_depth_->encoding != "32FC1") {
      why = "unsupported depth encoding: " + latest_depth_->encoding;
      return false;
    }
    if (latest_rgb_->header.frame_id.empty() ||
        latest_rgb_->header.frame_id != latest_depth_->header.frame_id) {
      why = "colour and depth frame_ids differ or are empty";
      return false;
    }
    if (latest_camera_info_->width != latest_rgb_->width ||
        latest_camera_info_->height != latest_rgb_->height ||
        latest_camera_info_->k[0] <= 0.0 ||
        latest_camera_info_->k[4] <= 0.0) {
      why = "camera_info doesn't match the image or has no focal length";
      return false;
    }
    return true;
  }

  // ---- 3d: feedback and failure helpers ----

  void publish_phase(const std::shared_ptr<GoalHandle> & goal_handle, const std::string & phase)
  {
    auto feedback = std::make_shared<Inspect::Feedback>();
    feedback->phase = phase;
    goal_handle->publish_feedback(feedback);
  }

  // Ends a failed inspection without publishing, so no stale findings appear
  // on the topic (handoff criterion 7). Cancelled goals report CANCELED.
  void finish_failed(const std::shared_ptr<GoalHandle> & goal_handle, const std::string & reason)
  {
    auto result = std::make_shared<Inspect::Result>();
    result->success = false;
    result->message = reason;
    if (goal_handle->is_canceling()) {
      RCLCPP_INFO(get_logger(), "InspectTeeth cancelled");
      goal_handle->canceled(result);
    } else {
      RCLCPP_WARN(get_logger(), "InspectTeeth aborted: %s", reason.c_str());
      goal_handle->abort(result);
    }
    busy_.store(false);
  }

  // ---- 3e: wait for a fresh, usable pair ----

  // Waits until the newest colour image was captured after the request, is
  // close in time to the depth image and passes pair_is_usable, then copies
  // the three messages out under the lock. A reinspection therefore never
  // reuses a frame from before the brush moved.
  bool wait_for_fresh_pair(
      const rclcpp::Time & request_time, const std::shared_ptr<GoalHandle> & goal_handle,
      sensor_msgs::msg::Image::ConstSharedPtr & rgb,
      sensor_msgs::msg::Image::ConstSharedPtr & depth,
      sensor_msgs::msg::CameraInfo::ConstSharedPtr & info, std::string & why)
  {
    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(frame_timeout_s_));

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (goal_handle->is_canceling()) {
        why = "inspection cancelled";
        return false;
      }
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (pair_is_usable(why)) {
          rclcpp::Time rgb_time(latest_rgb_->header.stamp);
          rclcpp::Time depth_time(latest_depth_->header.stamp);
          double gap = std::abs((rgb_time - depth_time).seconds());
          if (rgb_time < request_time) {
            why = "no frame newer than the request yet";
          } else if (gap > rgb_depth_tolerance_s_) {
            why = "colour and depth too far apart in time";
          } else {
            rgb = latest_rgb_;
            depth = latest_depth_;
            info = latest_camera_info_;
            return true;
          }
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    why = "no fresh RGB-D pair within " + std::to_string(frame_timeout_s_) + " s (" + why + ")";
    return false;
  }

  // ---- Step 4: tooth labelling with TF2 (Lecture 2, Lab 2) ----

  struct ToothPoint {
    std::string name;
    cv::Point3f position;  // tooth origin in the camera frame
    cv::Vec3f normal;      // tooth +Z (outward crown normal) in the camera frame
  };

  // Where every tooth landmark is in the camera frame at the moment the image
  // was taken. Empty if the camera is not yet connected to the TF tree.
  std::vector<ToothPoint> lookup_teeth(const std_msgs::msg::Header & header)
  {
    std::vector<ToothPoint> teeth;
    for (const auto & tooth : tooth_frames_) {
      try {
        const auto t = tf_buffer_->lookupTransform(
            header.frame_id, tooth, rclcpp::Time(header.stamp),
            rclcpp::Duration::from_seconds(tf_timeout_s_));
        // The tooth's +Z axis is the third column of its rotation matrix.
        const auto & q = t.transform.rotation;
        const cv::Vec3f z_axis(
            static_cast<float>(2.0 * (q.x * q.z + q.w * q.y)),
            static_cast<float>(2.0 * (q.y * q.z - q.w * q.x)),
            static_cast<float>(1.0 - 2.0 * (q.x * q.x + q.y * q.y)));
        teeth.push_back({tooth, cv::Point3f(
            static_cast<float>(t.transform.translation.x),
            static_cast<float>(t.transform.translation.y),
            static_cast<float>(t.transform.translation.z)), z_axis});
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN(get_logger(), "No transform %s -> %s: %s",
            header.frame_id.c_str(), tooth.c_str(), e.what());
        return {};
      }
    }
    return teeth;
  }

  // Closest tooth within tooth_match_radius_m_, or nullptr if none is close enough.
  const ToothPoint * nearest_tooth(const std::vector<ToothPoint> & teeth, const cv::Point3f & point)
  {
    const ToothPoint * best = nullptr;
    double best_distance = tooth_match_radius_m_;
    for (const auto & tooth : teeth) {
      const double distance = cv::norm(tooth.position - point);
      if (distance <= best_distance) {
        best_distance = distance;
        best = &tooth;
      }
    }
    return best;
  }

  // ---- Step 5: detection by colour masking (Lecture 3, Lab 3) ----

  // Outlines of one issue colour, only where the depth is valid.
  std::vector<std::vector<cv::Point>> find_blobs(
      const cv::Mat & hsv, const cv::Mat & depth_valid,
      const cv::Scalar & low, const cv::Scalar & high)
  {
    cv::Mat mask;
    if (low[0] <= high[0]) {
      cv::inRange(hsv, low, high, mask);
    } else {
      cv::Mat upper, lower;
      cv::inRange(hsv, low, cv::Scalar(179, high[1], high[2]), upper);
      cv::inRange(hsv, cv::Scalar(0, low[1], low[2]), high, lower);
      mask = upper | lower;
    }
    mask &= depth_valid;

    // Opening removes speckle so one deposit gives one blob.
    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    std::vector<std::vector<cv::Point>> blobs;
    for (const auto & contour : contours) {
      if (cv::contourArea(contour) >= min_blob_area_px_) {
        blobs.push_back(contour);
      }
    }
    return blobs;
  }

  // ---- Step 6: pixel to 3D (Lecture 5 depth cameras) ----

  bool valid_depth(float z)
  {
    return std::isfinite(z) && z > min_depth_m_ && z < max_depth_m_;
  }

  // Pinhole model: X = (u - cx) Z / fx, Y = (v - cy) Z / fy, with
  // K = [fx 0 cx; 0 fy cy; 0 0 1] from camera_info.
  cv::Point3f deproject(const sensor_msgs::msg::CameraInfo & info, double u, double v, double z)
  {
    return cv::Point3f(
        static_cast<float>((u - info.k[2]) * z / info.k[0]),
        static_cast<float>((v - info.k[5]) * z / info.k[4]),
        static_cast<float>(z));
  }

  // Fills a finding's position (blob centre at the blob's median depth),
  // outward normal (plane fitted to nearby depth) and confidence.
  bool localise(
      const std::vector<cv::Point> & contour, const cv::Mat & depth_m,
      const sensor_msgs::msg::CameraInfo & info, Finding & finding)
  {
    const cv::Moments m = cv::moments(contour);
    if (m.m00 <= 0.0) {
      return false;
    }
    const double u = m.m10 / m.m00;
    const double v = m.m01 / m.m00;

    // Median depth inside the blob ignores holes and edge pixels.
    const cv::Rect box = cv::boundingRect(contour);
    cv::Mat blob_mask = cv::Mat::zeros(box.size(), CV_8U);
    cv::drawContours(blob_mask, std::vector<std::vector<cv::Point>>{contour}, 0,
        cv::Scalar(255), cv::FILLED, cv::LINE_8, cv::noArray(), INT_MAX, -box.tl());
    std::vector<float> depths;
    for (int row = 0; row < box.height; ++row) {
      for (int col = 0; col < box.width; ++col) {
        const float z = depth_m.at<float>(box.y + row, box.x + col);
        if (blob_mask.at<uint8_t>(row, col) && valid_depth(z)) {
          depths.push_back(z);
        }
      }
    }
    if (depths.empty()) {
      return false;
    }
    std::nth_element(depths.begin(), depths.begin() + depths.size() / 2, depths.end());
    const double z_centre = depths[depths.size() / 2];
    const cv::Point3f point = deproject(info, u, v, z_centre);

    // Normal: the smallest principal component of the surface points around
    // the centre. Points further than normal_depth_gate_m_ from the centre
    // depth are another surface (gum, an edge, the next tooth) and are skipped.
    std::vector<cv::Point3f> neighbours;
    const int r = normal_window_px_;
    for (int row = static_cast<int>(v) - r; row <= static_cast<int>(v) + r; ++row) {
      for (int col = static_cast<int>(u) - r; col <= static_cast<int>(u) + r; ++col) {
        if (row < 0 || col < 0 || row >= depth_m.rows || col >= depth_m.cols) {
          continue;
        }
        const float z = depth_m.at<float>(row, col);
        if (valid_depth(z) && std::abs(z - z_centre) < normal_depth_gate_m_) {
          neighbours.push_back(deproject(info, col, row, z));
        }
      }
    }

    // Too little surface to fit a plane: assume it faces the camera.
    cv::Vec3f normal(-point.x, -point.y, -point.z);
    bool normal_measured = false;
    if (neighbours.size() >= 6) {
      cv::PCA pca(cv::Mat(neighbours).reshape(1), cv::Mat(), cv::PCA::DATA_AS_ROW);
      normal = cv::Vec3f(pca.eigenvectors.at<float>(2, 0),
                         pca.eigenvectors.at<float>(2, 1),
                         pca.eigenvectors.at<float>(2, 2));
      normal_measured = true;
    }
    normal = cv::normalize(normal);
    // Outward = pointing back towards the camera (the camera is at the origin).
    if (normal.dot(cv::Vec3f(point.x, point.y, point.z)) > 0.0f) {
      normal = -normal;
    }

    finding.position.x = point.x;
    finding.position.y = point.y;
    finding.position.z = point.z;
    finding.surface_normal.x = normal[0];
    finding.surface_normal.y = normal[1];
    finding.surface_normal.z = normal[2];
    // TODO(david): replace with a calibrated score once the labelled photo set
    // exists; for now bigger blobs with a measured normal score higher.
    const double area_score = std::min(
        1.0, cv::contourArea(contour) / static_cast<double>(full_confidence_area_px_));
    finding.confidence = static_cast<float>(area_score * (normal_measured ? 1.0 : 0.5));
    return true;
  }

  // ---- execute: steps 3 to 7 in order ----

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    const std::string region_id = goal_handle->get_goal()->region_id;
    publish_phase(goal_handle, "STARTING");

    try {
      // 3e: a synchronised pair captured after this request.
      publish_phase(goal_handle, "WAITING_FOR_FRAMES");
      sensor_msgs::msg::Image::ConstSharedPtr rgb, depth;
      sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
      std::string why;
      if (!wait_for_fresh_pair(now(), goal_handle, rgb, depth, info, why)) {
        finish_failed(goal_handle, why);
        return;
      }
      publish_phase(goal_handle, "FRAMES_RECEIVED");

      // Step 5: convert with cv_bridge, then mask each issue colour.
      publish_phase(goal_handle, "DETECTING");
      const cv::Mat bgr = cv_bridge::toCvShare(rgb, "bgr8")->image;
      const cv::Mat raw_depth = cv_bridge::toCvShare(depth)->image;
      cv::Mat depth_m;
      if (depth->encoding == "16UC1") {
        raw_depth.convertTo(depth_m, CV_32F, 0.001);  // millimetres to metres
      } else {
        depth_m = raw_depth;
      }
      const cv::Mat depth_valid = (depth_m > min_depth_m_) & (depth_m < max_depth_m_);
      cv::Mat hsv;
      cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

      std::vector<std::vector<cv::Point>> blobs;
      std::vector<uint8_t> issue_types;
      for (const auto & blob : find_blobs(hsv, depth_valid, plaque_hsv_low_, plaque_hsv_high_)) {
        blobs.push_back(blob);
        issue_types.push_back(Finding::ISSUE_PLAQUE);
      }
      if (stain_enabled_) {
        for (const auto & blob : find_blobs(hsv, depth_valid, stain_hsv_low_, stain_hsv_high_)) {
          blobs.push_back(blob);
          issue_types.push_back(Finding::ISSUE_STAIN);
        }
      }
      if (goal_handle->is_canceling()) {
        finish_failed(goal_handle, "inspection cancelled");
        return;
      }

      // Step 4: where the teeth are in this image's camera frame.
      publish_phase(goal_handle, "LOCALISING");
      const auto teeth = lookup_teeth(rgb->header);
      if (!region_id.empty() && teeth.empty()) {
        finish_failed(goal_handle, "tooth frames not found in '" + rgb->header.frame_id +
            "', so region '" + region_id + "' cannot be checked");
        return;
      }

      // Steps 6 and 7: measure each blob and build the findings message.
      dental_interfaces::msg::DentalFindingArray findings;
      findings.header = rgb->header;  // acquisition time, camera optical frame
      cv::Mat overlay = bgr.clone();
      for (size_t i = 0; i < blobs.size(); ++i) {
        Finding finding;
        if (!localise(blobs[i], depth_m, *info, finding)) {
          continue;
        }
        finding.issue_type = issue_types[i];
        const ToothPoint * tooth = nearest_tooth(teeth, cv::Point3f(
            static_cast<float>(finding.position.x),
            static_cast<float>(finding.position.y),
            static_cast<float>(finding.position.z)));
        if (tooth) {
          finding.tooth_id = tooth->name;
          // A 6 mm crown is about 9 px wide at 0.4 m, so the fitted normal
          // can be 15-30 deg out. On a known tooth, the CAD crown normal from
          // the tooth frame is used instead.
          // TODO(david): if plaque is painted on side faces, keep the fitted
          // normal there, because the tooth frame only describes the crown.
          finding.surface_normal.x = tooth->normal[0];
          finding.surface_normal.y = tooth->normal[1];
          finding.surface_normal.z = tooth->normal[2];
        }
        if (!region_id.empty() && finding.tooth_id != region_id) {
          continue;
        }
        finding.id = static_cast<uint32_t>(findings.findings.size());
        findings.findings.push_back(finding);

        const cv::Scalar colour = finding.issue_type == Finding::ISSUE_PLAQUE ?
            cv::Scalar(0, 255, 0) : cv::Scalar(0, 165, 255);
        cv::drawContours(overlay, blobs, static_cast<int>(i), colour, 2);
        cv::putText(overlay, std::to_string(finding.id) + " " + finding.tooth_id,
            cv::boundingRect(blobs[i]).tl(), cv::FONT_HERSHEY_SIMPLEX, 0.5, colour, 1);
      }
      if (goal_handle->is_canceling()) {
        finish_failed(goal_handle, "inspection cancelled");
        return;
      }

      // Step 7: publish only now the inspection is complete. The topic and the
      // action result carry the same findings.
      publish_phase(goal_handle, "PUBLISHING");
      findings_pub_->publish(findings);
      debug_image_pub_->publish(*cv_bridge::CvImage(rgb->header, "bgr8", overlay).toImageMsg());

      auto result = std::make_shared<Inspect::Result>();
      result->success = true;
      result->findings = findings;
      result->message = "found " + std::to_string(findings.findings.size()) + " issue(s)" +
          (teeth.empty() ? " (tooth frames unavailable, tooth_id left empty)" : "");
      RCLCPP_INFO(get_logger(), "InspectTeeth succeeded: %s", result->message.c_str());
      goal_handle->succeed(result);
      busy_.store(false);

    } catch (const std::exception & e) {
      // cv_bridge or OpenCV errors end the goal instead of killing the node.
      finish_failed(goal_handle, std::string("inspection error: ") + e.what());
    }
  }
};


int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PerceptionNode>());
  rclcpp::shutdown();
  return 0;
}
