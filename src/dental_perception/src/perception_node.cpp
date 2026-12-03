#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <memory>
#include <map>
#include <mutex>
#include <thread>

#include "dental_interfaces/action/inspect_teeth.hpp"
#include "dental_interfaces/msg/dental_finding_array.hpp"
#include "dental_interfaces/msg/jaw_tracking.hpp"
#include "dental_perception/vision.hpp"
#include "dental_perception/rgbd_selection.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/bool.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using namespace std::chrono_literals;
namespace dp = dental_perception;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;

class PerceptionNode : public rclcpp::Node {
public:
  using Inspect = dental_interfaces::action::InspectTeeth;
  using Handle = rclcpp_action::ServerGoalHandle<Inspect>;
  PerceptionNode()
      : Node("perception",
             rclcpp::NodeOptions()
                 .automatically_declare_parameters_from_overrides(true)) {
    // Avoid CPU oversubscription alongside MoveIt and the camera driver.
    cv::setNumThreads(1);
    mode_ = setting<std::string>("robot_mode", "fake");
    base_ = setting<std::string>("robot_base_frame", "base_link");
    tooth_ids_ = setting<std::vector<std::string>>(
        "tooth_ids",
        {"tooth_01", "tooth_02", "tooth_03", "tooth_04", "tooth_05", "tooth_06",
         "tooth_07", "tooth_08", "tooth_09", "tooth_10"});
    const auto method = setting<std::string>("jaw_localization", "colour_edges");
    if (method != "colour_edges" && method != "aruco") throw std::runtime_error("Unknown jaw_localization: "+method);
    tape_ = method == "colour_edges";
    layout_verified_ = setting<bool>(tape_ ? "jaw_tape_layout_verified" : "marker_layout_verified", false);
    auto hsv = [this](const std::string &key, cv::Scalar fallback) {
      const auto v = setting<std::vector<int64_t>>(key, {int(fallback[0]),int(fallback[1]),int(fallback[2])});
      if (v.size()!=3 || v[0]<0 || v[0]>179 || v[1]<0 || v[1]>255 || v[2]<0 || v[2]>255)
        throw std::runtime_error("Invalid OpenCV HSV bounds: "+key);
      return cv::Scalar(v[0],v[1],v[2]);
    };
    if (tape_) {
      colours_.green_low = hsv("green_hsv_lower",colours_.green_low);
      colours_.green_high = hsv("green_hsv_upper",colours_.green_high);
      colours_.orange_low = hsv("orange_hsv_lower",colours_.orange_low);
      colours_.orange_high = hsv("orange_hsv_upper",colours_.orange_high);
      for (int i=1;i<3;++i) if (colours_.green_low[i]>colours_.green_high[i] || colours_.orange_low[i]>colours_.orange_high[i])
        throw std::runtime_error("Inverted jaw tape saturation/value bounds");
    }
    allow_assumed_layout_ = setting<bool>("allow_assumed_marker_layout", false);
    if (mode_ == "real" && !layout_verified_ && allow_assumed_layout_)
      RCLCPP_WARN(get_logger(), "Using configured marker geometry assumptions for live perception testing");
    max_reprojection_ = setting<double>("maximum_reprojection_px", 3.0);
    reprojection_reference_focal_ = setting<double>("reprojection_reference_focal_px",607.65);
    if(!std::isfinite(max_reprojection_) || max_reprojection_<=0) throw std::runtime_error("Invalid reprojection threshold");
    if(!std::isfinite(reprojection_reference_focal_) || reprojection_reference_focal_<=1)
      throw std::runtime_error("reprojection_reference_focal_px must be finite and greater than 1");
    if (!setting<bool>("constrain_jaw_to_table", true))
      throw std::runtime_error("Wrist jaw localisation requires the configured table constraint");
    jaw_depth_tolerance_ = setting<double>("jaw_depth_tolerance_m", .01);
    table_height_ = setting<double>("jaw_table_height_m", 0.);
    if (!std::isfinite(table_height_) ||
        !std::isfinite(jaw_depth_tolerance_) || jaw_depth_tolerance_<=0 || jaw_depth_tolerance_>.02)
      throw std::runtime_error("Invalid jaw support height or depth tolerance");
    if (!tape_) configure_aruco_layout();
    settings_.crown_margin_m = setting<double>("crown_margin_m", .0004);
    settings_.depth_tolerance_m = setting<double>("depth_tolerance_m", .004);
    settings_.black_threshold = setting<double>("black_threshold", 70.);
    use_depth_reference_=setting<bool>("use_jaw_base_depth_reference",true);
    setting<bool>("depth_verification",true);
    jaw_frame_=setting<std::string>("jaw_frame","dental_model");
    const auto cloud_stride=setting<int64_t>("depth_cloud_stride",1);
    if(cloud_stride<1 || cloud_stride>16)throw std::runtime_error("depth_cloud_stride must be 1-16");
    if ((mode_ != "fake" && mode_ != "real") ||
        !std::isfinite(settings_.depth_tolerance_m) || settings_.depth_tolerance_m <= 0 ||
        settings_.depth_tolerance_m > .01 ||
        !std::isfinite(settings_.crown_margin_m) || settings_.crown_margin_m <= 0 ||
        settings_.crown_margin_m >= .003 ||
        !std::isfinite(settings_.black_threshold) || settings_.black_threshold < 10 ||
        settings_.black_threshold > 100)
      throw std::runtime_error("Invalid perception thresholds/mode");
    buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, true);
    auto qos = rclcpp::SensorDataQoS();
    if(setting<bool>("reliable_images",false))qos.reliable().keep_last(1);
    camera_callbacks_=create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions image_options;image_options.callback_group=camera_callbacks_;
    rgb_sub_ = create_subscription<Image>(
        setting<std::string>("rgb_topic", "/camera/camera/color/image_raw"),
        qos, [this](Image::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(mutex_);
          rgb_.push_back(m);
          if (rgb_.size() > 12)
            rgb_.pop_front();
          cv_.notify_all();
        },image_options);
    depth_sub_ = create_subscription<Image>(
        setting<std::string>("depth_topic",
                             "/camera/camera/aligned_depth_to_color/image_raw"),
        qos, [this](Image::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(mutex_);
          depth_.push_back(m);
          if (depth_.size() > 12)
            depth_.pop_front();
          cv_.notify_all();
        },image_options);
    info_sub_ = create_subscription<Info>(
        setting<std::string>("camera_info_topic",
                             "/camera/camera/color/camera_info"),
        qos, [this](Info::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(mutex_);
          info_ = m;
          cv_.notify_all();
        },image_options);
    depth_cloud_pub_=create_publisher<sensor_msgs::msg::PointCloud2>(
        "/dental/perception/depth_cloud",rclcpp::SensorDataQoS().keep_last(1));
    findings_pub_ =
        create_publisher<dental_interfaces::msg::DentalFindingArray>(
            "/dental/perception/findings", 10);
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "/dental/perception/blemishes", rclcpp::QoS(1).transient_local());
    overlay_pub_ = create_publisher<Image>("/dental/perception/overlay",
                                           rclcpp::QoS(1).reliable());
    localisation_overlay_pub_ = create_publisher<Image>("/dental/perception/localisation_overlay",
                                                    rclcpp::QoS(1).reliable());
    jaw_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/dental/perception/jaw_pose", 10);
    tracking_pub_ = create_publisher<dental_interfaces::msg::JawTracking>("/dental/perception/jaw_tracking", 10);
    accepted_jaw_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/dental/workcell/jaw_pose", rclcpp::QoS(1).transient_local(),
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(mutex_); accepted_jaw_ = *message;
        });
    locked_sub_=create_subscription<std_msgs::msg::Bool>(
        "/dental/workcell/jaw_locked",rclcpp::QoS(1).transient_local(),
        [this](std_msgs::msg::Bool::ConstSharedPtr message){jaw_locked_=message->data;});
    stable_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/dental/workcell/jaw_stable", rclcpp::QoS(1).transient_local(),
        [this](std_msgs::msg::Bool::ConstSharedPtr message) {
          std::lock_guard<std::mutex> result_lock(findings_mutex_);
          if (!scene_stable_.exchange(message->data) || message->data) return;
          ++scene_epoch_;
          clear_markers();
          Image::ConstSharedPtr latest;
          { std::lock_guard<std::mutex> lock(mutex_); if (!rgb_.empty()) latest = rgb_.back(); }
          if (latest && fresh(latest->header)) {
            try {
              auto raw = cv_bridge::toCvShare(latest, "bgr8")->image.clone();
              dp::draw_hud(raw,"INSPECTION INVALIDATED","Jaw localisation changed; previous findings cleared.",
                           cv::Scalar(70,110,255));
              overlay_pub_->publish(*cv_bridge::CvImage(latest->header, "bgr8", raw).toImageMsg());
            } catch (const std::exception &e) {
              RCLCPP_DEBUG(get_logger(), "Cannot refresh invalid inspection overlay: %s", e.what());
            }
          }
        });
    localisation_timer_ =
        create_wall_timer(500ms, [this]() { localise_jaw(); });
    inspect_server_ = rclcpp_action::create_server<Inspect>(
        this, "/dental/perception/inspect",
        [this](const rclcpp_action::GoalUUID &,
               std::shared_ptr<const Inspect::Goal> goal) {
          if (!goal->region_id.empty() &&
              std::find(tooth_ids_.begin(), tooth_ids_.end(),
                        goal->region_id) == tooth_ids_.end())
            return rclcpp_action::GoalResponse::REJECT;
          if (busy_.exchange(true))
            return rclcpp_action::GoalResponse::REJECT;
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<Handle>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<Handle> handle) {
          auto self =
              std::static_pointer_cast<PerceptionNode>(shared_from_this());
          std::thread([self, handle]() { self->inspect(handle); }).detach();
        });
    RCLCPP_INFO(get_logger(), "Wrist RGB-D ready; jaw localisation: %s", method.c_str());
  }

private:
  void configure_aruco_layout() {
    jaw_yaw_offset_ = setting<double>("jaw_yaw_offset_rad", CV_PI);
    minimum_markers_ = setting<int64_t>("minimum_markers", 3);
    marker_size_ = setting<double>("marker_size_m", .056);
    auto ids = setting<std::vector<int64_t>>("marker_ids", {0, 1, 2, 3});
    auto positions = setting<std::vector<double>>(
        "marker_positions_m", {.0465, .06835, .003, .0465, -.06835, .003, -.0465,
                               .06835, .003, -.0465, -.06835, .003});
    auto yaws =
        setting<std::vector<double>>("marker_yaws_rad",
          {CV_PI, CV_PI, CV_PI, CV_PI});
    if (ids.size() != 4 || positions.size() != 12 || yaws.size() != 4 ||
        !std::isfinite(jaw_yaw_offset_) || !std::isfinite(marker_size_) || marker_size_ <= 0 || minimum_markers_ < 3 || minimum_markers_ > 4)
      throw std::runtime_error("Invalid jaw marker layout");
    for (std::size_t i = 0; i < ids.size(); ++i) {
      const double a = yaws[i];
      dp::Transform pose;
      pose.rotation = {
          std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a), 0, 0, 0, 1};
      pose.translation = {positions[3 * i], positions[3 * i + 1],
                          positions[3 * i + 2]};
      if (!cv::checkRange(cv::Mat(pose.translation)) || !std::isfinite(a))
        throw std::runtime_error("Non-finite marker layout");
      for (const auto &old : layout_)
        if (old.id == ids[i])
          throw std::runtime_error("Duplicate configured marker ID");
      layout_.push_back({static_cast<int>(ids[i]), pose});
    }
  }

  template <typename T> T setting(const std::string &name, T value) {
    if (!has_parameter(name))
      declare_parameter<T>(name, value);
    return get_parameter(name).get_value<T>();
  }
  static int64_t stamp(const std_msgs::msg::Header &h) {
    return rclcpp::Time(h.stamp).nanoseconds();
  }
  bool fresh(const std_msgs::msg::Header &h) const {
    const double age = (now().nanoseconds() - stamp(h)) / 1e9;
    return age >= -.1 && age < .7 && stamp(h) > 0;
  }
  dp::Camera camera(Info::ConstSharedPtr info, int width, int height) {
    dp::Camera c;
    c.width = width;
    c.height = height;
    if (info && info->width == static_cast<unsigned>(width) &&
        info->height == static_cast<unsigned>(height) && info->k[0] > 1 &&
        info->k[4] > 1) {
      if (!info->distortion_model.empty() &&
          info->distortion_model != "plumb_bob" &&
          info->distortion_model != "rational_polynomial")
        throw std::runtime_error("Unsupported distortion model");
      std::copy(info->k.begin(), info->k.end(), c.k.val);
      c.distortion = info->d.empty() ? cv::Mat::zeros(5, 1, CV_64F)
                                     : cv::Mat(info->d).clone();
    } else
      throw std::runtime_error("Missing/mismatched calibrated CameraInfo");
    c.validate();
    return c;
  }
  dp::Transform transform(const std::string &to, const std::string &from,
                          const builtin_interfaces::msg::Time &time,double timeout_s=.25) {
    auto m = buffer_->lookupTransform(to, from, rclcpp::Time(time),
                                      rclcpp::Duration::from_seconds(timeout_s));
    tf2::Transform t;
    tf2::fromMsg(m.transform, t);
    dp::Transform out;
    for (int r = 0; r < 3; ++r) {
      out.translation[r] = t.getOrigin()[r];
      for (int c = 0; c < 3; ++c)
        out.rotation(r, c) = t.getBasis()[r][c];
    }
    return out;
  }
  struct RgbdFrame {
    Image::ConstSharedPtr rgb, depth;
    Info::ConstSharedPtr info;
    dp::Transform base_from_rgb,base_from_depth;
    std::vector<dp::Transform> base_from_scene;
  };
  RgbdFrame latest_rgbd(bool require_tf=false,int64_t rgb_after=0,int64_t depth_after=0,
                       const std::vector<std::string> &scene_frames={},std::string *waiting=nullptr,
                       bool require_depth=true) {
    std::deque<Image::ConstSharedPtr> colours,depths;
    Info::ConstSharedPtr info;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      colours=rgb_;depths=depth_;info=info_;
    }
    std::vector<dp::Exposure> rgb_exposures,depth_exposures;
    for(const auto &image:colours)rgb_exposures.push_back({stamp(image->header),image->header.frame_id,image->width,image->height});
    for(const auto &image:depths)depth_exposures.push_back({stamp(image->header),image->header.frame_id,image->width,image->height});
    std::optional<dp::Exposure> camera_info;
    if(info)camera_info=dp::Exposure{stamp(info->header),info->header.frame_id,info->width,info->height};
    struct Poses {dp::Transform camera;std::vector<dp::Transform> scene;};
    std::map<int64_t,Poses> poses;
    std::string tf_error,reason;
    std::function<bool(const dp::Exposure&)> ready;
    if(require_tf)ready=[&](const dp::Exposure &exposure){
      if(poses.count(exposure.stamp_ns))return true;
      try{
        const auto time=static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(exposure.stamp_ns));
        Poses captured;captured.camera=transform(base_,exposure.frame,time,0.);
        for(const auto &frame:scene_frames)captured.scene.push_back(transform(base_,frame,time,0.));
        poses.emplace(exposure.stamp_ns,std::move(captured));return true;
      }catch(const tf2::TransformException &e){tf_error=e.what();return false;}
    };
    const auto choice=dp::select_rgbd(rgb_exposures,depth_exposures,camera_info,
        now().nanoseconds(),rgb_after,depth_after,ready,reason,require_depth);
    if(!choice){
      if(waiting)*waiting=reason+(tf_error.empty()?"":": "+tf_error);
      return {};
    }
    RgbdFrame result{colours[choice->rgb],choice->depth?depths[*choice->depth]:nullptr,info};
    if(require_tf){
      const auto &colour=poses.at(stamp(result.rgb->header));
      result.base_from_rgb=colour.camera;result.base_from_scene=colour.scene;
      result.base_from_depth=result.depth?poses.at(stamp(result.depth->header)).camera:result.base_from_rgb;
    }
    return result;
  }
  static cv::Mat metric_depth(Image::ConstSharedPtr image) {
    cv::Mat result;
    if (image->encoding=="16UC1")
      cv_bridge::toCvShare(image)->image.convertTo(result,CV_32F,.001);
    else if (image->encoding=="32FC1")
      result=cv_bridge::toCvShare(image)->image;
    else
      throw std::runtime_error("Depth encoding must be 16UC1 millimetres or 32FC1 metres");
    return result;
  }
  void publish_depth_cloud() {
    // Only generate the sparse view while RViz/another diagnostic subscribes.
    // No RGB texture matching or change to the camera's depth pipeline is needed.
    if(depth_cloud_pub_->get_subscription_count()==0)return;
    const auto frame=latest_rgbd();const auto depth=frame.depth;const auto info=frame.info;
    if(!frame.rgb || !depth || !info || stamp(depth->header)==last_cloud_image_)return;
    try{
      if(depth->header.frame_id!=info->header.frame_id || frame.rgb->header.frame_id!=depth->header.frame_id ||
         frame.rgb->width!=depth->width || frame.rgb->height!=depth->height)
        throw std::runtime_error("Diagnostic cloud needs colour-aligned depth/CameraInfo");
      const auto stride=get_parameter("depth_cloud_stride").as_int();
      if(stride<1 || stride>16)throw std::runtime_error("depth_cloud_stride must be 1-16");
      std::vector<cv::Point> pixels;
      const auto points=dp::depth_cloud_points(metric_depth(depth),camera(info,depth->width,depth->height),stride,&pixels);
      const auto colours=cv_bridge::toCvShare(frame.rgb,"bgr8")->image;
      sensor_msgs::msg::PointCloud2 cloud;cloud.header=depth->header;
      sensor_msgs::PointCloud2Modifier modifier(cloud);
      using Field=sensor_msgs::msg::PointField;
      modifier.setPointCloud2Fields(4,"x",1,Field::FLOAT32,"y",1,Field::FLOAT32,
          "z",1,Field::FLOAT32,"rgb",1,Field::FLOAT32);modifier.resize(points.size());
      if(!points.empty()){
        sensor_msgs::PointCloud2Iterator<float> x(cloud,"x"),y(cloud,"y"),z(cloud,"z");
        sensor_msgs::PointCloud2Iterator<uint8_t> r(cloud,"r"),g(cloud,"g"),b(cloud,"b");
        for(std::size_t i=0;i<points.size();++i){
          const auto &p=points[i];const auto c=colours.at<cv::Vec3b>(pixels[i]);
          *x=p.x;*y=p.y;*z=p.z;*r=c[2];*g=c[1];*b=c[0];++x;++y;++z;++r;++g;++b;
        }
      }
      cloud.is_dense=true;depth_cloud_pub_->publish(cloud);last_cloud_image_=stamp(depth->header);
    }catch(const std::exception &e){RCLCPP_DEBUG(get_logger(),"Diagnostic depth cloud: %s",e.what());}
  }
  void localise_jaw() {
    publish_depth_cloud();
    const bool verify_depth=get_parameter("depth_verification").as_bool();
    const auto frame=latest_rgbd(true,0,0,{},nullptr,verify_depth);
    Image::ConstSharedPtr image=frame.rgb;
    geometry_msgs::msg::PoseStamped accepted;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      accepted=accepted_jaw_;
      if (!image && !rgb_.empty()) image=rgb_.back();
    }
    if(jaw_locked_){
      // A cycle uses the accepted jaw pose. Landmark visibility is irrelevant until localisation resumes.
      if(image){
        try{
          auto held=cv_bridge::toCvShare(image,"bgr8")->image.clone();
          const double age=(now().nanoseconds()-stamp(image->header))/1e9;
          dp::draw_hud(held,fresh(image->header)?"JAW POSE HELD | CYCLE":"CAMERA STALE | POSE HELD",
              cv::format("Localisation paused | frame age %.2f s\nFresh %s is required for each inspection.",age,verify_depth?"RGB-D":"RGB/TF"),
              fresh(image->header)?cv::Scalar(245,190,80):cv::Scalar(30,185,255));
          localisation_overlay_pub_->publish(*cv_bridge::CvImage(image->header,"bgr8",held).toImageMsg());
        }catch(const std::exception &e){RCLCPP_DEBUG(get_logger(),"Cycle overlay: %s",e.what());}
      }
      return;
    }
    if (frame.rgb && stamp(frame.rgb->header)==last_localisation_image_) return;
    cv::Mat overlay;
    dental_interfaces::msg::JawTracking status;
    status.header.frame_id=base_;
    status.header.stamp=image ? image->header.stamp : static_cast<builtin_interfaces::msg::Time>(now());
    status.state=status.INVALID;status.edge_localisation=tape_;
    try {
      if (!image) throw std::runtime_error("Waiting for wrist RGB images");
      overlay=cv_bridge::toCvShare(image,"bgr8")->image.clone();
      if (!frame.rgb || (verify_depth && !frame.depth) || !frame.info) {
        if(!verify_depth)throw std::runtime_error("Waiting for fresh RGB/CameraInfo and RGB exposure-time robot TF (depth verification OFF)");
        std::lock_guard<std::mutex> lock(mutex_);
        const double rgb_age=rgb_.empty() ? -1. : (now().nanoseconds()-stamp(rgb_.back()->header))/1e9;
        const double depth_age=depth_.empty() ? -1. : (now().nanoseconds()-stamp(depth_.back()->header))/1e9;
        const double skew=rgb_.empty() || depth_.empty() ? -1. :
            std::abs(stamp(rgb_.back()->header)-stamp(depth_.back()->header))/1e9;
        throw std::runtime_error(cv::format("No fresh synchronised wrist RGB-D/CameraInfo/exposure-time TF: RGB age %.3f s, depth age %.3f s, skew %.3f s, info %s",
            rgb_age,depth_age,skew,info_ ? "present" : "missing"));
      }
      last_localisation_image_=stamp(image->header);
      if (image->header.frame_id.empty() || (frame.depth && frame.depth->header.frame_id!=image->header.frame_id) ||
          frame.info->header.frame_id!=image->header.frame_id ||
          (frame.depth && (frame.depth->width!=image->width || frame.depth->height!=image->height)))
        throw std::runtime_error("Localisation requires depth registered to the colour optical frame");
      const auto model=camera(frame.info,image->width,image->height);
      // The configured pixel tolerance refers to the original D435 intrinsics.
      // Preserve that angular error bound when stream resolution/FOV changes.
      const double reprojection_limit=max_reprojection_*
          std::min(model.k(0,0),model.k(1,1))/reprojection_reference_focal_;
      const auto base_from_camera=frame.base_from_rgb;
      const auto depth=frame.depth?metric_depth(frame.depth):cv::Mat();
      dp::JawEstimate estimate;
      try {
        if (tape_) estimate=dp::localise_jaw_edges(cv_bridge::toCvShare(image,"bgr8")->image,depth,
            model,base_from_camera,table_height_,colours_,overlay,verify_depth);
        else estimate=dp::localise(cv_bridge::toCvShare(image,"bgr8")->image,model,layout_,
          marker_size_,minimum_markers_,reprojection_limit,&overlay,jaw_yaw_offset_,
          &base_from_camera,table_height_,verify_depth?&depth:nullptr,jaw_depth_tolerance_);
      } catch (const dp::MarkersNotVisible &e) {
        // Partial visibility is not permission to ignore a visible jaw displacement.
        if (!tape_ && e.visible>0 && accepted.header.frame_id==base_) {
          const auto partial=dp::localise(cv_bridge::toCvShare(image,"bgr8")->image,model,layout_,
              marker_size_,1,reprojection_limit,&overlay,jaw_yaw_offset_,
              &base_from_camera,table_height_,verify_depth?&depth:nullptr,jaw_depth_tolerance_);
          const auto measured=base_from_camera*partial.camera_from_jaw;
          tf2::Transform previous;tf2::fromMsg(accepted.pose,previous);
          tf2::Matrix3x3 rotation(measured.rotation(0,0),measured.rotation(0,1),measured.rotation(0,2),
              measured.rotation(1,0),measured.rotation(1,1),measured.rotation(1,2),
              measured.rotation(2,0),measured.rotation(2,1),measured.rotation(2,2));
          tf2::Quaternion q;rotation.getRotation(q);
          if (accepted.header.frame_id==base_ &&
              ((tf2::Vector3(measured.translation[0],measured.translation[1],measured.translation[2])-
                  previous.getOrigin()).length()>.003 ||
               q.angleShortestPath(previous.getRotation())>.02))
            throw std::runtime_error("Visible markers moved relative to the frozen jaw scene");
        }
        status.state=status.OCCLUDED;status.marker_count=e.visible;status.detail=e.what();
        tracking_pub_->publish(status);
        dp::draw_hud(overlay,tape_ ? "JAW EDGES | ACQUIRING" : "ARUCO | ACQUIRING",
            tape_ ? e.what() : std::to_string(e.visible)+"/4 markers visible | 4 required to start cycle.\nKeep jaw and camera still.",
            cv::Scalar(30,185,255));
        localisation_overlay_pub_->publish(*cv_bridge::CvImage(image->header,"bgr8",overlay).toImageMsg());
        return;
      }
      const auto pose=base_from_camera*estimate.camera_from_jaw;
      geometry_msgs::msg::PoseWithCovarianceStamped message;
      message.header=image->header;message.header.frame_id=base_;
      auto &p=message.pose.pose;
      p.position.x=pose.translation[0];p.position.y=pose.translation[1];p.position.z=pose.translation[2];
      tf2::Matrix3x3 matrix(pose.rotation(0,0),pose.rotation(0,1),pose.rotation(0,2),
                          pose.rotation(1,0),pose.rotation(1,1),pose.rotation(1,2),
                          pose.rotation(2,0),pose.rotation(2,1),pose.rotation(2,2));
      tf2::Quaternion q;matrix.getRotation(q);p.orientation=tf2::toMsg(q);
      const double sigma=std::max(.0025,estimate.camera_from_jaw.translation[2]*
          estimate.reprojection_px/std::min(model.k(0,0),model.k(1,1)));
      for(int i=0;i<3;++i) message.pose.covariance[i*7]=sigma*sigma;
      for(int i=3;i<6;++i) message.pose.covariance[i*7]=.0004;
      jaw_pub_->publish(message);
      status.state=status.TRACKING;status.marker_count=estimate.markers;
      status.inspection_ready=estimate.inspection_ready;
      status.detail=!verify_depth?"RGB/CAD localisation; depth verification OFF":
          (estimate.inspection_ready?"Inspection geometry/depth validated":"Overview geometry acquired; close depth validation required");
      tracking_pub_->publish(status);
      const double delta=std::hypot(std::hypot(p.position.x-accepted.pose.position.x,
          p.position.y-accepted.pose.position.y),p.position.z-accepted.pose.position.z);
      const auto &aq=accepted.pose.orientation;
      const double angle=2*std::acos(std::min(1.,std::abs(q.x()*aq.x+q.y()*aq.y+q.z()*aq.z+q.w()*aq.w)));
      if (scene_stable_ && accepted.header.frame_id==base_ && fresh(accepted.header) && delta<.003 && angle<.02) {
        tf2::Transform tf;tf2::fromMsg(accepted.pose,tf);dp::Transform accepted_base;
        for(int row=0;row<3;++row) {
          accepted_base.translation[row]=tf.getOrigin()[row];
          for(int col=0;col<3;++col) accepted_base.rotation(row,col)=tf.getBasis()[row][col];
        }
        const auto displayed=base_from_camera.inverse()*accepted_base;
        cv::Vec3d rv;cv::Rodrigues(displayed.rotation,rv);
        cv::drawFrameAxes(overlay,model.k,model.distortion,rv,displayed.translation,.03);

      }
      const bool settled=scene_stable_ && accepted.header.frame_id==base_ && delta<.003 && angle<.02;
      dp::draw_hud(overlay,!verify_depth?"JAW RGB/CAD | DEPTH OFF":(settled ? (estimate.inspection_ready?"JAW INSPECTION | VALIDATED":"JAW OVERVIEW | ACQUIRED") : "JAW LOCALISATION | SETTLING"),
          tape_ ? cv::format("Edges %d/4 | fit %.2f mm | depth %d patches, bias %+.1f mm\nbase_link: X %.3f Y %.3f Z %.3f m",
              estimate.markers,estimate.geometry_error_m*1000,estimate.depth_support_markers,estimate.depth_bias_m*1000,
              p.position.x,p.position.y,p.position.z) :
          cv::format("Markers %d/4 | depth %d/%d | RMS %.2f/%.2f px\nbase_link: X %.3f Y %.3f Z %.3f m",
              estimate.markers,estimate.depth_support_markers,estimate.markers,estimate.reprojection_px,reprojection_limit,
              p.position.x,p.position.y,p.position.z),
          settled?cv::Scalar(90,220,130):cv::Scalar(30,185,255));
    } catch (const std::exception &error) {
      status.state=status.INVALID;status.edge_localisation=tape_;status.detail=error.what();tracking_pub_->publish(status);
      if (!overlay.empty()) {
        dp::draw_hud(overlay,"LOCALISATION | NOT VALID",error.what(),cv::Scalar(70,110,255));
      }
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Wrist jaw localisation: %s",error.what());
    }
    if (image && !overlay.empty())
      localisation_overlay_pub_->publish(*cv_bridge::CvImage(image->header,"bgr8",overlay).toImageMsg());
  }
  void clear_markers() {
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker m;
    m.action = m.DELETEALL;
    array.markers.push_back(m);
    markers_pub_->publish(array);
  }
  void inspect(const std::shared_ptr<Handle> &handle) {
    struct Guard {
      std::atomic<bool> &busy;
      bool owns=true;
      void release(){if(owns){owns=false;busy=false;}}
      ~Guard() { release(); }
    } guard{busy_};
    auto result = std::make_shared<Inspect::Result>();
    cv::Mat diagnostic_overlay;
    std_msgs::msg::Header diagnostic_header;
    try {
      // Snapshot this option for the whole action, including frame selection.
      auto inspection_settings=settings_;
      inspection_settings.depth_verification=get_parameter("depth_verification").as_bool();
      const bool verify_depth=inspection_settings.depth_verification;
      const bool use_reference=verify_depth && use_depth_reference_;
      uint64_t inspection_epoch;
      {
        std::lock_guard<std::mutex> result_lock(findings_mutex_);
        if (!scene_stable_)
          throw std::runtime_error("Jaw localisation is not stable; wait for workcell reacquisition");
        inspection_epoch=scene_epoch_;
      }
      if (mode_ == "real" && !layout_verified_ && !allow_assumed_layout_)
        throw std::runtime_error(
            "Live inspection requires verified jaw layout or allow_assumed_marker_layout");
      auto feedback = std::make_shared<Inspect::Feedback>();
      feedback->phase = verify_depth?"WAITING_FOR_FRESH_RGBD":"WAITING_FOR_FRESH_RGB";
      handle->publish_feedback(feedback);
      const int64_t not_before = now().nanoseconds() + 200000000;
      std::vector<RgbdFrame> samples;
      std::vector<std::string> requested_teeth;
      for(const auto &id:tooth_ids_)
        if(handle->get_goal()->region_id.empty() || id==handle->get_goal()->region_id)requested_teeth.push_back(id);
      if(requested_teeth.empty())throw std::runtime_error("No teeth match the requested region");
      auto scene_frames=requested_teeth;
      if(use_reference)scene_frames.push_back(jaw_frame_);
      std::string waiting="Waiting for fresh synchronised RGB-D/CameraInfo";
      const auto deadline = std::chrono::steady_clock::now() + 6s;
      int64_t last_rgb=not_before-1,last_depth=not_before-1;
      while (rclcpp::ok() && std::chrono::steady_clock::now()<deadline &&
             !handle->is_canceling() && samples.size()<3) {
        auto next=latest_rgbd(true,last_rgb,last_depth,scene_frames,&waiting,verify_depth);
        if(!next.rgb){
          const std::string phase=waiting.rfind("Waiting for exposure-time TF",0)==0?
              "WAITING_FOR_EXPOSURE_TIME_TF":(verify_depth?"WAITING_FOR_FRESH_RGBD":"WAITING_FOR_FRESH_RGB");
          if(feedback->phase!=phase){feedback->phase=phase;handle->publish_feedback(feedback);}
          std::unique_lock<std::mutex> lock(mutex_);
          cv_.wait_for(lock,50ms);continue;
        }
        if(next.rgb->header.frame_id.empty() || (next.depth && next.depth->header.frame_id!=next.rgb->header.frame_id) ||
           next.info->header.frame_id!=next.rgb->header.frame_id)
          throw std::runtime_error("Depth/CameraInfo must be registered to the colour optical frame");
        camera(next.info,next.rgb->width,next.rgb->height);
        last_rgb=stamp(next.rgb->header);if(next.depth)last_depth=stamp(next.depth->header);
        samples.push_back(next);
      }
      if(handle->is_canceling())throw std::runtime_error("Inspection cancelled");
      if(samples.size()!=3)
        throw std::runtime_error(std::string(verify_depth?"No three fresh synchronised RGB-D/CameraInfo frames received: ":"No three fresh RGB/CameraInfo frames received: ")+
            std::to_string(samples.size())+"/3 exposure-time TF pairs; "+waiting);
      feedback->phase=verify_depth?"VALIDATING_STATIONARY_RGBD_BATCH":"VALIDATING_STATIONARY_RGB_BATCH";handle->publish_feedback(feedback);
      const auto &reference=samples[1];
      const auto rgb=reference.rgb,depth=reference.depth;const auto info=reference.info;
      const auto model=camera(info,rgb->width,rgb->height);
      const auto &reference_pose=reference.base_from_rgb;
      std::vector<cv::Mat> colour_frames,depth_frames;
      for(const auto &sample:samples){
        const auto sample_model=camera(sample.info,sample.rgb->width,sample.rgb->height);
        if(sample.rgb->header.frame_id!=rgb->header.frame_id ||
           cv::norm(cv::Mat(sample_model.k-model.k))>1e-6 ||
           sample_model.distortion.total()!=model.distortion.total() ||
           cv::norm(sample_model.distortion,model.distortion)>1e-9)
          throw std::runtime_error("Camera calibration/profile changed during inspection");
        for(const auto &pose:{sample.base_from_rgb,sample.base_from_depth}){
          const auto relative=reference_pose.inverse()*pose;cv::Vec3d rotation;cv::Rodrigues(relative.rotation,rotation);
          if(cv::norm(relative.translation)>.00025 || cv::norm(rotation)>.001)
            throw std::runtime_error("Camera moved during inspection batch; settle before retrying");
        }
        colour_frames.push_back(cv_bridge::toCvShare(sample.rgb,"bgr8")->image.clone());
        if(verify_depth)depth_frames.push_back(metric_depth(sample.depth));
      }
      const auto fused=verify_depth?dp::median_rgbd(colour_frames,depth_frames,settings_.depth_tolerance_m):
          std::make_pair(dp::median_rgb(colour_frames),cv::Mat());
      const auto &bgr=fused.first;const auto &depth_m=fused.second;
      if(!fresh(rgb->header))throw std::runtime_error("Fused RGB-D batch is stale");
      std::vector<dp::Tooth> teeth;
      for(std::size_t i=0;i<requested_teeth.size();++i)
        teeth.push_back({requested_teeth[i],reference_pose.inverse()*reference.base_from_scene[i]});
      feedback->phase = "DETECTING_BLACK_BLEMISHES";
      handle->publish_feedback(feedback);
      if (!scene_stable_)
        throw std::runtime_error("Jaw tracking changed during inspection; retry after reacquisition");
      diagnostic_header = rgb->header;
      diagnostic_overlay = bgr.clone();
      dp::Transform camera_from_jaw;
      if(use_reference)camera_from_jaw=reference_pose.inverse()*reference.base_from_scene.back();
      auto measured = dp::inspect(bgr, depth_m, model, teeth, inspection_settings, &diagnostic_overlay,
          use_reference?&camera_from_jaw:nullptr);
      if (!scene_stable_)
        throw std::runtime_error("Jaw tracking changed during inspection; findings discarded");
      const auto &base_from_camera = reference_pose;
      result->findings.header = rgb->header;
      visualization_msgs::msg::MarkerArray markers;
      visualization_msgs::msg::Marker clear;
      clear.action = clear.DELETEALL;
      markers.markers.push_back(clear);
      uint32_t id = 0;
      for (const auto &f : measured.findings) {
        dental_interfaces::msg::DentalFinding finding;
        finding.id = ++id;
        finding.issue_type = finding.ISSUE_STAIN;
        finding.tooth_id = f.tooth_id;
        finding.position.x = f.point[0];
        finding.position.y = f.point[1];
        finding.position.z = f.point[2];
        finding.surface_normal.x = f.normal[0];
        finding.surface_normal.y = f.normal[1];
        finding.surface_normal.z = f.normal[2];
        finding.confidence = f.confidence;
        result->findings.findings.push_back(finding);
        auto p = base_from_camera.point(f.point);
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = base_;
        marker.header.stamp = now();
        marker.ns = "dental_blemishes";
        marker.id = id;
        marker.type = marker.SPHERE;
        marker.action = marker.ADD;
        marker.pose.position.x = p[0];
        marker.pose.position.y = p[1];
        marker.pose.position.z = p[2];
        marker.pose.orientation.w = 1;
        marker.scale.x = marker.scale.y = marker.scale.z = .0025;
        marker.color.r = 1;
        marker.color.a = 1;
        markers.markers.push_back(marker);
        auto label=marker;label.ns="dental_blemish_labels";label.type=label.TEXT_VIEW_FACING;
        label.pose.position.z+=.012;label.scale.x=label.scale.y=0.;label.scale.z=.008;
        label.color.g=.3;label.color.b=.3;
        label.text=finding.tooth_id+cv::format(" %.0f%%",finding.confidence*100.);
        markers.markers.push_back(label);
      }
      dp::draw_hud(measured.overlay,!verify_depth?(id?"RGB/CAD | DEPTH OFF | STAIN FOUND":"RGB/CAD | DEPTH OFF | CLEAN"):(id?"INSPECTION | STAIN FOUND":"INSPECTION | CLEAN"),
          cv::format("Teeth %zu | stains %u | 3-frame %s | depth tol %.1f mm\nBase %+.1f mm (%d/4) | crowns %+.1f mm (%d) | depth targets %d | RGB teeth %d | lag %.2f s",
              teeth.size(),id,verify_depth?"RGB-D":"RGB/CAD",settings_.depth_tolerance_m*1000.,measured.depth_reference_bias_m*1000.,
              measured.depth_reference_patches,
              (measured.crown_depth_reference_teeth?measured.crown_depth_reference_bias_m:measured.depth_reference_bias_m)*1000.,
              measured.crown_depth_reference_teeth,measured.target_depth_teeth,measured.rgb_only_teeth,(now().nanoseconds()-stamp(rgb->header))/1e9),
          id?cv::Scalar(40,175,255):cv::Scalar(90,220,130));
      if (handle->is_canceling())
        throw std::runtime_error("Inspection cancelled");
      result->success = true;
      result->message = "Inspected " + std::to_string(teeth.size()) +
                        " teeth; " + std::to_string(id) + " black blemishes";
      {
        std::lock_guard<std::mutex> result_lock(findings_mutex_);
        if (!scene_stable_ || scene_epoch_!=inspection_epoch)
          throw std::runtime_error("Jaw changed during inspection; findings discarded");
        findings_pub_->publish(result->findings);
        markers_pub_->publish(markers);
        overlay_pub_->publish(
            *cv_bridge::CvImage(rgb->header, "bgr8", measured.overlay).toImageMsg());
      }
      guard.release();handle->succeed(result);
    } catch (const std::exception &e) {
      clear_markers();
      if(diagnostic_overlay.empty()){
        Image::ConstSharedPtr last;
        {std::lock_guard<std::mutex> lock(mutex_);if(!rgb_.empty())last=rgb_.back();}
        if(last){
          try{diagnostic_overlay=cv_bridge::toCvShare(last,"bgr8")->image.clone();diagnostic_header=last->header;}
          catch(const std::exception &error){RCLCPP_DEBUG(get_logger(),"Inspection error image: %s",error.what());}
        }
      }
      if (!diagnostic_overlay.empty()) {
        dp::draw_hud(diagnostic_overlay,"INSPECTION | FAILED",e.what(),cv::Scalar(70,110,255));
        overlay_pub_->publish(*cv_bridge::CvImage(diagnostic_header, "bgr8", diagnostic_overlay).toImageMsg());
      }
      result->success = false;
      result->findings.findings.clear();
      result->message = e.what();
      if (rclcpp::ok()) {
        guard.release();
        if (handle->is_canceling())
          handle->canceled(result);
        else
          handle->abort(result);
      }
      RCLCPP_WARN(get_logger(), "Inspection failed: %s", e.what());
    }
  }
  std::string mode_, base_, jaw_frame_;
  bool use_depth_reference_=true;
  std::vector<std::string> tooth_ids_;
  std::vector<dp::Marker> layout_;
  bool layout_verified_, allow_assumed_layout_, tape_;
  dp::TapeColours colours_;
  double marker_size_, max_reprojection_, reprojection_reference_focal_, jaw_yaw_offset_, table_height_, jaw_depth_tolerance_;
  std::atomic<bool> scene_stable_{false};
  std::atomic<bool> jaw_locked_{false};
  std::mutex findings_mutex_;
  uint64_t scene_epoch_=0;
  geometry_msgs::msg::PoseStamped accepted_jaw_;
  int minimum_markers_;
  dp::Settings settings_;
  std::atomic<bool> busy_{false};
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Image::ConstSharedPtr> rgb_, depth_;
  Info::ConstSharedPtr info_;
  int64_t last_localisation_image_ = 0;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<Image>::SharedPtr rgb_sub_, depth_sub_;
  rclcpp::CallbackGroup::SharedPtr camera_callbacks_;
  rclcpp::Subscription<Info>::SharedPtr info_sub_;
  rclcpp::Publisher<dental_interfaces::msg::DentalFindingArray>::SharedPtr
      findings_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      markers_pub_;
  int64_t last_cloud_image_=0;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr depth_cloud_pub_;
  rclcpp::Publisher<Image>::SharedPtr overlay_pub_, localisation_overlay_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      jaw_pub_;
  rclcpp::Publisher<dental_interfaces::msg::JawTracking>::SharedPtr tracking_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr accepted_jaw_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stable_sub_,locked_sub_;
  rclcpp::TimerBase::SharedPtr localisation_timer_;
  rclcpp_action::Server<Inspect>::SharedPtr inspect_server_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node=std::make_shared<PerceptionNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),2);
    executor.add_node(node);executor.spin();
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("perception"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
