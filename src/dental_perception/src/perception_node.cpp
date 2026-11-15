#include <memory>
#include <string>

#include "dental_interfaces/action/inspect_teeth.hpp"
#include "dental_interfaces/msg/dental_finding_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <chrono>
#include <cmath>

class PerceptionNode : public rclcpp::Node {
 public:
  using Inspect = dental_interfaces::action::InspectTeeth;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Inspect>;
  
  PerceptionNode() : Node("perception") {
    const auto rgb_topic = declare_parameter<std::string>(
        "rgb_topic", "/camera/color/image_raw");
    const auto depth_topic = declare_parameter<std::string>(
        "depth_topic", "/camera/aligned_depth_to_color/image_raw");
    const auto camera_info_topic = declare_parameter<std::string>(
        "camera_info_topic", "/camera/color/camera_info");

    rgb_depth_tolerance_s_ = declare_parameter<double>("rgb_depth_tolerance_s", 0.05);

    // These are actual sensor input endpoints. They do NOT generate test data.
    rgb_sub_ = create_subscription<sensor_msgs::msg::Image>(
        rgb_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
          latest_rgb_ = msg;
          // TODO(perception): synchronize RGB, depth and camera intrinsics,
          // detect issues, estimate metric 3D points/normals, publish findings.
        });

    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        depth_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { 
            latest_depth_ = msg; 
        });

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        camera_info_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { 
            latest_camera_info_ = msg; 
        });

    status_timer_ = create_wall_timer(
        std::chrono::seconds(2),
        [this]() {
            RCLCPP_INFO(get_logger(), "rgb: %s, depth: %s, info: %s", 
                latest_rgb_ ? "yes" : "no", 
                latest_depth_ ? "yes" : "no", 
                latest_camera_info_ ? "yes" : "no");
            if (latest_rgb_ && latest_depth_){
                rclcpp::Time rgb_time(latest_rgb_->header.stamp);
                rclcpp::Time depth_time(latest_depth_->header.stamp);
                double gap = std::abs((rgb_time - depth_time).seconds());
                RCLCPP_INFO(get_logger(),"gap pair: %.3f s (%s)", gap, gap<=rgb_depth_tolerance_s_ ? "ok" : "too far");

                std::string why;
                if (pair_is_usable(why)) {
                    RCLCPP_INFO(get_logger(), "pair usable");
                } else {
                    RCLCPP_WARN(get_logger(), "pair not usable: %s", why.c_str());
                }

            }
        }
    );

    findings_pub_ = create_publisher<dental_interfaces::msg::DentalFindingArray>(
        "/dental/perception/findings", rclcpp::QoS(10));

    // Deliberately REJECTS inspection goals until real inspection is implemented.
    inspect_server_ = rclcpp_action::create_server<Inspect>(
        this, "/dental/perception/inspect",
        [this](const rclcpp_action::GoalUUID &,
               std::shared_ptr<const Inspect::Goal>) {
          RCLCPP_WARN(get_logger(), "InspectTeeth unavailable: perception not implemented");
          return rclcpp_action::GoalResponse::REJECT;
        },
        [](const std::shared_ptr<GoalHandle>) {
          return rclcpp_action::CancelResponse::REJECT;
        },
        [](const std::shared_ptr<GoalHandle>) {});
        
    RCLCPP_INFO(get_logger(),
        "Perception scaffold ready; expecting camera topics. No detections are generated.");
  }

 private:
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_;
  
  sensor_msgs::msg::Image::ConstSharedPtr latest_rgb_;
  sensor_msgs::msg::Image::ConstSharedPtr latest_depth_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr latest_camera_info_;
  
  rclcpp::TimerBase::SharedPtr status_timer_;
  double rgb_depth_tolerance_s_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Publisher<dental_interfaces::msg::DentalFindingArray>::SharedPtr findings_pub_;
  rclcpp_action::Server<Inspect>::SharedPtr inspect_server_;


//helper func usable depth and rbg & camera info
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
  }  //lecture 5 (16UC1 to get to metres), 32FC1 (in metres)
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
};


int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PerceptionNode>());
  rclcpp::shutdown();
  return 0;
}
