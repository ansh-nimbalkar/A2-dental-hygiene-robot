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
#include <atomic>
#include <thread>

class PerceptionNode : public rclcpp::Node
{
public:
    using Inspect = dental_interfaces::action::InspectTeeth;
    using GoalHandle = rclcpp_action::ServerGoalHandle<Inspect>;

    PerceptionNode() : Node("perception")
    {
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
            [this](sensor_msgs::msg::Image::ConstSharedPtr msg)
            {
                latest_rgb_ = msg;
                // TODO(perception): synchronize RGB, depth and camera intrinsics,
                // detect issues, estimate metric 3D points/normals, publish findings.
            });

        depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
            depth_topic, rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Image::ConstSharedPtr msg)
            {
                latest_depth_ = msg;
            });

        camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
            camera_info_topic, rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
            {
                latest_camera_info_ = msg;
            });

        status_timer_ = create_wall_timer(
            std::chrono::seconds(2),
            [this]()
            {
                RCLCPP_INFO(get_logger(), "rgb: %s, depth: %s, info: %s",
                            latest_rgb_ ? "yes" : "no",
                            latest_depth_ ? "yes" : "no",
                            latest_camera_info_ ? "yes" : "no");
                if (latest_rgb_ && latest_depth_)
                {
                    rclcpp::Time rgb_time(latest_rgb_->header.stamp);
                    rclcpp::Time depth_time(latest_depth_->header.stamp);
                    double gap = std::abs((rgb_time - depth_time).seconds());
                    RCLCPP_INFO(get_logger(), "gap pair: %.3f s (%s)", gap, gap <= rgb_depth_tolerance_s_ ? "ok" : "too far");

                    std::string why;
                    if (pair_is_usable(why))
                    {
                        RCLCPP_INFO(get_logger(), "pair usable");
                    }
                    else
                    {
                        RCLCPP_WARN(get_logger(), "pair not usable: %s", why.c_str());
                    }
                }
            });

        findings_pub_ = create_publisher<dental_interfaces::msg::DentalFindingArray>(
            "/dental/perception/findings", rclcpp::QoS(10));

        // InspectTeeth action server: validates requests, runs each in its own thread.
        inspect_server_ = rclcpp_action::create_server<Inspect>(
            this, "/dental/perception/inspect",
            [this](const rclcpp_action::GoalUUID &,
                   std::shared_ptr<const Inspect::Goal> goal)
            {
                // Check 1: region_id must be empty (all teeth) or start with "tooth_"
                if (!goal->region_id.empty() && goal->region_id.rfind("tooth_", 0) != 0)
                {
                    RCLCPP_WARN(get_logger(), "Rejected InspectTeeth: bad region_id '%s'",
                                goal->region_id.c_str());
                    return rclcpp_action::GoalResponse::REJECT;
                }

                // Check 2: only one inspection at a time
                if (busy_.exchange(true))
                {
                    RCLCPP_WARN(get_logger(), "Rejected InspectTeeth: already inspecting");
                    return rclcpp_action::GoalResponse::REJECT;
                }

                RCLCPP_INFO(get_logger(), "Accepted InspectTeeth for '%s'",
                            goal->region_id.empty() ? "all teeth" : goal->region_id.c_str());
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            },
            [](const std::shared_ptr<GoalHandle>)
            {
                return rclcpp_action::CancelResponse::REJECT;
            },
            [this](const std::shared_ptr<GoalHandle> goal_handle)
            {
                std::thread([this, goal_handle]()
                            { execute(goal_handle); })
                    .detach();
            });

        RCLCPP_INFO(get_logger(),
                    "Perception node ready");
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_;

    sensor_msgs::msg::Image::ConstSharedPtr latest_rgb_;
    sensor_msgs::msg::Image::ConstSharedPtr latest_depth_;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr latest_camera_info_;

    rclcpp::TimerBase::SharedPtr status_timer_;
    double rgb_depth_tolerance_s_;

    std::atomic<bool> busy_{false};

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    rclcpp::Publisher<dental_interfaces::msg::DentalFindingArray>::SharedPtr findings_pub_;
    rclcpp_action::Server<Inspect>::SharedPtr inspect_server_;

    // helper func usable depth and rbg & camera info
    bool pair_is_usable(std::string &why)
    {
        if (!latest_rgb_ || !latest_depth_ || !latest_camera_info_)
        {
            why = "missing colour, depth or camera_info";
            return false;
        }
        if (latest_rgb_->width != latest_depth_->width ||
            latest_rgb_->height != latest_depth_->height)
        {
            why = "colour and depth sizes differ (is align_depth enabled?)";
            return false;
        } // lecture 5 (16UC1 to get to metres), 32FC1 (in metres)
        if (latest_depth_->encoding != "16UC1" &&
            latest_depth_->encoding != "32FC1")
        {
            why = "unsupported depth encoding: " + latest_depth_->encoding;
            return false;
        }

        if (latest_rgb_->header.frame_id.empty() ||
            latest_rgb_->header.frame_id != latest_depth_->header.frame_id)
        {
            why = "colour and depth frame_ids differ or are empty";
            return false;
        }

        if (latest_camera_info_->width != latest_rgb_->width ||
            latest_camera_info_->height != latest_rgb_->height ||
            latest_camera_info_->k[0] <= 0.0 ||
            latest_camera_info_->k[4] <= 0.0)
        {
            why = "camera_info doesn't match the image or has no focal length";
            return false;
        }
        return true;
    }

    void execute(const std::shared_ptr<GoalHandle> goal_handle)
    {
        auto result = std::make_shared<Inspect::Result>();
        result->success = false;
        result->message = "inspection not implemented yet";
        RCLCPP_WARN(get_logger(), "InspectTeeth aborted: %s", result->message.c_str());
        goal_handle->abort(result);
        busy_.store(false); // free the node for the next request
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PerceptionNode>());
    rclcpp::shutdown();
    return 0;
}
