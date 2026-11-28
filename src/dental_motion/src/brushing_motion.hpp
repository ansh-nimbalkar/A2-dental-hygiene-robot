#pragma once
#include "brushing_checks.hpp"
#include "dental_interfaces/action/treat_target.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit_msgs/msg/display_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include <atomic>
#include <deque>
#include <functional>
#include <mutex>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace dental_motion {
class BrushingMotion {
public:
  using Action = dental_interfaces::action::TreatTarget;
  using Handle = rclcpp_action::ServerGoalHandle<Action>;
  using Group = moveit::planning_interface::MoveGroupInterface;
  explicit BrushingMotion(rclcpp::Node &node);
  bool validate(const Action::Goal &goal, std::string &reason) const;
  void run(const std::shared_ptr<Handle> &handle, Group &group,
           const std::function<bool(std::string &)> &execution_ready,
           const std::function<void()> &release_motion);
  void watchdog(Group *group);
  bool recovery_required() const { return recovery_required_; }
  bool reset_recovery(std::string &reason);

private:
  template <typename T> T setting(const std::string &name, T value) {
    if (!node_.has_parameter(name))
      node_.declare_parameter<T>(name, value);
    return node_.get_parameter(name).get_value<T>();
  }
  void phase(const std::shared_ptr<Handle> &handle, const std::string &value);
  std::string fault();
  void arm_force_guard();
  void display_path(const std::vector<Eigen::Vector3d> &points,
                    const Eigen::Isometry3d &base, bool rehearsal);
  rclcpp::Node &node_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr
      wrench_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr lock_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr path_pub_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr
      trajectory_pub_;
  std::atomic<bool> locked_{false}, executing_{false},
      recovery_required_{false};
  std::atomic<int64_t> lock_epoch_{0};
  mutable std::mutex mutex_;
  std::deque<ForceReading> readings_;
  Eigen::Vector3d baseline_ = Eigen::Vector3d::Zero();
  std::string baseline_frame_, fault_;
  double limit_ = 0.;
  std::weak_ptr<Handle> active_;
};
} // namespace dental_motion
