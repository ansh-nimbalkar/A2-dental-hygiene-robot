
#include <atomic>
#include <cmath>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "dental_interfaces/action/move_to_pose.hpp"
#include "dental_interfaces/action/treat_target.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

class MotionNode : public rclcpp::Node {
 public:
  using MoveAction = dental_interfaces::action::MoveToPose;
  using MoveGoalHandle = rclcpp_action::ServerGoalHandle<MoveAction>;

  using TreatAction = dental_interfaces::action::TreatTarget;
  using TreatGoalHandle = rclcpp_action::ServerGoalHandle<TreatAction>;

  MotionNode()
      : Node(
            "motion",
            rclcpp::NodeOptions()
                .automatically_declare_parameters_from_overrides(true)) {
    // Parameters may already have been declared by ROS launch overrides.
    if (!has_parameter("robot_mode")) {
      declare_parameter<std::string>("robot_mode", "fake");
    }
    if (!has_parameter("planning_group")) {
      declare_parameter<std::string>("planning_group", "ur_manipulator");
    }
    if (!has_parameter("robot_base_frame")) {
      declare_parameter<std::string>("robot_base_frame", "base_link");
    }
    if (!has_parameter("target_link")) {
      declare_parameter<std::string>("target_link", "tool0");
    }
    if (!has_parameter("planning_time_s")) {
      declare_parameter<double>("planning_time_s", 5.0);
    }

    const auto robot_mode = get_parameter("robot_mode").as_string();
    if (robot_mode != "fake" && robot_mode != "real") {
      throw std::invalid_argument("robot_mode must be fake or real");
    }

    planning_group_ = get_parameter("planning_group").as_string();
    target_link_ = get_parameter("target_link").as_string();

    // Generic pose motion action.
    move_server_ = rclcpp_action::create_server<MoveAction>(
        this,
        "/dental/motion/move_to_pose",

        [this](
            const rclcpp_action::GoalUUID &,
            std::shared_ptr<const MoveAction::Goal> goal) {
          // Execution is deliberately disabled at this stage.
          if (goal->execute) {
            RCLCPP_WARN(
                get_logger(),
                "MoveToPose rejected: execution is not enabled");
            return rclcpp_action::GoalResponse::REJECT;
          }

          if (goal->target_pose.header.frame_id.empty() ||
              !valid_pose(goal->target_pose.pose)) {
            RCLCPP_WARN(
                get_logger(),
                "MoveToPose rejected: invalid target pose or frame");
            return rclcpp_action::GoalResponse::REJECT;
          }

          // Only one planning request may run at a time.
          if (busy_.exchange(true)) {
            RCLCPP_WARN(get_logger(), "MoveToPose rejected: planner busy");
            return rclcpp_action::GoalResponse::REJECT;
          }

          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },

        [](const std::shared_ptr<MoveGoalHandle>) {
          // Cancellation will be implemented with explicit MoveIt
          // interruption and state handling in a later step.
          return rclcpp_action::CancelResponse::REJECT;
        },

        [this](const std::shared_ptr<MoveGoalHandle> goal_handle) {
          // MoveIt planning may take several seconds.
          // Keep the ROS executor free to process callbacks.
          auto self =
              std::static_pointer_cast<MotionNode>(shared_from_this());

          std::thread([self, goal_handle]() {
            self->plan_pose(goal_handle);
          }).detach();
        });

    // Preserve the existing treatment interface.
    // Cleaning motions will be implemented separately.
    treat_server_ = rclcpp_action::create_server<TreatAction>(
        this,
        "/dental/motion/treat_target",
        [this](
            const rclcpp_action::GoalUUID &,
            std::shared_ptr<const TreatAction::Goal>) {
          RCLCPP_WARN(
              get_logger(),
              "TreatTarget rejected: not implemented yet");
          return rclcpp_action::GoalResponse::REJECT;
        },
        [](const std::shared_ptr<TreatGoalHandle>) {
          return rclcpp_action::CancelResponse::REJECT;
        },
        [](const std::shared_ptr<TreatGoalHandle>) {});

    RCLCPP_INFO(
        get_logger(),
        "Motion node ready (plan-only, group=%s, target_link=%s)",
        planning_group_.c_str(),
        target_link_.c_str());
  }

 private:
  static bool valid_pose(const geometry_msgs::msg::Pose &pose) {
    const auto &p = pose.position;
    const auto &q = pose.orientation;

    const double values[] = {
        p.x, p.y, p.z, q.x, q.y, q.z, q.w
    };

    for (const double value : values) {
      if (!std::isfinite(value)) {
        return false;
      }
    }

    // Require a unit quaternion.
    const double norm_squared =
        q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;

    return std::abs(norm_squared - 1.0) <= 0.01;
  }

  void publish_phase(
      const std::shared_ptr<MoveGoalHandle> &goal_handle,
      const std::string &phase) {
    auto feedback = std::make_shared<MoveAction::Feedback>();
    feedback->phase = phase;
    goal_handle->publish_feedback(feedback);
  }

  void plan_pose(const std::shared_ptr<MoveGoalHandle> goal_handle) {
    // Always release the busy flag, including after failures.
    struct BusyGuard {
      std::atomic<bool> &busy;
      ~BusyGuard() { busy.store(false); }
    } guard{busy_};

    auto result = std::make_shared<MoveAction::Result>();

    try {
      publish_phase(goal_handle, "VALIDATING");

      // Initialise MoveIt on the first request, after the node's
      // executor is running. Reuse the interface for later requests.
      if (!move_group_) {
        move_group_ =
            std::make_unique<
                moveit::planning_interface::MoveGroupInterface>(
                shared_from_this(), planning_group_);

        move_group_->setPlanningTime(
            get_parameter("planning_time_s").as_double());

        move_group_->setNumPlanningAttempts(3);

        // Conservative planning speed settings.
        move_group_->setMaxVelocityScalingFactor(0.1);
        move_group_->setMaxAccelerationScalingFactor(0.1);
      }

      const auto goal = goal_handle->get_goal();
      const auto &target = goal->target_pose;

      // MoveIt accepts stamped pose targets in a valid reference frame.
      // Keep the original frame so MoveIt can resolve it correctly.
      RCLCPP_INFO(
          get_logger(),
          "Planning target for link '%s' in frame '%s' "
          "(MoveIt planning frame: '%s')",
          target_link_.c_str(),
          target.header.frame_id.c_str(),
          move_group_->getPlanningFrame().c_str()
        );

      // Start from the latest available robot joint state.
      move_group_->setStartStateToCurrentState();
      move_group_->clearPoseTargets();

      if (!move_group_->setPoseTarget(target, target_link_)) {
        throw std::runtime_error(
            "MoveIt could not set the requested pose target");
      }

      publish_phase(goal_handle, "PLANNING");

      moveit::planning_interface::MoveGroupInterface::Plan plan;

      const bool planned =
          static_cast<bool>(move_group_->plan(plan));

      result->planned = planned;
      result->executed = false;

      if (!planned) {
        result->message = "MoveIt failed to generate a trajectory";
        move_group_->clearPoseTargets();
        goal_handle->abort(result);
        return;
      }

      // MoveIt's planning pipeline handles trajectory visualisation.
      // Avoid publishing the same plan twice.
      move_group_->clearPoseTargets();

      result->success = true;
      result->planned = true;
      result->executed = false;
      result->message = "Trajectory planned successfully (not executed)";

      RCLCPP_INFO(
          get_logger(),
          "MoveToPose: planning successful; execution disabled");

      goal_handle->succeed(result);

    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_logger(), "Motion planning error: %s", e.what());
      if (move_group_) {
        move_group_->clearPoseTargets();
      }
      result->message = e.what();
      if (rclcpp::ok()) {
        goal_handle->abort(result);
      }
    }
  }

  std::string planning_group_;
  std::string target_link_;

  std::atomic<bool> busy_{false};

  std::unique_ptr<
      moveit::planning_interface::MoveGroupInterface>
      move_group_;

  rclcpp_action::Server<MoveAction>::SharedPtr move_server_;
  rclcpp_action::Server<TreatAction>::SharedPtr treat_server_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MotionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
