#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "moveit_msgs/msg/display_trajectory.hpp"

#include "controller_manager_msgs/srv/list_hardware_components.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "moveit/planning_scene_interface/planning_scene_interface.h"

#include "moveit/robot_state/conversions.h"
#include "moveit/robot_trajectory/robot_trajectory.h"
#include "moveit/trajectory_processing/time_optimal_trajectory_generation.h"

#include "dental_interfaces/action/move_to_pose.hpp"
#include "dental_interfaces/action/treat_target.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"


bool trajectory_within_joint_limit(
    const moveit::planning_interface::MoveGroupInterface::Plan &plan,
    double max_excursion_rad,
    std::string &reason) {

  const auto &trajectory = plan.trajectory_.joint_trajectory;

  if (trajectory.joint_names.empty() ||
      trajectory.points.size() < 2) {
    reason = "Trajectory is empty or incomplete";
    return false;
  }

  const auto &start = trajectory.points.front().positions;

  if (start.size() != trajectory.joint_names.size()) {
    reason = "Invalid trajectory joint dimensions";
    return false;
  }

  for (const auto &point : trajectory.points) {
    if (point.positions.size() != start.size()) {
      reason = "Inconsistent trajectory waypoint dimensions";
      return false;
    }

    for (std::size_t i = 0; i < start.size(); ++i) {
      // Use raw joint-angle differences, not modulo 2*pi.
      // This detects an encoded full revolution.
      const double excursion =
          std::abs(point.positions[i] - start[i]);

      if (!std::isfinite(excursion) ||
          excursion > max_excursion_rad) {
        const double degrees = excursion * 180.0 / 3.141592653589793;

        reason =
            "Excessive joint movement: " +
            trajectory.joint_names[i] + " (" +
            std::to_string(degrees) + " degrees)";

        return false;
      }
    }
  }

  return true;
}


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
    // Explicit permission for future mock-hardware execution.
    // Disabled by default, including when robot_mode is "fake".
    if (!has_parameter("allow_fake_execution")) {
      declare_parameter<bool>("allow_fake_execution", false);
    }
    if (!has_parameter("allow_real_execution")) {
      declare_parameter<bool>("allow_real_execution", false);
    }
    if (!has_parameter("planner_id")) {
      declare_parameter<std::string>(
          "planner_id", "TRRTkConfigDefault");
    }
    if (!has_parameter("planning_mode")) {
      declare_parameter<std::string>("planning_mode", "ompl");
    }

    const auto robot_mode = get_parameter("robot_mode").as_string();
    if (robot_mode != "fake" && robot_mode != "real") {
      throw std::invalid_argument("robot_mode must be fake or real");
    }

    cartesian_display_publisher_ =
    create_publisher<moveit_msgs::msg::DisplayTrajectory>(
        "/display_planned_path", 10);

    planning_group_ = get_parameter("planning_group").as_string();
    target_link_ = get_parameter("target_link").as_string();

    // Generic pose motion action.
    move_server_ = rclcpp_action::create_server<MoveAction>(
        this,
        "/dental/motion/move_to_pose",

        [this](
            const rclcpp_action::GoalUUID &,
            std::shared_ptr<const MoveAction::Goal> goal) {
          if (goal->execute) {
            const auto mode = get_parameter("robot_mode").as_string();

            const bool allowed =
                (mode == "fake" &&
                get_parameter("allow_fake_execution").as_bool()) ||
                (mode == "real" &&
                get_parameter("allow_real_execution").as_bool());

            if (!allowed) {
              RCLCPP_WARN(
                  get_logger(),
                  "Execution not enabled for robot mode: %s",
                  mode.c_str());

              return rclcpp_action::GoalResponse::REJECT;
            }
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
        "Motion node ready (group=%s, target_link=%s)",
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

  bool execution_ready(std::string &reason) {
    using HardwareService =
        controller_manager_msgs::srv::ListHardwareComponents;
    using ControllerService =
        controller_manager_msgs::srv::ListControllers;

    const auto mode = get_parameter("robot_mode").as_string();

    const bool fake = (mode == "fake");
    const bool real = (mode == "real");

    if (!fake && !real) {
      reason = "Invalid robot mode";
      return false;
    }

    const bool permitted = fake
        ? get_parameter("allow_fake_execution").as_bool()
        : get_parameter("allow_real_execution").as_bool();

    if (!permitted) {
      reason = "Execution permission disabled";
      return false;
    }

    // Expected hardware and controller for each mode.
    const std::string expected_plugin = fake
        ? "mock_components/GenericSystem"
        : "ur_robot_driver/URPositionHardwareInterface";

    const std::string expected_controller = fake
        ? "joint_trajectory_controller"
        : "scaled_joint_trajectory_controller";

    // Verify the loaded hardware interface.
    auto hardware_client = create_client<HardwareService>(
        "/controller_manager/list_hardware_components");

    if (!hardware_client->wait_for_service(
            std::chrono::seconds(2))) {
      reason = "Hardware service unavailable";
      return false;
    }

    auto hardware_future = hardware_client->async_send_request(
        std::make_shared<HardwareService::Request>());

    if (hardware_future.wait_for(std::chrono::seconds(3)) !=
        std::future_status::ready) {
      reason = "Hardware query timed out";
      return false;
    }

    // Keep the service response alive throughout iteration.
    const auto hardware_response = hardware_future.get();

    if (!hardware_response) {
      reason = "Hardware query returned no response";
      return false;
    }

    bool hardware_valid = false;

    for (const auto &component : hardware_response->component) {
      if (component.name == "ur5e" &&
          component.class_type == expected_plugin &&
          component.state.label == "active") {
        hardware_valid = true;
        break;
      }
    }

    if (!hardware_valid) {
      reason = "Expected active UR5e hardware not found";
      return false;
    }

    // Verify the required trajectory controller.
    auto controller_client = create_client<ControllerService>(
        "/controller_manager/list_controllers");

    if (!controller_client->wait_for_service(
            std::chrono::seconds(2))) {
      reason = "Controller service unavailable";
      return false;
    }

    auto controller_future = controller_client->async_send_request(
        std::make_shared<ControllerService::Request>());

    if (controller_future.wait_for(std::chrono::seconds(3)) !=
        std::future_status::ready) {
      reason = "Controller query timed out";
      return false;
    }

    // Keep the service response alive throughout iteration.
    const auto controller_response = controller_future.get();

    if (!controller_response) {
      reason = "Controller query returned no response";
      return false;
    }

    bool controller_active = false;

    for (const auto &controller : controller_response->controller) {
      if (controller.name == expected_controller &&
          controller.state == "active") {
        controller_active = true;
        break;
      }
    }

    if (!controller_active) {
      reason = "Expected trajectory controller not active";
      return false;
    }

    // Simulation uses our configured collision workcell.
    // Real commissioning will initially use a manually verified
    // clear workspace. The physical planning scene comes later.
    if (fake) {
      moveit::planning_interface::PlanningSceneInterface scene;

      const std::vector<std::string> required_objects{
          "tabletop", "jaw_model", "tool_rack"};

      const auto objects = scene.getObjects(required_objects);

      for (const auto &id : required_objects) {
        if (objects.find(id) == objects.end()) {
          reason = "Required simulation object missing: " + id;
          return false;
        }
      }
    }

    RCLCPP_INFO(
        get_logger(),
        "Execution preflight passed: mode=%s, controller=%s",
        mode.c_str(),
        expected_controller.c_str());

    return true;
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
        const bool real_robot =
            get_parameter("robot_mode").as_string() == "real";

        const double motion_scale = real_robot ? 0.05 : 0.1;

        move_group_->setMaxVelocityScalingFactor(motion_scale);
        move_group_->setMaxAccelerationScalingFactor(motion_scale);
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

      publish_phase(goal_handle, "PLANNING");

      moveit::planning_interface::MoveGroupInterface::Plan plan;

      const std::string planning_mode =
          get_parameter("planning_mode").as_string();

      bool planning_success = false;
      std::string planning_error;

      if (planning_mode == "cartesian") {
        RCLCPP_INFO(
            get_logger(), "Planning Cartesian TCP movement");

        planning_success = build_cartesian_plan(
            goal->target_pose, plan, planning_error);

      } else if (planning_mode == "ompl") {
        RCLCPP_INFO(
            get_logger(), "Planning OMPL movement");

        const std::string planner_id =
            get_parameter("planner_id").as_string();

        move_group_->setPlannerId(planner_id);
        RCLCPP_INFO(
            get_logger(), "Using MoveIt planner: %s",
            planner_id.c_str());

        move_group_->setStartStateToCurrentState();
        if (!move_group_->setPoseTarget(target, target_link_)) {
          planning_error = "MoveIt could not set the pose target";
        } else {
          planning_success =
              (move_group_->plan(plan) ==
               moveit::core::MoveItErrorCode::SUCCESS);
          if (!planning_success) {
            planning_error = "OMPL planning failed";
          }
        }

      } else {
        planning_error = "Unknown planning mode: " + planning_mode;
      }

      // Preserve the specific failure reason for either planning mode.
      if (!planning_success) {
        result->success = false;
        result->planned = false;
        result->executed = false;
        result->message = planning_error.empty()
                              ? "MoveIt failed to generate a trajectory"
                              : planning_error;
        RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
        move_group_->clearPoseTargets();
        goal_handle->abort(result);
        return;
      }

      move_group_->clearPoseTargets();
      result->planned = true;
      result->executed = false;

      if (get_parameter("robot_mode").as_string() == "real") {
        std::string reason;

        // Conservative limit for small initial lab movements:
        // approximately 20 degrees per joint from the start.
        if (!trajectory_within_joint_limit(plan, 0.35, reason)) {
          result->success = false;
          result->planned = true;
          result->executed = false;
          result->message = "Trajectory rejected: " + reason;

          RCLCPP_ERROR(
              get_logger(), "%s", result->message.c_str());

          goal_handle->abort(result);
          return;
        }
      }

      if (planning_mode == "cartesian") {
        moveit_msgs::msg::DisplayTrajectory display;

        display.model_id =
            move_group_->getRobotModel()->getName();

        display.trajectory_start = plan.start_state_;
        display.trajectory.push_back(plan.trajectory_);

        cartesian_display_publisher_->publish(display);
      }

      if (goal->execute) {
        std::string reason;

        // Verify execution prerequisites immediately before
        // sending the trajectory to the controller.
        if (!execution_ready(reason)) {
          result->message = "Execution blocked: " + reason;

          RCLCPP_ERROR(
              get_logger(), "%s", result->message.c_str());

          goal_handle->abort(result);
          return;
        }

        publish_phase(goal_handle, "EXECUTING");

        RCLCPP_INFO(
            get_logger(),
            "Executing planned trajectory on %s UR5e",
            get_parameter("robot_mode").as_string().c_str());

        // Execute the trajectory generated by MoveIt.
        // Controller selection is handled by MoveIt's configured
        // trajectory execution manager.
        const auto execution_result = move_group_->execute(plan);

        if (!static_cast<bool>(execution_result)) {
          result->message = "Trajectory execution failed";

          RCLCPP_ERROR(
              get_logger(), "%s", result->message.c_str());

          goal_handle->abort(result);
          return;
        }

        result->executed = true;

        RCLCPP_INFO(
            get_logger(), "Trajectory execution completed");
      }

      result->success = true;

      result->message = goal->execute
          ? "Trajectory planned and executed successfully"
          : "Trajectory planned successfully (not executed)";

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

  bool build_cartesian_plan(
      const geometry_msgs::msg::PoseStamped &target,
      moveit::planning_interface::MoveGroupInterface::Plan &plan,
      std::string &reason) {

    // Get the latest robot state.
    const auto current_state = move_group_->getCurrentState(2.0);

    if (!current_state) {
      reason = "Current robot state unavailable";
      return false;
    }

    // The Cartesian path must apply to tool0, not an
    // unspecified end-effector link.
    if (!move_group_->setEndEffectorLink(target_link_)) {
      reason = "Invalid Cartesian end-effector link: " + target_link_;
      return false;
    }

    move_group_->setStartState(*current_state);
    move_group_->setPoseReferenceFrame(target.header.frame_id);

    // The start of the Cartesian path is the current
    // robot state. This waypoint is the requested target.
    const std::vector<geometry_msgs::msg::Pose> waypoints{
        target.pose
    };

    moveit_msgs::msg::RobotTrajectory raw_trajectory;

    const double fraction = move_group_->computeCartesianPath(
        waypoints,
        0.002,  // Maximum 2 mm TCP interpolation step.
        1.5,    // Relative joint-space jump threshold.
        raw_trajectory,
        true    // Check collisions.
    );

    RCLCPP_INFO(
        get_logger(),
        "Cartesian path completion: %.2f%%",
        fraction * 100.0);

    // Partial Cartesian paths must never be executed.
    if (!std::isfinite(fraction) || fraction < 0.99999) {
      reason = "Cartesian path incomplete: " +
              std::to_string(fraction * 100.0) + "%";
      return false;
    }

    if (raw_trajectory.joint_trajectory.points.size() < 2) {
      reason = "Cartesian trajectory has insufficient waypoints";
      return false;
    }

    // Convert the Cartesian trajectory into a MoveIt
    // RobotTrajectory for time parameterization.
    robot_trajectory::RobotTrajectory timed_trajectory(
        move_group_->getRobotModel(),
        move_group_->getName());

    timed_trajectory.setRobotTrajectoryMsg(
        *current_state, raw_trajectory);

    // computeCartesianPath does not guarantee a properly
    // time-parameterized trajectory. Apply slow limits
    // for initial physical-robot commissioning.
    trajectory_processing::TimeOptimalTrajectoryGeneration timing;

    if (!timing.computeTimeStamps(
            timed_trajectory,
            0.03,  // 3% velocity scaling.
            0.03   // 3% acceleration scaling.
        )) {
      reason = "Cartesian trajectory timing failed";
      return false;
    }

    // Populate the same plan structure used by OMPL.
    moveit::core::robotStateToRobotStateMsg(
        *current_state, plan.start_state_);

    timed_trajectory.getRobotTrajectoryMsg(
        plan.trajectory_);

    return true;
  }

  std::string planning_group_;
  std::string target_link_;

  std::atomic<bool> busy_{false};

  std::unique_ptr<
      moveit::planning_interface::MoveGroupInterface>
      move_group_;

  rclcpp_action::Server<MoveAction>::SharedPtr move_server_;
  rclcpp_action::Server<TreatAction>::SharedPtr treat_server_;

  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr
    cartesian_display_publisher_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MotionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}