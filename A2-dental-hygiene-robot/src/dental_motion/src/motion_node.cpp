#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <memory>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include "moveit_msgs/msg/display_trajectory.hpp"
#include "moveit_msgs/srv/get_position_ik.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"

#include "controller_manager_msgs/srv/list_hardware_components.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"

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
          "planner_id", "RRTConnectkConfigDefault");
    }
    if (!has_parameter("planning_mode")) {
      declare_parameter<std::string>("planning_mode", "ompl");
    }

    // TreatTarget tuning values. All are first guesses for the EE_v7 brush.
    // Distance from target_link (tool0) along its +Z axis to the brush tip,
    // from the 28 mm provisional mount plus the CAD tool part at ~120 mm.
    // TODO(david): tune on robot.
    if (!has_parameter("treat_tcp_offset_m")) {
      declare_parameter<double>("treat_tcp_offset_m", 0.15);
    }
    // Stand-off along the surface normal where the OMPL approach ends.
    // TODO(david): tune on robot.
    if (!has_parameter("treat_approach_distance_m")) {
      declare_parameter<double>("treat_approach_distance_m", 0.05);
    }
    // There is no force control, so brushing force is set by how far past
    // the measured surface the tip is driven. TODO(david): tune on robot.
    if (!has_parameter("treat_press_depth_m")) {
      declare_parameter<double>("treat_press_depth_m", 0.002);
    }
    // Stroke length along the surface. TODO(david): tune on robot.
    if (!has_parameter("treat_stroke_length_m")) {
      declare_parameter<double>("treat_stroke_length_m", 0.010);
    }
    // Number of back-and-forth strokes. TODO(david): tune on robot.
    if (!has_parameter("treat_stroke_count")) {
      declare_parameter<int>("treat_stroke_count", 3);
    }
    // Speed of the press, stroke and retract segments as fractions of the
    // joint limits. TODO(david): tune on robot.
    if (!has_parameter("treat_velocity_scale")) {
      declare_parameter<double>("treat_velocity_scale", 0.03);
    }
    if (!has_parameter("treat_acceleration_scale")) {
      declare_parameter<double>("treat_acceleration_scale", 0.03);
    }
    // Raw per-joint excursion allowed in any treatment segment on the real
    // robot; matches the 0.35 rad commissioning guard used for MoveToPose.
    // The approach from the inspection pose will likely exceed it.
    // TODO(david): tune on robot after supervised fake/real trials.
    if (!has_parameter("treat_max_joint_excursion_rad")) {
      declare_parameter<double>("treat_max_joint_excursion_rad", 0.35);
    }
    // The brush must touch the jaw, so the contact segments cannot pass a
    // collision check against jaw_model. Approach planning is always checked.
    // TODO(david): replace with an allowed-collision entry for the brush and
    // jaw only, then set this to true.
    if (!has_parameter("treat_contact_collision_check")) {
      declare_parameter<bool>("treat_contact_collision_check", false);
    }
    // TODO(david): match the tool names defined by dental_tool_control.
    if (!has_parameter("treat_known_tools")) {
      declare_parameter<std::vector<std::string>>(
          "treat_known_tools", std::vector<std::string>{"brush"});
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

    // Brushing motion for one selected target: approach, press, stroke,
    // retract. Shares the busy flag, so only one planning request runs.
    treat_server_ = rclcpp_action::create_server<TreatAction>(
        this,
        "/dental/motion/treat_target",

        [this](
            const rclcpp_action::GoalUUID &,
            std::shared_ptr<const TreatAction::Goal> goal) {
          const auto tools =
              get_parameter("treat_known_tools").as_string_array();
          if (std::find(tools.begin(), tools.end(), goal->tool_id) ==
              tools.end()) {
            RCLCPP_WARN(
                get_logger(),
                "TreatTarget rejected: unknown tool '%s'",
                goal->tool_id.c_str());
            return rclcpp_action::GoalResponse::REJECT;
          }

          if (!valid_target(goal->target)) {
            RCLCPP_WARN(
                get_logger(),
                "TreatTarget rejected: invalid target frame, position or normal");
            return rclcpp_action::GoalResponse::REJECT;
          }

          if (busy_.exchange(true)) {
            RCLCPP_WARN(get_logger(), "TreatTarget rejected: planner busy");
            return rclcpp_action::GoalResponse::REJECT;
          }

          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },

        // Honoured while planning. Once execution starts the short contact
        // segments run to the retract so the brush is not left on the tooth.
        [](const std::shared_ptr<TreatGoalHandle>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },

        [this](const std::shared_ptr<TreatGoalHandle> goal_handle) {
          auto self =
              std::static_pointer_cast<MotionNode>(shared_from_this());

          std::thread([self, goal_handle]() {
            self->treat_target(goal_handle);
          }).detach();
        });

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

  // Initialise MoveIt on the first request, after the node's
  // executor is running. Reuse the interface for later requests.
  void init_move_group() {
    if (move_group_) {
      return;
    }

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

  bool set_seeded_joint_target(
      const geometry_msgs::msg::PoseStamped &target, std::string &reason) {
    const auto state = move_group_->getCurrentState(2.0);
    if (!state) {
      reason = "Current robot state unavailable for IK";
      return false;
    }
    // Use the same snapshot for the IK seed and the planning start state.
    // Resolve workcell/tooth frames in MoveIt's scene, and require an exact,
    // collision-free IK solution before fixing the joint-space endpoint.
    move_group_->setStartState(*state);
    using IK = moveit_msgs::srv::GetPositionIK;
    auto client = create_client<IK>("/compute_ik");
    if (!client->wait_for_service(std::chrono::seconds(2))) {
      reason = "MoveIt IK service unavailable";
      return false;
    }
    auto request = std::make_shared<IK::Request>();
    auto &ik = request->ik_request;
    ik.group_name = planning_group_;
    ik.ik_link_name = target_link_;
    ik.pose_stamped = target;
    ik.avoid_collisions = true;
    // This Humble IK service reads timeout.sec; fractional seconds are ignored.
    ik.timeout.sec = 1;
    const auto *group = state->getJointModelGroup(planning_group_);
    std::vector<double> start_positions;
    state->copyJointGroupPositions(group, start_positions);
    std::vector<double> best_positions;
    double best_cost = std::numeric_limits<double>::infinity();
    // Prefer solutions within 1.75 rad (~100 degrees) of every start joint.
    // This is an IK search preference, not a trajectory or execution limit.
    // Search the full joint limits only if the nearby search finds no solution.
    for (const bool prefer_nearby : {true, false}) {
      ik.constraints.joint_constraints.clear();
      if (prefer_nearby) {
        for (std::size_t i = 0; i < start_positions.size(); ++i) {
          moveit_msgs::msg::JointConstraint constraint;
          constraint.joint_name = group->getVariableNames()[i];
          constraint.position = start_positions[i];
          constraint.tolerance_above = 1.75;
          constraint.tolerance_below = 1.75;
          constraint.weight = 1.0;
          ik.constraints.joint_constraints.push_back(constraint);
        }
      }
      // The fake driver's straight-elbow initial pose is singular. Small seed
      // perturbations expose nearby branches without changing the actual start.
      for (const double offset : {0.0, 0.05, -0.05}) {
        moveit::core::RobotState seed(*state);
        auto seed_positions = start_positions;
        for (auto &position : seed_positions) {
          position += offset;
        }
        seed.setJointGroupPositions(group, seed_positions);
        seed.enforceBounds(group);
        moveit::core::robotStateToRobotStateMsg(seed, ik.robot_state);
        auto future = client->async_send_request(request);
        if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
          client->remove_pending_request(future);
          reason = "MoveIt IK query timed out";
          return false;
        }
        const auto response = future.get();
        if (response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
          reason = "MoveIt IK failed (code " +
                   std::to_string(response->error_code.val) + ")";
          if (response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION) {
            return false;
          }
          continue;
        }
        moveit::core::RobotState candidate(*state);
        moveit::core::robotStateMsgToRobotState(response->solution, candidate);
        if (!candidate.satisfiesBounds(group)) {
          continue;
        }
        std::vector<double> positions;
        candidate.copyJointGroupPositions(group, positions);
        const auto &variables = group->getVariableNames();
        constexpr double full_turn = 2.0 * 3.141592653589793;
        for (std::size_t i = 0; i < positions.size(); ++i) {
          const auto *joint = state->getRobotModel()->getJointOfVariable(variables[i]);
          if (joint->getType() != moveit::core::JointModel::REVOLUTE) {
            continue;
          }
          const auto &bounds = joint->getVariableBounds(variables[i]);
          double nearest = start_positions[i] +
                           std::remainder(positions[i] - start_positions[i], full_turn);
          if (bounds.position_bounded_) {
            if (nearest < bounds.min_position_) {
              nearest += full_turn;
            } else if (nearest > bounds.max_position_) {
              nearest -= full_turn;
            }
          }
          if (!bounds.position_bounded_ ||
              (nearest >= bounds.min_position_ && nearest <= bounds.max_position_)) {
            positions[i] = nearest;
          }
        }
        // Equivalent revolute-joint goals have identical geometry. Choose their
        // closest in-bounds representation BEFORE planning; never wrap a planned
        // trajectory or the raw-angle execution guard to disguise a revolution.
        candidate.setJointGroupPositions(group, positions);
        if (!candidate.satisfiesBounds(group)) {
          continue;
        }
        double cost = 0.0;
        for (std::size_t i = 0; i < positions.size(); ++i) {
          // Score raw angles: a full revolution must remain expensive.
          const double delta = positions[i] - start_positions[i];
          cost += delta * delta;
        }
        if (cost < best_cost) {
          best_cost = cost;
          best_positions = std::move(positions);
        }
      }
      if (!best_positions.empty()) {
        break;
      }
    }
    if (best_positions.empty()) {
      if (reason.empty()) {
        reason = "No valid IK joint target";
      }
      return false;
    }
    if (!move_group_->setJointValueTarget(best_positions)) {
      reason = "MoveIt rejected the IK joint target";
      return false;
    }
    return true;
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

    // Both modes require the integrated workcell, including safety boundaries.
    // Bound the reply wait just as the workcell loader does at startup.
    using Scene = moveit_msgs::srv::GetPlanningScene;
    auto scene_client = create_client<Scene>("/get_planning_scene");
    if (!scene_client->wait_for_service(std::chrono::seconds(2))) {
      reason = "Planning scene service unavailable";
      return false;
    }
    auto scene_request = std::make_shared<Scene::Request>();
    scene_request->components.components =
        moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES;
    auto scene_future = scene_client->async_send_request(scene_request);
    if (scene_future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
      scene_client->remove_pending_request(scene_future);
      reason = "Planning scene query timed out";
      return false;
    }
    const auto scene_response = scene_future.get();
    for (const auto &required : {"tabletop", "jaw_model", "tool_rack",
                                  "rear_safety_plane", "right_safety_plane"}) {
      const auto &objects = scene_response->scene.world.collision_objects;
      if (std::none_of(objects.begin(), objects.end(), [&](const auto &object) {
            return object.id == required;
          })) {
        reason = std::string("Required workcell object missing: ") + required;
        return false;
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

      init_move_group();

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
        if (set_seeded_joint_target(target, planning_error)) {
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

  // ---- TreatTarget ----------------------------------------------------------

  using Plan = moveit::planning_interface::MoveGroupInterface::Plan;

  static bool valid_target(const dental_interfaces::msg::DentalTarget &target) {
    const auto &p = target.finding.position;
    const auto &n = target.finding.surface_normal;
    const double values[] = {p.x, p.y, p.z, n.x, n.y, n.z};

    for (const double value : values) {
      if (!std::isfinite(value)) {
        return false;
      }
    }

    const double length = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
    return !target.header.frame_id.empty() && std::abs(length - 1.0) <= 0.05;
  }

  void publish_treat_phase(
      const std::shared_ptr<TreatGoalHandle> &goal_handle,
      const std::string &phase) {
    auto feedback = std::make_shared<TreatAction::Feedback>();
    feedback->phase = phase;
    goal_handle->publish_feedback(feedback);
  }

  bool execution_permitted() {
    const auto mode = get_parameter("robot_mode").as_string();
    return mode == "fake"
        ? get_parameter("allow_fake_execution").as_bool()
        : get_parameter("allow_real_execution").as_bool();
  }

  // Robot state at the last waypoint of a plan; the next segment starts here.
  static moveit::core::RobotState end_state(
      const moveit::core::RobotState &start, const Plan &plan) {
    moveit::core::RobotState end(start);
    const auto &trajectory = plan.trajectory_.joint_trajectory;
    end.setVariablePositions(
        trajectory.joint_names, trajectory.points.back().positions);
    end.update();
    return end;
  }

  // Straight-line target_link segment through the waypoints from a given
  // start state, timed with the treatment scales. Same rules as
  // build_cartesian_plan: 2 mm steps and only complete paths are accepted.
  bool plan_treat_segment(
      const moveit::core::RobotState &start,
      const std::string &frame,
      const std::vector<geometry_msgs::msg::Pose> &waypoints,
      bool avoid_collisions,
      Plan &plan,
      std::string &reason) {
    move_group_->setStartState(start);
    move_group_->setPoseReferenceFrame(frame);

    moveit_msgs::msg::RobotTrajectory raw_trajectory;
    const double fraction = move_group_->computeCartesianPath(
        waypoints, 0.002, 1.5, raw_trajectory, avoid_collisions);

    if (!std::isfinite(fraction) || fraction < 0.99999) {
      reason = "path incomplete (" + std::to_string(fraction * 100.0) + "%)";
      return false;
    }
    if (raw_trajectory.joint_trajectory.points.size() < 2) {
      reason = "path has too few waypoints";
      return false;
    }

    robot_trajectory::RobotTrajectory timed_trajectory(
        move_group_->getRobotModel(), move_group_->getName());
    timed_trajectory.setRobotTrajectoryMsg(start, raw_trajectory);

    trajectory_processing::TimeOptimalTrajectoryGeneration timing;
    if (!timing.computeTimeStamps(
            timed_trajectory,
            get_parameter("treat_velocity_scale").as_double(),
            get_parameter("treat_acceleration_scale").as_double())) {
      reason = "timing failed";
      return false;
    }

    moveit::core::robotStateToRobotStateMsg(start, plan.start_state_);
    timed_trajectory.getRobotTrajectoryMsg(plan.trajectory_);
    return true;
  }

  // Approach (OMPL) -> press (Cartesian) -> strokes (Cartesian) -> retract
  // (Cartesian). Every segment is planned before anything moves, so a
  // planning failure never leaves the brush on the tooth.
  void treat_target(const std::shared_ptr<TreatGoalHandle> goal_handle) {
    struct BusyGuard {
      std::atomic<bool> &busy;
      ~BusyGuard() { busy.store(false); }
    } guard{busy_};

    auto result = std::make_shared<TreatAction::Result>();

    // Ends the goal as cancelled or aborted.
    auto fail = [&](const std::string &reason) {
      result->success = false;
      result->message = reason;
      RCLCPP_WARN(get_logger(), "TreatTarget: %s", reason.c_str());
      if (goal_handle->is_canceling()) {
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);
      }
    };

    try {
      publish_treat_phase(goal_handle, "VALIDATING");
      init_move_group();

      const double tcp_offset = get_parameter("treat_tcp_offset_m").as_double();
      const double approach_distance =
          get_parameter("treat_approach_distance_m").as_double();
      const double press_depth = get_parameter("treat_press_depth_m").as_double();
      const double stroke_length = get_parameter("treat_stroke_length_m").as_double();
      const int stroke_count =
          static_cast<int>(get_parameter("treat_stroke_count").as_int());
      const bool contact_collisions =
          get_parameter("treat_contact_collision_check").as_bool();

      // Hard limits so a mistyped value cannot drive the brush into the jaw.
      if (tcp_offset <= 0.0 || approach_distance < 0.01 ||
          press_depth < 0.0 || press_depth > 0.005 ||
          stroke_length <= 0.0 || stroke_length > 0.03 ||
          stroke_count < 1 || stroke_count > 10) {
        fail("Treatment parameters outside safe limits");
        return;
      }

      const auto goal = goal_handle->get_goal();
      const auto &target = goal->target;
      const std::string &frame = target.header.frame_id;
      const auto &p = target.finding.position;
      const auto &n = target.finding.surface_normal;

      // Brush orientation: tool +Z (the brush axis) points into the surface.
      // Tool +X, the stroke direction, is the frame's X axis projected onto
      // the surface, or Y when the normal is nearly along X. For an upward
      // crown this matches the verified hover orientation (x=1, w=0).
      // TODO(david): align strokes with the tooth tangent (tooth_xx +X) if
      // that cleans better, and confirm the bristles face along tool0 +Z.
      const Eigen::Vector3d point(p.x, p.y, p.z);
      const Eigen::Vector3d normal = Eigen::Vector3d(n.x, n.y, n.z).normalized();
      const Eigen::Vector3d tool_z = -normal;
      Eigen::Vector3d reference = Eigen::Vector3d::UnitX();
      if (std::abs(reference.dot(tool_z)) > 0.9) {
        reference = Eigen::Vector3d::UnitY();
      }
      const Eigen::Vector3d tool_x =
          (reference - reference.dot(tool_z) * tool_z).normalized();
      const Eigen::Vector3d tool_y = tool_z.cross(tool_x);
      Eigen::Matrix3d rotation;
      rotation.col(0) = tool_x;
      rotation.col(1) = tool_y;
      rotation.col(2) = tool_z;
      const Eigen::Quaterniond orientation(rotation);

      // target_link pose that puts the brush tip at a given point.
      auto flange_pose = [&](const Eigen::Vector3d &tip) {
        const Eigen::Vector3d flange = tip - tcp_offset * tool_z;
        geometry_msgs::msg::Pose pose;
        pose.position.x = flange.x();
        pose.position.y = flange.y();
        pose.position.z = flange.z();
        pose.orientation.x = orientation.x();
        pose.orientation.y = orientation.y();
        pose.orientation.z = orientation.z();
        pose.orientation.w = orientation.w();
        return pose;
      };

      const Eigen::Vector3d approach_tip = point + approach_distance * normal;
      const Eigen::Vector3d contact_tip = point - press_depth * normal;
      const auto approach_pose = flange_pose(approach_tip);
      const auto contact_pose = flange_pose(contact_tip);

      std::vector<geometry_msgs::msg::Pose> strokes;
      for (int i = 0; i < stroke_count; ++i) {
        strokes.push_back(flange_pose(contact_tip + 0.5 * stroke_length * tool_x));
        strokes.push_back(flange_pose(contact_tip - 0.5 * stroke_length * tool_x));
      }
      strokes.push_back(contact_pose);

      // 1. Approach: collision-checked OMPL plan to the stand-off pose.
      publish_treat_phase(goal_handle, "PLANNING_APPROACH");
      const auto current_state = move_group_->getCurrentState(2.0);
      if (!current_state) {
        fail("Current robot state unavailable");
        return;
      }
      move_group_->setPlannerId(get_parameter("planner_id").as_string());

      geometry_msgs::msg::PoseStamped approach_target;
      approach_target.header.frame_id = frame;
      approach_target.pose = approach_pose;

      std::string reason;
      Plan approach_plan;
      if (!set_seeded_joint_target(approach_target, reason)) {
        fail("Approach: " + reason);
        return;
      }
      if (move_group_->plan(approach_plan) != moveit::core::MoveItErrorCode::SUCCESS) {
        fail("Approach: OMPL planning failed");
        return;
      }

      // 2. Contact segments, each starting where the previous one ends.
      publish_treat_phase(goal_handle, "PLANNING_CONTACT");
      if (!move_group_->setEndEffectorLink(target_link_)) {
        fail("Invalid Cartesian end-effector link: " + target_link_);
        return;
      }

      Plan press_plan, stroke_plan, retract_plan;
      const auto at_approach = end_state(*current_state, approach_plan);
      if (!plan_treat_segment(at_approach, frame, {contact_pose},
                              contact_collisions, press_plan, reason)) {
        fail("Press: " + reason);
        return;
      }
      const auto at_contact = end_state(at_approach, press_plan);
      if (!plan_treat_segment(at_contact, frame, strokes,
                              contact_collisions, stroke_plan, reason)) {
        fail("Strokes: " + reason);
        return;
      }
      const auto after_strokes = end_state(at_contact, stroke_plan);
      if (!plan_treat_segment(after_strokes, frame, {approach_pose},
                              contact_collisions, retract_plan, reason)) {
        fail("Retract: " + reason);
        return;
      }

      const std::vector<std::pair<std::string, const Plan *>> segments{
          {"APPROACH", &approach_plan},
          {"PRESS", &press_plan},
          {"STROKES", &stroke_plan},
          {"RETRACT", &retract_plan}};

      // Same commissioning guard as MoveToPose on the real robot.
      if (get_parameter("robot_mode").as_string() == "real") {
        const double max_excursion =
            get_parameter("treat_max_joint_excursion_rad").as_double();
        for (const auto &[name, plan] : segments) {
          if (!trajectory_within_joint_limit(*plan, max_excursion, reason)) {
            fail(name + " rejected: " + reason);
            return;
          }
        }
      }

      // Show the whole treatment in RViz before anything moves.
      moveit_msgs::msg::DisplayTrajectory display;
      display.model_id = move_group_->getRobotModel()->getName();
      display.trajectory_start = approach_plan.start_state_;
      for (const auto &[name, plan] : segments) {
        display.trajectory.push_back(plan->trajectory_);
      }
      cartesian_display_publisher_->publish(display);

      if (goal_handle->is_canceling()) {
        fail("Cancelled before execution");
        return;
      }

      // With execution disabled the plan itself is the result (dry run).
      if (!execution_permitted()) {
        result->success = true;
        result->message = "Treatment planned (execution disabled)";
        RCLCPP_INFO(get_logger(), "%s", result->message.c_str());
        goal_handle->succeed(result);
        return;
      }

      if (!execution_ready(reason)) {
        fail("Execution blocked: " + reason);
        return;
      }

      // 3. Execute in order. A cancel is honoured at the stand-off pose;
      //    after that the remaining segments run so the brush ends retracted.
      for (const auto &[name, plan] : segments) {
        publish_treat_phase(goal_handle, "EXECUTING_" + name);
        if (!static_cast<bool>(move_group_->execute(*plan))) {
          fail(name + " execution failed");
          return;
        }
        if (name == "APPROACH" && goal_handle->is_canceling()) {
          fail("Cancelled at the approach pose");
          return;
        }
      }

      result->success = true;
      result->message =
          "Treatment executed (" + std::to_string(stroke_count) + " strokes)";
      RCLCPP_INFO(get_logger(), "%s", result->message.c_str());
      goal_handle->succeed(result);

    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_logger(), "Treatment error: %s", e.what());
      if (rclcpp::ok()) {
        fail(e.what());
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
