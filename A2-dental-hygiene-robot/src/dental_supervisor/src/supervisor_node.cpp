#include <atomic>
#include <chrono>
#include <exception>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "dental_interfaces/action/change_tool.hpp"
#include "dental_interfaces/action/inspect_teeth.hpp"
#include "dental_interfaces/action/move_to_pose.hpp"
#include "dental_interfaces/action/run_cycle.hpp"
#include "dental_interfaces/action/treat_target.hpp"
#include "dental_interfaces/msg/dental_target.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;

class SupervisorNode : public rclcpp::Node {
 public:
  using MoveAction = dental_interfaces::action::MoveToPose;
  using MoveServerHandle =
      rclcpp_action::ServerGoalHandle<MoveAction>;
  using MoveClientHandle =
      rclcpp_action::ClientGoalHandle<MoveAction>;

  using RunCycle = dental_interfaces::action::RunCycle;
  using RunCycleHandle =
      rclcpp_action::ServerGoalHandle<RunCycle>;

  using Inspect = dental_interfaces::action::InspectTeeth;
  using TreatAction = dental_interfaces::action::TreatTarget;
  using ChangeTool = dental_interfaces::action::ChangeTool;
  using DentalTarget = dental_interfaces::msg::DentalTarget;

  SupervisorNode() : Node("supervisor") {
    declare_parameter<bool>("allow_execution_requests", false);

    // RunCycle settings.
    // TODO(david): confirm the tool name once tool_control defines its tools.
    tool_id_ = declare_parameter<std::string>("tool_id", "brush");
    // tool_control currently rejects every goal, so tool changes are opt-in.
    request_tool_change_ = declare_parameter<bool>("request_tool_change", false);
    // Upper bound on brush passes per cycle, so a deposit the brush cannot
    // remove ends the cycle instead of looping forever.
    max_treatments_ = declare_parameter<int>("max_treatments", 5);

    // Camera viewpoint used before every inspection. The default is the
    // 500 mm tool0-down hover already verified in WORKCELL_CONFIGURATION.md.
    // TODO(david): tune on robot so the wrist camera sees the whole jaw.
    move_to_inspection_pose_ = declare_parameter<bool>("move_to_inspection_pose", true);
    const auto pose_frame =
        declare_parameter<std::string>("inspection_pose_frame", "dental_model");
    const auto pose_xyz = declare_parameter<std::vector<double>>(
        "inspection_pose_xyz", std::vector<double>{0.0, 0.0, 0.5});
    const auto pose_quat = declare_parameter<std::vector<double>>(
        "inspection_pose_quat_xyzw", std::vector<double>{1.0, 0.0, 0.0, 0.0});
    if (pose_xyz.size() != 3 || pose_quat.size() != 4) {
      throw std::invalid_argument(
          "inspection_pose_xyz needs 3 values and inspection_pose_quat_xyzw needs 4");
    }
    inspection_pose_.header.frame_id = pose_frame;
    inspection_pose_.pose.position.x = pose_xyz[0];
    inspection_pose_.pose.position.y = pose_xyz[1];
    inspection_pose_.pose.position.z = pose_xyz[2];
    inspection_pose_.pose.orientation.x = pose_quat[0];
    inspection_pose_.pose.orientation.y = pose_quat[1];
    inspection_pose_.pose.orientation.z = pose_quat[2];
    inspection_pose_.pose.orientation.w = pose_quat[3];

    // Time limits for each child action of the cycle.
    move_timeout_s_ = declare_parameter<double>("move_timeout_s", 90.0);
    inspect_timeout_s_ = declare_parameter<double>("inspect_timeout_s", 15.0);
    target_timeout_s_ = declare_parameter<double>("target_timeout_s", 3.0);
    treat_timeout_s_ = declare_parameter<double>("treat_timeout_s", 180.0);
    tool_timeout_s_ = declare_parameter<double>("tool_timeout_s", 30.0);

    // Client used to communicate with the motion-planning node.
    motion_client_ = rclcpp_action::create_client<MoveAction>(
        this, "/dental/motion/move_to_pose");

    // Clients for the other stages of the cycle.
    inspect_client_ = rclcpp_action::create_client<Inspect>(
        this, "/dental/perception/inspect");
    treat_client_ = rclcpp_action::create_client<TreatAction>(
        this, "/dental/motion/treat_target");
    tool_client_ = rclcpp_action::create_client<ChangeTool>(
        this, "/dental/tools/change_tool");

    // The target manager answers each findings message with at most one
    // selected target carrying the same acquisition stamp.
    // TODO(david): a SelectTarget service would make "no valid target" an
    // explicit reply; the topic keeps dental_interfaces unchanged for now.
    target_sub_ = create_subscription<DentalTarget>(
        "/dental/targets/selected", rclcpp::QoS(10),
        [this](DentalTarget::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(target_mutex_);
          latest_target_ = msg;
        });

    // High-level motion requests enter through the supervisor.
    move_server_ = rclcpp_action::create_server<MoveAction>(
        this,
        "/dental/supervisor/move_to_pose",

        [this](
            const rclcpp_action::GoalUUID &,
            std::shared_ptr<const MoveAction::Goal> goal) {
          // Execution requires explicit launch permission.
          if (goal->execute &&
              !get_parameter("allow_execution_requests").as_bool()) {
            RCLCPP_WARN(
                get_logger(),
                "Supervisor rejected execution request: "
                "execution permission disabled");

            return rclcpp_action::GoalResponse::REJECT;
          }

          if (goal->target_pose.header.frame_id.empty()) {
            RCLCPP_WARN(
                get_logger(),
                "Supervisor rejected empty target frame");
            return rclcpp_action::GoalResponse::REJECT;
          }

          if (!motion_client_->action_server_is_ready()) {
            RCLCPP_WARN(
                get_logger(),
                "Motion action server is unavailable");
            return rclcpp_action::GoalResponse::REJECT;
          }

          // Only one supervised motion request or cycle at a time.
          if (busy_.exchange(true)) {
            RCLCPP_WARN(
                get_logger(),
                "Supervisor is already processing a motion");
            return rclcpp_action::GoalResponse::REJECT;
          }

          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },

        [](const std::shared_ptr<MoveServerHandle>) {
          // Cancellation will be added together with proper
          // downstream cancellation handling.
          return rclcpp_action::CancelResponse::REJECT;
        },

        [this](const std::shared_ptr<MoveServerHandle> handle) {
          forward_motion(handle);
        });

    // Top-level inspect -> select -> treat -> reinspect cycle.
    run_cycle_server_ = rclcpp_action::create_server<RunCycle>(
        this,
        "/dental/supervisor/run_cycle",

        [this](
            const rclcpp_action::GoalUUID &,
            std::shared_ptr<const RunCycle::Goal> goal) {
          // Perception checks the exact tooth list; this catches typos early.
          if (!goal->region_id.empty() &&
              goal->region_id.rfind("tooth_", 0) != 0) {
            RCLCPP_WARN(
                get_logger(),
                "RunCycle rejected: bad region_id '%s'",
                goal->region_id.c_str());
            return rclcpp_action::GoalResponse::REJECT;
          }

          std::string missing;
          if (!inspect_client_->action_server_is_ready()) {
            missing = "perception";
          } else if (!treat_client_->action_server_is_ready()) {
            missing = "motion treat_target";
          } else if (move_to_inspection_pose_ &&
                     !motion_client_->action_server_is_ready()) {
            missing = "motion move_to_pose";
          } else if (request_tool_change_ &&
                     !tool_client_->action_server_is_ready()) {
            missing = "tool_control";
          }
          if (!missing.empty()) {
            RCLCPP_WARN(
                get_logger(),
                "RunCycle rejected: %s action server unavailable",
                missing.c_str());
            return rclcpp_action::GoalResponse::REJECT;
          }

          if (busy_.exchange(true)) {
            RCLCPP_WARN(
                get_logger(),
                "RunCycle rejected: supervisor is busy");
            return rclcpp_action::GoalResponse::REJECT;
          }

          RCLCPP_INFO(
              get_logger(),
              "RunCycle accepted for '%s'",
              goal->region_id.empty() ? "all teeth" : goal->region_id.c_str());
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },

        // run_cycle() cancels the active child action and stops.
        [](const std::shared_ptr<RunCycleHandle>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },

        // A cycle lasts minutes and waits on other actions, so it runs in
        // its own thread to keep the executor free (Lecture 2).
        [this](const std::shared_ptr<RunCycleHandle> handle) {
          std::thread([this, handle]() { run_cycle(handle); }).detach();
        });

    RCLCPP_INFO(
        get_logger(),
        "Supervisor ready (execution requests %s)",
        get_parameter("allow_execution_requests").as_bool() ? "enabled" : "disabled");
  }

 private:
  void publish_phase(
      const std::shared_ptr<MoveServerHandle> &handle,
      const std::string &phase) {
    auto feedback = std::make_shared<MoveAction::Feedback>();
    feedback->phase = phase;
    handle->publish_feedback(feedback);
  }

  void abort_motion(
      const std::shared_ptr<MoveServerHandle> &handle,
      const std::string &reason) {
    auto result = std::make_shared<MoveAction::Result>();
    result->success = false;
    result->planned = false;
    result->executed = false;
    result->message = reason;

    RCLCPP_ERROR(get_logger(), "%s", reason.c_str());

    handle->abort(result);
    busy_.store(false);
  }

  void forward_motion(
      const std::shared_ptr<MoveServerHandle> &handle) {
    publish_phase(handle, "FORWARDING");

    RCLCPP_INFO(
        get_logger(),
        "Forwarding pose request to motion planner");

    auto options =
        rclcpp_action::Client<MoveAction>::SendGoalOptions();

    // Called when the motion node accepts or rejects the goal.
    options.goal_response_callback =
        [this, handle](MoveClientHandle::SharedPtr motion_handle) {
          if (!motion_handle) {
            abort_motion(
                handle,
                "Motion node rejected the forwarded goal");
            return;
          }

          RCLCPP_INFO(
              get_logger(),
              "Motion node accepted forwarded goal");
        };

    // Forward motion-node feedback to our original caller.
    options.feedback_callback =
        [handle](
            MoveClientHandle::SharedPtr,
            const std::shared_ptr<const MoveAction::Feedback>
                feedback) {
          auto forwarded =
              std::make_shared<MoveAction::Feedback>(*feedback);

          handle->publish_feedback(forwarded);
        };

    // Propagate the final planning result.
    options.result_callback =
        [this, handle](
            const MoveClientHandle::WrappedResult &response) {
          auto result = std::make_shared<MoveAction::Result>();

          if (response.result) {
            *result = *response.result;
          } else {
            result->message =
                "Motion node returned no result";
          }

          if (response.code == rclcpp_action::ResultCode::SUCCEEDED &&
              result->success) {
            RCLCPP_INFO(
                get_logger(),
                "Supervised motion planning succeeded");
            handle->succeed(result);
          } else {
            RCLCPP_ERROR(
                get_logger(),
                "Supervised motion planning failed: %s",
                result->message.c_str());
            handle->abort(result);
          }

          busy_.store(false);
        };

    try {
      // Non-blocking request: executor remains available
      // for feedback, responses and future callbacks.
      motion_client_->async_send_goal(
          *handle->get_goal(), options);

    } catch (const std::exception &e) {
      abort_motion(
          handle,
          std::string("Failed to forward motion request: ") +
              e.what());
    }
  }

  // ---- RunCycle helpers -----------------------------------------------------

  void publish_cycle_phase(
      const std::shared_ptr<RunCycleHandle> &handle,
      const std::string &phase,
      uint32_t treated_count) {
    auto feedback = std::make_shared<RunCycle::Feedback>();
    feedback->phase = phase;
    feedback->treated_count = treated_count;
    handle->publish_feedback(feedback);
    RCLCPP_INFO(
        get_logger(), "RunCycle: %s (treated %u)", phase.c_str(), treated_count);
  }

  // Sends a goal to a child action server and waits for its result from the
  // cycle thread. The executor keeps spinning on the main thread, so the
  // responses still arrive. Cancelling the cycle or running out of time
  // cancels the child goal as well.
  template <typename ActionT>
  bool call_action(
      const typename rclcpp_action::Client<ActionT>::SharedPtr &client,
      const std::string &name,
      const typename ActionT::Goal &goal,
      double timeout_s,
      const std::shared_ptr<RunCycleHandle> &cycle,
      typename ActionT::Result &result,
      std::string &reason) {
    auto goal_future = client->async_send_goal(goal);
    if (goal_future.wait_for(5s) != std::future_status::ready) {
      reason = name + " did not answer the goal request";
      return false;
    }
    const auto child = goal_future.get();
    if (!child) {
      reason = name + " rejected the goal";
      return false;
    }

    auto result_future = client->async_get_result(child);
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(timeout_s));
    while (result_future.wait_for(100ms) != std::future_status::ready) {
      if (cycle->is_canceling()) {
        client->async_cancel_goal(child);
        reason = "cycle cancelled during " + name;
        return false;
      }
      if (std::chrono::steady_clock::now() > deadline) {
        client->async_cancel_goal(child);
        reason = name + " timed out";
        return false;
      }
    }

    const auto wrapped = result_future.get();
    if (wrapped.result) {
      result = *wrapped.result;
    }
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || !result.success) {
      reason = name + " failed: " +
               (result.message.empty() ? std::string("no result message") : result.message);
      return false;
    }
    return true;
  }

  // Moves the camera to its viewpoint, then runs one inspection.
  bool inspect(
      const std::shared_ptr<RunCycleHandle> &handle,
      const std::string &region_id,
      const std::string &phase,
      uint32_t treated_count,
      dental_interfaces::msg::DentalFindingArray &findings,
      std::string &reason) {
    if (move_to_inspection_pose_) {
      publish_cycle_phase(handle, "MOVING_TO_INSPECTION_POSE", treated_count);
      MoveAction::Goal move;
      move.target_pose = inspection_pose_;
      move.execute = get_parameter("allow_execution_requests").as_bool();
      MoveAction::Result move_result;
      if (!call_action<MoveAction>(
              motion_client_, "move_to_pose", move, move_timeout_s_,
              handle, move_result, reason)) {
        return false;
      }
    }

    publish_cycle_phase(handle, phase, treated_count);
    {
      // A target left over from an earlier inspection must not be reused.
      std::lock_guard<std::mutex> lock(target_mutex_);
      latest_target_.reset();
    }
    Inspect::Goal goal;
    goal.region_id = region_id;
    Inspect::Result inspect_result;
    if (!call_action<Inspect>(
            inspect_client_, "inspect", goal, inspect_timeout_s_,
            handle, inspect_result, reason)) {
      return false;
    }
    findings = inspect_result.findings;
    RCLCPP_INFO(
        get_logger(), "RunCycle: %zu issue(s) found", findings.findings.size());
    return true;
  }

  // Waits for the target manager's selection for the given inspection.
  bool wait_for_target(
      const std::shared_ptr<RunCycleHandle> &handle,
      const builtin_interfaces::msg::Time &inspection_stamp,
      DentalTarget &target,
      std::string &reason) {
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(target_timeout_s_));
    while (std::chrono::steady_clock::now() < deadline) {
      if (handle->is_canceling()) {
        reason = "cycle cancelled while selecting a target";
        return false;
      }
      {
        std::lock_guard<std::mutex> lock(target_mutex_);
        if (latest_target_ &&
            rclcpp::Time(latest_target_->header.stamp) == rclcpp::Time(inspection_stamp)) {
          target = *latest_target_;
          return true;
        }
      }
      std::this_thread::sleep_for(50ms);
    }
    reason = "target manager selected no valid target (all findings rejected or "
             "target_manager not running)";
    return false;
  }

  // Ends an unfinished cycle as cancelled or aborted.
  void end_cycle(
      const std::shared_ptr<RunCycleHandle> &handle,
      uint32_t treated_count,
      const std::string &reason) {
    auto result = std::make_shared<RunCycle::Result>();
    result->success = false;
    result->treated_count = treated_count;
    result->message = reason;
    if (handle->is_canceling()) {
      RCLCPP_INFO(get_logger(), "RunCycle cancelled: %s", reason.c_str());
      handle->canceled(result);
    } else {
      RCLCPP_ERROR(get_logger(), "RunCycle aborted: %s", reason.c_str());
      handle->abort(result);
    }
  }

  // ---- RunCycle (closed loop) -----------------------------------------------
  // inspect -> select -> treat -> reinspect, repeated until the region is
  // clean or max_treatments is reached. Each reinspection measures the jaw
  // afresh, so a moved jaw or a deposit that survived brushing produces a new
  // target rather than a repeat of the old one.
  void run_cycle(const std::shared_ptr<RunCycleHandle> handle) {
    struct BusyGuard {
      std::atomic<bool> &busy;
      ~BusyGuard() { busy.store(false); }
    } guard{busy_};

    const std::string region_id = handle->get_goal()->region_id;
    const bool execution_allowed = get_parameter("allow_execution_requests").as_bool();
    uint32_t treated = 0;
    std::string reason;

    try {
      if (request_tool_change_) {
        publish_cycle_phase(handle, "CHANGING_TOOL", treated);
        ChangeTool::Goal tool_goal;
        tool_goal.tool_id = tool_id_;
        ChangeTool::Result tool_result;
        if (!call_action<ChangeTool>(
                tool_client_, "change_tool", tool_goal, tool_timeout_s_,
                handle, tool_result, reason)) {
          end_cycle(handle, treated, reason);
          return;
        }
      }

      dental_interfaces::msg::DentalFindingArray findings;
      if (!inspect(handle, region_id, "INSPECTING", treated, findings, reason)) {
        end_cycle(handle, treated, reason);
        return;
      }

      while (!findings.findings.empty()) {
        if (treated >= static_cast<uint32_t>(max_treatments_)) {
          end_cycle(
              handle, treated,
              "Stopped after " + std::to_string(treated) + " treatment(s); " +
                  std::to_string(findings.findings.size()) + " issue(s) remain");
          return;
        }

        publish_cycle_phase(handle, "SELECTING_TARGET", treated);
        DentalTarget target;
        if (!wait_for_target(handle, findings.header.stamp, target, reason)) {
          end_cycle(handle, treated, reason);
          return;
        }

        publish_cycle_phase(handle, "TREATING", treated);
        TreatAction::Goal treat_goal;
        treat_goal.target = target;
        treat_goal.tool_id = tool_id_;
        TreatAction::Result treat_result;
        if (!call_action<TreatAction>(
                treat_client_, "treat_target", treat_goal, treat_timeout_s_,
                handle, treat_result, reason)) {
          end_cycle(handle, treated, reason);
          return;
        }

        // With execution disabled the treatment was only planned, so the
        // deposit is still there. Stop after one pass instead of re-planning
        // the same target until max_treatments.
        if (!execution_allowed) {
          auto result = std::make_shared<RunCycle::Result>();
          result->success = true;
          result->treated_count = 0;
          result->message =
              "Dry run complete: treatment planned for finding " +
              std::to_string(target.finding.id) +
              (target.finding.tooth_id.empty() ? "" : " on " + target.finding.tooth_id) +
              " (execution disabled)";
          RCLCPP_INFO(get_logger(), "RunCycle: %s", result->message.c_str());
          handle->succeed(result);
          return;
        }

        ++treated;
        if (!inspect(handle, region_id, "REINSPECTING", treated, findings, reason)) {
          end_cycle(handle, treated, reason);
          return;
        }
      }

      auto result = std::make_shared<RunCycle::Result>();
      result->success = true;
      result->treated_count = treated;
      result->message = treated == 0
          ? "No issues found; nothing to treat"
          : "Region clean after " + std::to_string(treated) + " treatment(s)";
      RCLCPP_INFO(get_logger(), "RunCycle succeeded: %s", result->message.c_str());
      handle->succeed(result);

    } catch (const std::exception &e) {
      if (rclcpp::ok()) {
        end_cycle(handle, treated, std::string("RunCycle error: ") + e.what());
      }
    }
  }

  std::atomic<bool> busy_{false};

  std::string tool_id_;
  bool request_tool_change_;
  int max_treatments_;
  bool move_to_inspection_pose_;
  geometry_msgs::msg::PoseStamped inspection_pose_;
  double move_timeout_s_;
  double inspect_timeout_s_;
  double target_timeout_s_;
  double treat_timeout_s_;
  double tool_timeout_s_;

  std::mutex target_mutex_;
  DentalTarget::ConstSharedPtr latest_target_;

  rclcpp_action::Client<MoveAction>::SharedPtr motion_client_;
  rclcpp_action::Client<Inspect>::SharedPtr inspect_client_;
  rclcpp_action::Client<TreatAction>::SharedPtr treat_client_;
  rclcpp_action::Client<ChangeTool>::SharedPtr tool_client_;
  rclcpp::Subscription<DentalTarget>::SharedPtr target_sub_;
  rclcpp_action::Server<MoveAction>::SharedPtr move_server_;
  rclcpp_action::Server<RunCycle>::SharedPtr run_cycle_server_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<SupervisorNode>();
  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
