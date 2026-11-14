#include <atomic>
#include <memory>
#include <string>

#include "dental_interfaces/action/move_to_pose.hpp"
#include "dental_interfaces/action/run_cycle.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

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

  SupervisorNode() : Node("supervisor") {
    declare_parameter<bool>("allow_execution_requests", false);

    // Client used to communicate with the motion-planning node.
    motion_client_ = rclcpp_action::create_client<MoveAction>(
        this, "/dental/motion/move_to_pose");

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

          // Only one supervised motion request at a time.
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

    // Preserve the original top-level cycle interface.
    run_cycle_server_ = rclcpp_action::create_server<RunCycle>(
        this,
        "/dental/supervisor/run_cycle",
        [this](
            const rclcpp_action::GoalUUID &,
            std::shared_ptr<const RunCycle::Goal>) {
          RCLCPP_WARN(
              get_logger(),
              "RunCycle rejected: not implemented yet");
          return rclcpp_action::GoalResponse::REJECT;
        },
        [](const std::shared_ptr<RunCycleHandle>) {
          return rclcpp_action::CancelResponse::REJECT;
        },
        [](const std::shared_ptr<RunCycleHandle>) {});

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

  std::atomic<bool> busy_{false};

  rclcpp_action::Client<MoveAction>::SharedPtr motion_client_;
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
