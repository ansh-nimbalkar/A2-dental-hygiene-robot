#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include "dental_interfaces/action/change_tool.hpp"
#include "dental_interfaces/action/run_cycle.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

class SupervisorNode : public rclcpp::Node {
 public:
  using RunAction = dental_interfaces::action::RunCycle;
  using RunGoalHandle = rclcpp_action::ServerGoalHandle<RunAction>;
  using ToolAction = dental_interfaces::action::ChangeTool;

  SupervisorNode() : Node("supervisor") {
    tool_client_ =
        rclcpp_action::create_client<ToolAction>(this, "/dental/motion/change_tool");

    server_ = rclcpp_action::create_server<RunAction>(
        this, "/dental/supervisor/run_cycle",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const RunAction::Goal>) {
          RCLCPP_INFO(get_logger(), "RunCycle goal accepted.");
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<RunGoalHandle>) {
          RCLCPP_INFO(get_logger(), "RunCycle cancel requested.");
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<RunGoalHandle> goal_handle) {
          std::thread{std::bind(&SupervisorNode::executeCycle, this, std::placeholders::_1),
                      goal_handle}
              .detach();
        });

    RCLCPP_INFO(get_logger(), "supervisor node started");
  }

 private:
  rclcpp_action::Server<RunAction>::SharedPtr server_;
  rclcpp_action::Client<ToolAction>::SharedPtr tool_client_;

  bool callChangeTool(const std::string & tool_id) {
    if (!tool_client_->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_ERROR(get_logger(), "motion_node /dental/motion/change_tool not available.");
      return false;
    }

    auto goal_msg = ToolAction::Goal();
    goal_msg.tool_id = tool_id;

    auto send_future = tool_client_->async_send_goal(goal_msg);
    if (send_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_ERROR(get_logger(), "Timed out sending ChangeTool goal.");
      return false;
    }

    auto goal_handle = send_future.get();
    if (!goal_handle) {
      RCLCPP_ERROR(get_logger(), "ChangeTool goal was rejected by motion_node.");
      return false;
    }

    auto result_future = tool_client_->async_get_result(goal_handle);
    if (result_future.wait_for(std::chrono::seconds(60)) != std::future_status::ready) {
      RCLCPP_ERROR(get_logger(), "Timed out waiting for ChangeTool result.");
      return false;
    }

    auto wrapped_result = result_future.get();
    return wrapped_result.code == rclcpp_action::ResultCode::SUCCEEDED &&
           wrapped_result.result->success;
  }

  void executeCycle(const std::shared_ptr<RunGoalHandle> goal_handle) {
    auto result = std::make_shared<RunAction::Result>();

    // Step 1: Pick up the brush from the dock
    RCLCPP_INFO(get_logger(), "Step 1: Picking up brush...");
    if (!callChangeTool("brush")) {
      result->success = false;
      result->message = "Failed to pick up brush from dock.";
      goal_handle->abort(result);
      return;
    }

    // Step 2: Clean teeth (wire InspectTeeth & TreatTarget calls here)
    RCLCPP_INFO(get_logger(), "Step 2: Cleaning sequence ready.");

    // Step 3: Return the brush to the dock
    RCLCPP_INFO(get_logger(), "Step 3: Returning brush to dock...");
    if (!callChangeTool("none")) {
      result->success = false;
      result->message = "Failed to return brush to dock.";
      goal_handle->abort(result);
      return;
    }

    result->success = true;
    result->message = "Full dental cycle completed successfully.";
    goal_handle->succeed(result);
  }
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);

  rclcpp::executors::MultiThreadedExecutor executor;
  auto node = std::make_shared<SupervisorNode>();

  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}