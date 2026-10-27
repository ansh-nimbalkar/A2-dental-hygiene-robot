#include <memory>
#include <string>

#include "dental_interfaces/action/run_cycle.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

class SupervisorNode : public rclcpp::Node {
 public:
  using Action = dental_interfaces::action::RunCycle;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;

  SupervisorNode() : Node("supervisor") {
    // Safety: accept no goals until the real implementation is present.
    server_ = rclcpp_action::create_server<Action>(
        this, "/dental/supervisor/run_cycle",
        [this](const rclcpp_action::GoalUUID &,
               std::shared_ptr<const Action::Goal>) {
          RCLCPP_WARN(get_logger(), "RunCycle rejected: implementation not installed");
          return rclcpp_action::GoalResponse::REJECT;
        },
        [](const std::shared_ptr<GoalHandle>) {
          return rclcpp_action::CancelResponse::REJECT;
        },
        [](const std::shared_ptr<GoalHandle>) {});
    RCLCPP_INFO(get_logger(), "supervisor interface scaffold started");
  }

 private:
  rclcpp_action::Server<Action>::SharedPtr server_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SupervisorNode>());
  rclcpp::shutdown();
  return 0;
}
