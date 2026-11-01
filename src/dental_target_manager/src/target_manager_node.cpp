#include <memory>
#include <string>

#include "dental_interfaces/msg/dental_finding_array.hpp"
#include "dental_interfaces/msg/dental_target.hpp"
#include "rclcpp/rclcpp.hpp"

class TargetManagerNode : public rclcpp::Node {
 public:
  TargetManagerNode() : Node("target_manager") {
    base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_link");
    confidence_threshold_ = declare_parameter<double>("min_confidence", 0.75);

    targets_pub_ = create_publisher<dental_interfaces::msg::DentalTarget>(
        "/dental/targets/selected", rclcpp::QoS(10));
    findings_sub_ = create_subscription<dental_interfaces::msg::DentalFindingArray>(
        "/dental/perception/findings", rclcpp::QoS(10),
        [this](dental_interfaces::msg::DentalFindingArray::ConstSharedPtr msg) {
          // TODO(targets): validate frame, confidence, normal, geometry;
          // transform points AND normals through TF2 to base_frame_, select
          // reachable target; publish only after successful transformation.
          RCLCPP_DEBUG(get_logger(), "Received %zu measured findings in '%s'",
              msg->findings.size(), msg->header.frame_id.c_str());
        });
    RCLCPP_INFO(get_logger(),
        "Target manager scaffold ready; no target is selected until TF2 logic is implemented");
  }

 private:
  std::string base_frame_;
  double confidence_threshold_;
  rclcpp::Publisher<dental_interfaces::msg::DentalTarget>::SharedPtr targets_pub_;
  rclcpp::Subscription<dental_interfaces::msg::DentalFindingArray>::SharedPtr findings_sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TargetManagerNode>());
  rclcpp::shutdown();
  return 0;
}
