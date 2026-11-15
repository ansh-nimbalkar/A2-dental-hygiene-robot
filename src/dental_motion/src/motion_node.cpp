#include <memory>
#include <string>
#include <stdexcept>
#include <thread>
#include <vector>

// Custom Interfaces
#include "dental_interfaces/action/treat_target.hpp"

// ROS 2 Core
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

// MoveIt 2 Headers
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>

class MotionNode : public rclcpp::Node {
 public:
  using Action = dental_interfaces::action::TreatTarget;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;

  MotionNode() : Node("motion", rclcpp::NodeOptions().use_intra_process_comms(true)) {
    const auto mode = declare_parameter<std::string>("robot_mode", "fake");
    if (mode != "fake" && mode != "real") {
      throw std::invalid_argument("robot_mode must be fake or real");
    }
    RCLCPP_INFO(get_logger(), "Robot mode: %s", mode.c_str());

    base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_link");
    planning_group_ = declare_parameter<std::string>("planning_group", "ur_manipulator");

    // 1. Initialize safety boundaries at startup
    applySafetyPlanes();

    // 2. Setup the Action Server to handle TreatTarget requests
    server_ = rclcpp_action::create_server<Action>(
        this, "/dental/motion/treat_target",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal>) {
          RCLCPP_INFO(get_logger(), "TreatTarget goal accepted.");
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<GoalHandle>) {
          RCLCPP_INFO(get_logger(), "TreatTarget goal cancelled.");
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle> goal_handle) {
          // Trigger the movement in a new detached thread to prevent blocking the executor
          std::thread{std::bind(&MotionNode::executeShortMovement, this, std::placeholders::_1), goal_handle}.detach();
        });

    RCLCPP_INFO(get_logger(), "motion interface started");
  }

 private:
  std::string base_frame_;
  std::string planning_group_;
  rclcpp_action::Server<Action>::SharedPtr server_;

  void applySafetyPlanes() {
      moveit::planning_interface::PlanningSceneInterface planning_scene_interface;
      moveit_msgs::msg::CollisionObject safety_floor;
      
      safety_floor.id = "safety_floor_plane";
      safety_floor.header.frame_id = base_frame_; 
      safety_floor.primitives.resize(1);
      safety_floor.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
      safety_floor.primitives[0].dimensions = {2.0, 2.0, 0.02}; // 2m x 2m wide, 2cm thick
      
      safety_floor.primitive_poses.resize(1);
      safety_floor.primitive_poses[0].position.x = 0.0;
      safety_floor.primitive_poses[0].position.y = 0.0;
      safety_floor.primitive_poses[0].position.z = -0.01; // Restricts movement below Z=0
      
      safety_floor.operation = safety_floor.ADD;
      planning_scene_interface.applyCollisionObject(safety_floor);
      RCLCPP_INFO(get_logger(), "Safety plane applied to planning scene.");
  }

  void executeShortMovement(const std::shared_ptr<GoalHandle> goal_handle) {
      // Create MoveGroupInterface with a custom deleter to safely wrap the 'this' pointer
      auto node_ptr = std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*){});
      moveit::planning_interface::MoveGroupInterface move_group(node_ptr, planning_group_);

      // Apply safety restrictions to speed and workspace
      move_group.setMaxVelocityScalingFactor(0.1); 
      move_group.setMaxAccelerationScalingFactor(0.1);
      move_group.setWorkspace(-0.5, -0.5, 0.0, 0.5, 0.5, 0.5); 

      // Extract target position from the action goal
      const auto goal = goal_handle->get_goal();
      geometry_msgs::msg::Pose target_pose;
      target_pose.position = goal->target.finding.position;
      
      // Default identity orientation (aligning strictly to the finding normal requires TF2 quaternion math)
      target_pose.orientation.w = 1.0; 

      std::vector<geometry_msgs::msg::Pose> waypoints;
      waypoints.push_back(target_pose);

      moveit_msgs::msg::RobotTrajectory trajectory;
      const double jump_threshold = 0.0; 
      const double eef_step = 0.005; // 5mm maximum translation step

      RCLCPP_INFO(get_logger(), "Computing Cartesian path to target...");
      double fraction = move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
      
      auto result = std::make_shared<Action::Result>();

      // Ensure the generated path successfully reached at least 95% of the intended target safely
      if (fraction > 0.95) { 
          RCLCPP_INFO(get_logger(), "Path safe (%.2f%% coverage). Executing...", fraction * 100.0);
          move_group.execute(trajectory);
          
          result->success = true;
          result->message = "Movement completed successfully.";
          goal_handle->succeed(result);
      } else {
          RCLCPP_WARN(get_logger(), "Path violates safety constraints (only %.2f%% safe). Aborting.", fraction * 100.0);
          result->success = false;
          result->message = "Path planning failed safety checks.";
          goal_handle->abort(result);
      }
  }
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  
  // A MultiThreadedExecutor is necessary here because MoveIt 2 relies on background threads 
  // to process ROS 2 callbacks (like /tf and /joint_states) during path planning.
  rclcpp::executors::MultiThreadedExecutor executor;
  auto node = std::make_shared<MotionNode>();
  
  executor.add_node(node);
  executor.spin();
  
  rclcpp::shutdown();
  return 0;
}