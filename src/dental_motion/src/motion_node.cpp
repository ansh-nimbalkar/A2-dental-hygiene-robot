#include "joint_motion.hpp"
#include "brushing_motion.hpp"
#include "view_pose.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <memory>
#include <mutex>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "moveit_msgs/msg/display_trajectory.hpp"
#include "moveit_msgs/msg/constraints.hpp"
#include "moveit_msgs/msg/joint_constraint.hpp"
#include "moveit_msgs/srv/get_position_ik.hpp"
#include "moveit_msgs/srv/get_cartesian_path.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "moveit_msgs/srv/get_state_validity.hpp"

#include "controller_manager_msgs/srv/list_hardware_components.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"

#include "moveit/robot_state/conversions.h"
#include "moveit/robot_trajectory/robot_trajectory.h"
#include "moveit/trajectory_processing/time_optimal_trajectory_generation.h"
#include "moveit/trajectory_processing/iterative_time_parameterization.h"

#include "dental_interfaces/action/move_to_pose.hpp"
#include "dental_interfaces/action/treat_target.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "rack_motion.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"


using dental_motion::trajectory_within_joint_limit;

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
    if (!has_parameter("view_optical_frame"))
      declare_parameter<std::string>("view_optical_frame", "camera_color_optical_frame");
    view_tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    view_listener_ = std::make_shared<tf2_ros::TransformListener>(*view_tf_);
    if (!has_parameter("planning_time_s")) {
      declare_parameter<double>("planning_time_s", 5.0);
    }
    if(!has_parameter("max_real_joint_excursion_rad"))
      declare_parameter<double>("max_real_joint_excursion_rad",0.);
    if(!has_parameter("max_joint_excursion_rad"))
      declare_parameter<double>("max_joint_excursion_rad",3.141592653589793);
    if(!has_parameter("joint_path_margin_rad"))declare_parameter<double>("joint_path_margin_rad",.2617993877991494);
    if(!has_parameter("max_joint_detour_rad"))declare_parameter<double>("max_joint_detour_rad",.5235987755982988);
    dental_motion::joint_window_limit(get_parameter("max_joint_excursion_rad").as_double());
    const double joint_limit=get_parameter("max_real_joint_excursion_rad").as_double();
    if(!std::isfinite(joint_limit) || joint_limit<0 || joint_limit>3.141592653589793)
      throw std::invalid_argument("max_real_joint_excursion_rad must be in [0, pi]; 0 disables the optional commissioning cap");
    const bool real_speed=get_parameter("robot_mode").as_string()=="real";
    if(!has_parameter("velocity_scaling"))declare_parameter<double>("velocity_scaling",real_speed?.15:.30);
    if(!has_parameter("acceleration_scaling"))declare_parameter<double>("acceleration_scaling",real_speed?.10:.20);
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

    const auto robot_mode = get_parameter("robot_mode").as_string();
    if (robot_mode != "fake" && robot_mode != "real") {
      throw std::invalid_argument("robot_mode must be fake or real");
    }

    cartesian_display_publisher_ =
    create_publisher<moveit_msgs::msg::DisplayTrajectory>(
        "/display_planned_path", 10);

    planning_group_ = get_parameter("planning_group").as_string();
    target_link_ = get_parameter("target_link").as_string();
    brushing_=std::make_unique<dental_motion::BrushingMotion>(*this);
    if(!has_parameter("enable_tool_return"))declare_parameter<bool>("enable_tool_return",false);
    if(!has_parameter("rack_motion_speed_mps"))declare_parameter<double>("rack_motion_speed_mps",.020);
    if(!has_parameter("rack_release_clearance_m"))declare_parameter<double>("rack_release_clearance_m",.003);
    if(!has_parameter("rack_upper_extension_m"))declare_parameter<double>("rack_upper_extension_m",0.);
    if(!has_parameter("rack_approach_distance_m"))declare_parameter<double>("rack_approach_distance_m",.100);
    tool_state_sub_=create_subscription<std_msgs::msg::String>("/dental/tools/attachment_state",rclcpp::QoS(1).transient_local(),[this](std_msgs::msg::String::ConstSharedPtr m){tool_state_=m->data=="attached"?0:m->data=="detached"?1:2;});
    rack_lock_sub_=create_subscription<std_msgs::msg::Bool>("/dental/workcell/rack_locked",rclcpp::QoS(1).transient_local(),[this](std_msgs::msg::Bool::ConstSharedPtr m){rack_locked_=m->data;});

    // Generic pose motion action.
    move_server_ = rclcpp_action::create_server<MoveAction>(
        this,
        "/dental/motion/move_to_pose",

        [this](
            const rclcpp_action::GoalUUID &,
            std::shared_ptr<const MoveAction::Goal> goal) {
          if(brushing_->recovery_required()){
            RCLCPP_ERROR(get_logger(),"MoveToPose rejected: contact recovery required before further motion");
            return rclcpp_action::GoalResponse::REJECT;
          }
          if(get_parameter("enable_tool_return").as_bool() && tool_state_==2)return rclcpp_action::GoalResponse::REJECT;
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
              !valid_pose(goal->target_pose.pose) ||
              (!goal->planning_mode.empty() && goal->planning_mode != "ompl" &&
               goal->planning_mode != "cartesian" && goal->planning_mode != "view" &&
               !(get_parameter("enable_tool_return").as_bool() && (goal->planning_mode=="rack_insert" || goal->planning_mode=="rack_retract" || goal->planning_mode=="rack_pick_insert" || goal->planning_mode=="rack_pick_retract")))) {
            RCLCPP_WARN(
                get_logger(),
                "MoveToPose rejected: invalid target pose or frame");
            return rclcpp_action::GoalResponse::REJECT;
          }
          if (!goal->cartesian_continuation.header.frame_id.empty() &&
              (goal->cartesian_continuation.header.frame_id != goal->target_pose.header.frame_id ||
               !valid_pose(goal->cartesian_continuation.pose) ||
               (goal->planning_mode.empty() ? get_parameter("planning_mode").as_string() : goal->planning_mode) != "ompl")) {
            RCLCPP_WARN(get_logger(), "Cartesian continuation requires an OMPL approach and valid pose in the same frame");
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
          return rclcpp_action::CancelResponse::ACCEPT;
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

    cancel_watchdog_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {
      brushing_->watchdog(move_group_ready_?move_group_.get():nullptr);
      std::shared_ptr<MoveGoalHandle> active;
      { std::lock_guard<std::mutex> lock(active_goal_mutex_); active = active_goal_.lock(); }
      // Repeat stop until execution returns, including a cancel arriving just
      // before execute() dispatches its controller goal.
      if (active && active->is_canceling() && active->get_goal()->execute && move_group_ready_)
        move_group_->stop();
    });

    // Contact strokes share the same busy flag and MoveIt execution preflight.
    treat_server_ = rclcpp_action::create_server<TreatAction>(
        this,
        "/dental/motion/treat_target",
        [this](
            const rclcpp_action::GoalUUID &,
            std::shared_ptr<const TreatAction::Goal> goal) {
          std::string reason;
          if(get_parameter("enable_tool_return").as_bool() && tool_state_!=0)return rclcpp_action::GoalResponse::REJECT;
          if(!brushing_->validate(*goal,reason)){RCLCPP_WARN(get_logger(),"TreatTarget rejected: %s",reason.c_str());return rclcpp_action::GoalResponse::REJECT;}
          if(busy_.exchange(true)){RCLCPP_WARN(get_logger(),"TreatTarget rejected: motion node busy");return rclcpp_action::GoalResponse::REJECT;}
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<TreatGoalHandle>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<TreatGoalHandle> handle){
          auto self=std::static_pointer_cast<MotionNode>(shared_from_this());
          std::thread([self,handle](){
            BusyGuard guard{self->busy_};
            try{self->ensure_move_group();self->brushing_->run(handle,*self->move_group_,[&](std::string &reason){return self->execution_ready(reason);},[&](){guard.release();});}
            catch(const std::exception &e){auto result=std::make_shared<TreatAction::Result>();result->message=e.what();guard.release();handle->abort(result);}
          }).detach();
        });

    recovery_group_=create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    reset_srv_=create_service<std_srvs::srv::Trigger>("/dental/motion/reset_after_stop",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> res){
          if(busy_.exchange(true)){res->message="Motion action is still active; stop is not yet confirmed";return;}
          BusyGuard guard{busy_};
          try{
            if(!move_group_ready_)throw std::runtime_error("Motion state monitor is not ready");
            auto first=move_group_->getCurrentState(1.);
            if(!first)throw std::runtime_error("No current robot state");
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            auto second=move_group_->getCurrentState(1.);
            if(!second)throw std::runtime_error("No second robot state");
            const auto *group=second->getJointModelGroup(planning_group_);
            std::vector<double> a,b,v;first->copyJointGroupPositions(group,a);second->copyJointGroupPositions(group,b);
            if(second->hasVelocities())second->copyJointGroupVelocities(group,v);
            for(std::size_t i=0;i<a.size();++i)
              if(!std::isfinite(a[i])||!std::isfinite(b[i])||std::abs(b[i]-a[i])>.001 ||
                 (!v.empty() && (!std::isfinite(v[i])||std::abs(v[i])>.01)))
                throw std::runtime_error("Robot is moving; recovery was not acknowledged");
            res->success=brushing_->reset_recovery(res->message);
          }catch(const std::exception &e){res->message=e.what();}
        },rmw_qos_profile_services_default,recovery_group_);

    RCLCPP_INFO(
        get_logger(),
        "Motion node ready (group=%s, target_link=%s)",
        planning_group_.c_str(),
        target_link_.c_str());
  }

 private:
  struct BusyGuard {
    std::atomic<bool> &busy;
    bool owns = true;
    void release() { if(owns){owns=false;busy=false;} }
    ~BusyGuard() { release(); }
  };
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

  bool set_seeded_joint_target(
      const geometry_msgs::msg::PoseStamped &target,
      const geometry_msgs::msg::PoseStamped &continuation,
      std::vector<std::vector<double>> &targets,std::string &reason,
      const std::shared_ptr<MoveGoalHandle> &handle) {
    const auto state = move_group_->getCurrentState(2.0);
    if (!state) {
      reason = "Current robot state unavailable for IK";
      return false;
    }
    // Use the same snapshot for the IK seed and the planning start state.
    // Resolve workcell/tooth frames in MoveIt's scene, and require an exact,
    // collision-free IK solution before fixing the joint-space endpoint.
    move_group_->setStartStateToCurrentState();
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
    const double window=joint_excursion_limit();
    moveit_msgs::msg::Constraints path_constraints;
    path_constraints.name="request_joint_window";
    const auto &variables=group->getVariableNames();
    for (std::size_t i=0;i<variables.size();++i) {
      moveit_msgs::msg::JointConstraint constraint;
      constraint.joint_name=variables[i];constraint.position=start_positions[i];
      constraint.tolerance_above=window;constraint.tolerance_below=window;constraint.weight=1.;
      path_constraints.joint_constraints.push_back(constraint);
    }
    move_group_->setPathConstraints(path_constraints);
    using Cartesian = moveit_msgs::srv::GetCartesianPath;
    const bool check_continuation = !continuation.header.frame_id.empty();
    rclcpp::Client<Cartesian>::SharedPtr cartesian;
    if (check_continuation) {
      cartesian = create_client<Cartesian>("/compute_cartesian_path");
      if (!cartesian->wait_for_service(std::chrono::seconds(2))) {
        reason = "Approach Cartesian preflight unavailable";
        return false;
      }
    }
    std::vector<std::vector<double>> seeds;
    for (double offset : {0., .05, -.05}) {
      auto seed = start_positions;
      for (auto &v : seed) v += offset;
      seeds.push_back(seed);
    }
    // Sample alternative UR elbow/wrist branches for ordinary poses as well.
    {
      const auto &names = group->getVariableNames();
      auto index = [&](const std::string &name) {
        for (std::size_t i = 0; i < names.size(); ++i)
          if (names[i].find(name) != std::string::npos) return i;
        throw std::runtime_error("UR continuation seed joint missing: " + name);
      };
      const auto elbow = index("elbow_joint"), shoulder = index("shoulder_lift_joint");
      const auto wrist1 = index("wrist_1_joint"), wrist2 = index("wrist_2_joint"), wrist3 = index("wrist_3_joint");
      for (int variant = 1; variant < 4; ++variant) {
        for (std::size_t i = 0; i < 3; ++i) {
          auto seed = seeds[i];
          if (variant & 1) {
            const double delta = -2*seed[elbow];
            seed[elbow] += delta; seed[shoulder] -= delta/2; seed[wrist1] -= delta/2;
          }
          if (variant & 2) {
            seed[wrist1] += 3.141592653589793; seed[wrist2] *= -1; seed[wrist3] += 3.141592653589793;
          }
          seeds.push_back(seed);
        }
      }
    }
    std::vector<double> best_positions;
    double best_cost = std::numeric_limits<double>::infinity();
    // Normalise equivalent IK windings before checking the raw-angle window.
    // Asking IK to enforce the window first can reject a valid wrapped answer.
    ik.constraints.joint_constraints.clear();
    // The fake driver's straight-elbow initial pose is singular. Small seed
    // perturbations expose nearby branches without changing the actual start.
    for (std::size_t seed_index = 0; seed_index < seeds.size(); ++seed_index) {
      if(handle->is_canceling()){reason="IK search cancelled";return false;}
      moveit::core::RobotState seed(*state);
      seed.setJointGroupPositions(group, seeds[seed_index]);
      seed.enforceBounds(group);
      moveit::core::robotStateToRobotStateMsg(seed, ik.robot_state);
      ik.robot_state.is_diff=true;  // Preserve the live scene's attached tool.
      auto future = client->async_send_request(request);
      const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
      while (future.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
        if(handle->is_canceling() || std::chrono::steady_clock::now()>deadline){
          client->remove_pending_request(future);
          reason = handle->is_canceling()?"IK search cancelled":"MoveIt IK query timed out";
          return false;
        }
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
      for (std::size_t i = 0; i < positions.size(); ++i) {
        const auto *joint = state->getRobotModel()->getJointOfVariable(variables[i]);
        if (joint->getType() != moveit::core::JointModel::REVOLUTE) {
          continue;
        }
        const auto &bounds = joint->getVariableBounds(variables[i]);
        positions[i] = dental_motion::nearest_revolute_position(positions[i],start_positions[i],
            bounds.position_bounded_?bounds.min_position_:-std::numeric_limits<double>::infinity(),
            bounds.position_bounded_?bounds.max_position_:std::numeric_limits<double>::infinity());
      }
      // Equivalent revolute-joint goals have identical geometry. Choose their
      // closest in-bounds representation BEFORE planning; never wrap a planned
      // trajectory or the raw-angle execution guard to disguise a revolution.
      candidate.setJointGroupPositions(group, positions);
      if (!candidate.satisfiesBounds(group)) {
        continue;
      }
      bool in_window=true;
      for(std::size_t i=0;i<positions.size();++i)
        if(std::abs(positions[i]-start_positions[i])>window+1e-9)in_window=false;
      if(!in_window){reason="IK exceeds the configured per-request joint window";continue;}
      const double cost = dental_motion::joint_travel(variables,start_positions,positions).cost();
      {
        if (check_continuation) {
          auto probe = std::make_shared<Cartesian::Request>();
          probe->header = continuation.header;
          probe->group_name = planning_group_; probe->link_name = target_link_;
          probe->max_step = 0.002; probe->jump_threshold = 1.5;
          probe->avoid_collisions = true;
          probe->path_constraints=path_constraints;
          probe->waypoints.push_back(continuation.pose);
          moveit::core::robotStateToRobotStateMsg(candidate, probe->start_state);
          probe->start_state.is_diff=true;
          auto future = cartesian->async_send_request(probe);
          if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
            cartesian->remove_pending_request(future);
            reason = "Approach Cartesian preflight timed out"; return false;
          }
          const auto checked = future.get();
          if (checked->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
              !std::isfinite(checked->fraction) || checked->fraction < .99999) {
            RCLCPP_INFO(get_logger(), "Skipping approach IK branch: guarded Cartesian continuation %.2f%%",
                        100*checked->fraction);
            reason = "IK branch cannot complete the guarded Cartesian continuation";
            continue;
          }
        }
        if(std::none_of(targets.begin(),targets.end(),[&](const auto &existing){
             double difference=0.;for(std::size_t i=0;i<positions.size();++i)difference=std::max(difference,std::abs(existing[i]-positions[i]));
             return difference<.001;
           }))targets.push_back(positions);
        if(cost<best_cost){best_cost=cost;best_positions=std::move(positions);}
      }
    }
    if (best_positions.empty()) {
      if (reason.empty()) {
        reason = "No valid IK joint target";
      }
      return false;
    }
    std::sort(targets.begin(),targets.end(),[&](const auto &a,const auto &b){
      return dental_motion::joint_travel(variables,start_positions,a).cost()<dental_motion::joint_travel(variables,start_positions,b).cost();
    });
    if(targets.size()>3)targets.resize(3);
    if (!move_group_->setJointValueTarget(best_positions)) {
      reason = "MoveIt rejected the IK joint target";
      return false;
    }
    if (check_continuation)
      RCLCPP_INFO(get_logger(), "Approach IK has a complete collision/jump-checked Cartesian continuation");
    return true;
  }

  void constrain_joint_path(const std::vector<double> &goal) {
    const auto state=move_group_->getCurrentState(2.);
    if(!state)throw std::runtime_error("Current state unavailable for joint path constraints");
    const auto *group=state->getJointModelGroup(planning_group_);
    std::vector<double> start;state->copyJointGroupPositions(group,start);
    moveit_msgs::msg::Constraints constraints;constraints.name="short_joint_path";
    for(std::size_t i=0;i<start.size();++i){
      const auto interval=dental_motion::joint_path_interval(start[i],goal[i],joint_excursion_limit(),get_parameter("joint_path_margin_rad").as_double());
      moveit_msgs::msg::JointConstraint joint;joint.joint_name=group->getVariableNames()[i];
      joint.position=(interval.first+interval.second)/2;
      joint.tolerance_above=joint.tolerance_below=(interval.second-interval.first)/2;joint.weight=1.;
      constraints.joint_constraints.push_back(joint);
    }
    move_group_->setPathConstraints(constraints);
  }

  bool direct_joint_plan(const std::vector<double> &goal,
      moveit::planning_interface::MoveGroupInterface::Plan &plan,std::string &reason) {
    using Scene=moveit_msgs::srv::GetPlanningScene;
    const auto current=move_group_->getCurrentState(2.);
    if(!current){reason="Direct path current state unavailable";return false;}
    auto client=create_client<Scene>("/get_planning_scene");
    if(!client->wait_for_service(std::chrono::seconds(2))){reason="Direct path scene unavailable";return false;}
    auto request=std::make_shared<Scene::Request>();request->components.components=0x3ff;
    auto future=client->async_send_request(request);
    if(future.wait_for(std::chrono::seconds(3))!=std::future_status::ready){client->remove_pending_request(future);reason="Direct path scene timeout";return false;}
    planning_scene::PlanningScene scene(move_group_->getRobotModel());scene.setPlanningSceneMsg(future.get()->scene);
    const auto *group=current->getJointModelGroup(planning_group_);
    std::vector<double> start;current->copyJointGroupPositions(group,start);
    if(start.size()!=goal.size())throw std::runtime_error("Direct path joint dimensions disagree");
    double excursion=0.;for(std::size_t i=0;i<start.size();++i)excursion=std::max(excursion,std::abs(goal[i]-start[i]));
    const std::size_t steps=excursion<1e-6?0:static_cast<std::size_t>(std::ceil(excursion/.002));
    auto state=scene.getCurrentState(); // Includes the verified attached tool and ACM.
    robot_trajectory::RobotTrajectory trajectory(move_group_->getRobotModel(),planning_group_);
    for(std::size_t p=0;p<=steps;++p){
      const double fraction=steps?static_cast<double>(p)/steps:0.;
      auto positions=start;
      for(std::size_t i=0;i<positions.size();++i)positions[i]+=fraction*(goal[i]-start[i]);
      state.setJointGroupPositions(group,positions);state.update();
      if(!state.satisfiesBounds(group)){
        reason="Direct joint path violates a model joint bound";return false;
      }
      collision_detection::CollisionRequest collision_request;collision_request.group_name=planning_group_;
      collision_request.contacts=true;collision_request.max_contacts=1;
      collision_detection::CollisionResult collision;
      scene.checkCollision(collision_request,collision,state);
      if(collision.collision){
        reason="Direct joint path meets an obstacle";
        if(!collision.contacts.empty())reason+=": "+collision.contacts.begin()->first.first+" / "+collision.contacts.begin()->first.second;
        RCLCPP_INFO(get_logger(),"%s (sample %zu/%zu)",reason.c_str(),p,steps);return false;
      }
      trajectory.addSuffixWayPoint(state,0.);
    }
    // IPTP preserves the checked joint positions, unlike geometric resampling.
    trajectory_processing::IterativeParabolicTimeParameterization timing;
    if(steps && !timing.computeTimeStamps(trajectory,get_parameter("velocity_scaling").as_double(),get_parameter("acceleration_scaling").as_double())){
      reason="Direct joint path timing failed";return false;
    }
    moveit::core::robotStateToRobotStateMsg(trajectory.getFirstWayPoint(),plan.start_state_);
    trajectory.getRobotTrajectoryMsg(plan.trajectory_);
    return true;
  }

  bool valid_transit(const moveit::planning_interface::MoveGroupInterface::Plan &plan,std::string &reason) const {
    return trajectory_within_joint_limit(plan,joint_excursion_limit(),reason) &&
        dental_motion::transit_without_joint_loops(plan.trajectory_.joint_trajectory,reason,
            dental_motion::full_turn/2,get_parameter("max_joint_detour_rad").as_double());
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

  void ensure_move_group() {
    // Initialise MoveIt on the first request, after the node's
    // executor is running. Reuse the interface for later requests.
    if (!move_group_) {
      move_group_ =
          std::make_unique<moveit::planning_interface::MoveGroupInterface>(
              shared_from_this(), planning_group_);

      move_group_->setPlanningTime(
          get_parameter("planning_time_s").as_double());

      // Compare three explicit plans below using actual raw joint travel.
      move_group_->setNumPlanningAttempts(1);

      move_group_ready_ = true;
    }
    const double velocity=get_parameter("velocity_scaling").as_double();
    const double acceleration=get_parameter("acceleration_scaling").as_double();
    if(!std::isfinite(velocity)||!std::isfinite(acceleration)||velocity<=0||velocity>1||acceleration<=0||acceleration>1)
      throw std::runtime_error("Motion speed scaling must be in (0, 1]");
    move_group_->setMaxVelocityScalingFactor(velocity);
    move_group_->setMaxAccelerationScalingFactor(acceleration);
    // Every request gets its own start-centred window. Do not carry an OMPL
    // constraint into a later Cartesian, rack or brushing request.
    move_group_->clearPathConstraints();
  }

  double joint_excursion_limit() const {
    return dental_motion::joint_window_limit(
        get_parameter("max_joint_excursion_rad").as_double(),
        get_parameter("robot_mode").as_string()=="real"
            ?get_parameter("max_real_joint_excursion_rad").as_double():0.);
  }

  void plan_pose(const std::shared_ptr<MoveGoalHandle> goal_handle) {
    // Always release the busy flag, including after failures.
    BusyGuard guard{busy_};

    auto result = std::make_shared<MoveAction::Result>();
    { std::lock_guard<std::mutex> lock(active_goal_mutex_); active_goal_ = goal_handle; }
    auto release_motion = [&]() {
      if(!guard.owns)return;
      {std::lock_guard<std::mutex> lock(active_goal_mutex_);active_goal_.reset();}
      guard.release();
    };
    auto cancelled = [&]() {
      if (!goal_handle->is_canceling()) return false;
      result->success = false;
      result->message = "Motion cancelled; no further trajectory will be dispatched";
      release_motion();goal_handle->canceled(result);
      return true;
    };

    try {
      if (cancelled()) return;
      publish_phase(goal_handle, "VALIDATING");

      ensure_move_group();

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
          goal->planning_mode.empty() ? get_parameter("planning_mode").as_string()
                                      : goal->planning_mode;

      bool planning_success = false;
      std::string planning_error;

      if(planning_mode=="rack_insert" || planning_mode=="rack_retract" || planning_mode=="rack_pick_insert" || planning_mode=="rack_pick_retract"){
        planning_success=dental_motion::rack_cartesian(*this,*move_group_,target,planning_mode=="rack_insert" || planning_mode=="rack_pick_insert",planning_mode=="rack_pick_insert" || planning_mode=="rack_pick_retract",rack_locked_,plan,planning_error);
      } else if (planning_mode == "cartesian") {
        RCLCPP_INFO(
            get_logger(), "Planning Cartesian TCP movement");

        planning_success = build_cartesian_plan(
            goal->target_pose, plan, planning_error);

      } else if (planning_mode == "ompl" || planning_mode == "view") {
        RCLCPP_INFO(
            get_logger(), "Planning OMPL movement");

        const std::string planner_id =
            get_parameter("planner_id").as_string();

        move_group_->setPlannerId(planner_id);
        RCLCPP_INFO(
            get_logger(), "Using MoveIt planner: %s",
            planner_id.c_str());

        move_group_->setStartStateToCurrentState();
        std::vector<std::vector<double>> targets;
        std::vector<geometry_msgs::msg::PoseStamped> poses{target};
        if(planning_mode=="view") {
          if(target.header.frame_id!="base_link")
            throw std::runtime_error("View planning requires a base_link tool pose");
          const auto fixed=view_tf_->lookupTransform(target_link_,get_parameter("view_optical_frame").as_string(),
              tf2::TimePointZero,tf2::durationFromSec(1.)).transform;
          geometry_msgs::msg::Pose optical;optical.position.x=fixed.translation.x;
          optical.position.y=fixed.translation.y;optical.position.z=fixed.translation.z;optical.orientation=fixed.rotation;
          const auto opposite=dental_motion::opposite_view(dental_motion::rack_pose(target.pose),dental_motion::rack_pose(optical));
          auto alternative=target;const Eigen::Quaterniond q(opposite.linear());
          alternative.pose.position.x=opposite.translation().x();alternative.pose.position.y=opposite.translation().y();alternative.pose.position.z=opposite.translation().z();
          alternative.pose.orientation.x=q.x();alternative.pose.orientation.y=q.y();alternative.pose.orientation.z=q.z();alternative.pose.orientation.w=q.w();
          poses.push_back(alternative);
        }
        for(const auto &pose:poses) {
          if(cancelled())return;
          std::vector<std::vector<double>> candidates;
          if(set_seeded_joint_target(pose,goal->cartesian_continuation,candidates,planning_error,goal_handle))
            targets.insert(targets.end(),candidates.begin(),candidates.end());
        }
        if (!targets.empty()) {
          const auto start=move_group_->getCurrentState(2.);
          if(!start)throw std::runtime_error("Transit start state unavailable");
          const auto *group=start->getJointModelGroup(planning_group_);
          std::vector<double> initial;start->copyJointGroupPositions(group,initial);
          // Compare both equivalent image headings by actual joint travel,
          // including shoulder/elbow motion, before choosing a path to execute.
          std::sort(targets.begin(),targets.end(),[&](const auto &a,const auto &b){
            return dental_motion::joint_travel(group->getVariableNames(),initial,a).cost()<
                   dental_motion::joint_travel(group->getVariableNames(),initial,b).cost();
          });
          if(planning_mode=="view")RCLCPP_INFO(get_logger(),"Comparing %zu collision-free IK endpoints across both camera headings",targets.size());
          std::vector<std::vector<double>> blocked;
          double best_cost=std::numeric_limits<double>::infinity();bool direct_selected=false;
          // The first valid straight joint path is the cheapest direct candidate.
          for(const auto &positions:targets){
            if(cancelled())return;
            constrain_joint_path(positions);
            moveit::planning_interface::MoveGroupInterface::Plan candidate;
            if(direct_joint_plan(positions,candidate,planning_error) && valid_transit(candidate,planning_error)){
              best_cost=dental_motion::trajectory_travel(candidate.trajectory_.joint_trajectory).cost();
              plan=std::move(candidate);planning_success=true;direct_selected=true;break;
            }
            blocked.push_back(positions);
          }
          // A small obstacle detour to a nearer IK endpoint can still beat a
          // direct path to another elbow branch. Compare those options too.
          for(const auto &positions:blocked){
            if(dental_motion::joint_travel(group->getVariableNames(),initial,positions).cost()>=best_cost)continue;
            constrain_joint_path(positions);
            if(!move_group_->setJointValueTarget(positions))continue;
            for(int attempt=0;attempt<2;++attempt){
              if(cancelled())return;
              moveit::planning_interface::MoveGroupInterface::Plan candidate;
              if(move_group_->plan(candidate)!=moveit::core::MoveItErrorCode::SUCCESS)continue;
              std::string reason;
              if(!valid_transit(candidate,reason)){planning_error="Trajectory rejected: "+reason;continue;}
              const auto travel=dental_motion::trajectory_travel(candidate.trajectory_.joint_trajectory);
              if(travel.cost()<best_cost){best_cost=travel.cost();plan=std::move(candidate);planning_success=true;direct_selected=false;}
            }
          }
          if(planning_success)RCLCPP_INFO(get_logger(),"Selected collision-checked %s transit",direct_selected?"direct joint":"bounded OMPL");
        }

      } else {
        planning_error = "Unknown planning mode: " + planning_mode;
      }

      // Preserve the specific failure reason for either planning mode.
      if (cancelled()) return;
      if (!planning_success) {
        result->success = false;
        result->planned = false;
        result->executed = false;
        result->message = planning_error.empty()
                              ? "MoveIt failed to generate a trajectory"
                              : planning_error;
        RCLCPP_WARN(get_logger(), "%s", result->message.c_str());
        move_group_->clearPoseTargets();
        release_motion();goal_handle->abort(result);
        return;
      }

      move_group_->clearPoseTargets();
      result->planned = true;
      result->executed = false;
      const bool already_at_target=plan.trajectory_.joint_trajectory.points.size()==1;
      {
        std::string reason;
        if(!valid_transit(plan,reason))
          throw std::runtime_error("Trajectory rejected: "+reason);
      }

      {
        const auto travel=dental_motion::trajectory_travel(plan.trajectory_.joint_trajectory);
        RCLCPP_INFO(get_logger(),"Selected trajectory: total joint travel %.2f deg, wrist travel %.2f deg",
            travel.total*180./3.141592653589793,travel.wrist*180./3.141592653589793);
        // Override intermediate OMPL previews with the trajectory actually selected.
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

          release_motion();goal_handle->abort(result);
          return;
        }
        if(already_at_target){
          if(cancelled())return;
          result->success=true;result->executed=true;
          result->message="Target already reached; no controller trajectory dispatched";
          publish_phase(goal_handle,"AT_TARGET");release_motion();goal_handle->succeed(result);return;
        }

        publish_phase(goal_handle, "EXECUTING");
        if (cancelled()) return;

        RCLCPP_INFO(
            get_logger(),
            "Executing planned trajectory on %s UR5e",
            get_parameter("robot_mode").as_string().c_str());

        // Execute the trajectory generated by MoveIt.
        // Controller selection is handled by MoveIt's configured
        // trajectory execution manager.
        const auto execution_result = move_group_->execute(plan);
        if (cancelled()) return;

        if (!static_cast<bool>(execution_result)) {
          result->message = "Trajectory execution failed";

          RCLCPP_ERROR(
              get_logger(), "%s", result->message.c_str());

          release_motion();goal_handle->abort(result);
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

      if (!cancelled()){release_motion();goal_handle->succeed(result);}

    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_logger(), "Motion planning error: %s", e.what());
      if (move_group_) {
        move_group_->clearPoseTargets();
      }
      result->message = e.what();
      if (rclcpp::ok()) {
        if (!cancelled()){release_motion();goal_handle->abort(result);}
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

    move_group_->setStartStateToCurrentState();  // Keep attached bodies in the server's scene.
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
    // Keep retiming close to the checked 2 mm Cartesian path.
    trajectory_processing::TimeOptimalTrajectoryGeneration timing(0.001, 0.03);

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

    // Retiming can alter joint-space geometry. Recheck every resulting waypoint.
    using Validity = moveit_msgs::srv::GetStateValidity;
    auto validity = create_client<Validity>("/check_state_validity");
    if (!validity->wait_for_service(std::chrono::seconds(2))) {
      reason = "Timed Cartesian collision check unavailable";
      return false;
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    for (std::size_t i = 0; i < timed_trajectory.getWayPointCount(); ++i) {
      auto request = std::make_shared<Validity::Request>();
      request->group_name = planning_group_;
      moveit::core::robotStateToRobotStateMsg(timed_trajectory.getWayPoint(i), request->robot_state);
      request->robot_state.is_diff=true;
      auto future = validity->async_send_request(request);
      if (std::chrono::steady_clock::now() >= deadline ||
          future.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
        validity->remove_pending_request(future);
        reason = "Timed Cartesian collision check timed out";
        return false;
      }
      if (!future.get()->valid) {
        reason = "Timed Cartesian waypoint is in collision or violates constraints";
        return false;
      }
    }

    return true;
  }

  std::unique_ptr<dental_motion::BrushingMotion> brushing_;
  std::atomic<int> tool_state_{2};
  std::atomic<bool> rack_locked_{false};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tool_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr rack_lock_sub_;
  std::string planning_group_;
  std::string target_link_;

  std::shared_ptr<tf2_ros::Buffer> view_tf_;
  std::shared_ptr<tf2_ros::TransformListener> view_listener_;
  std::atomic<bool> busy_{false};
  std::atomic<bool> move_group_ready_{false};
  std::mutex active_goal_mutex_;
  std::weak_ptr<MoveGoalHandle> active_goal_;
  rclcpp::TimerBase::SharedPtr cancel_watchdog_;
  rclcpp::CallbackGroup::SharedPtr recovery_group_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;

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
  // Recovery waits for fresh joint messages in its own callback group; keep
  // subscriptions/watchdogs running while that stationary check is in progress.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),3);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
