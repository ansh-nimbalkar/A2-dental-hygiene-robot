#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include "cycle_rearm.hpp"

#include "dental_interfaces/action/inspect_teeth.hpp"
#include "dental_interfaces/action/change_tool.hpp"
#include "dental_interfaces/action/move_to_pose.hpp"
#include "dental_interfaces/action/run_cycle.hpp"
#include "dental_interfaces/action/treat_target.hpp"
#include "dental_interfaces/msg/jaw_tracking.hpp"
#include "dental_interfaces/srv/select_target.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class SupervisorNode : public rclcpp::Node {
public:
  using MoveAction = dental_interfaces::action::MoveToPose;
  using MoveServerHandle = rclcpp_action::ServerGoalHandle<MoveAction>;
  using MoveClientHandle = rclcpp_action::ClientGoalHandle<MoveAction>;

  using Treat = dental_interfaces::action::TreatTarget;
  using Inspect = dental_interfaces::action::InspectTeeth;
  using Select = dental_interfaces::srv::SelectTarget;
  using Lock = std_srvs::srv::SetBool;
  using Tool = dental_interfaces::action::ChangeTool;
  using AcquireRack = std_srvs::srv::Trigger;

  using RunCycle = dental_interfaces::action::RunCycle;
  using RunCycleHandle = rclcpp_action::ServerGoalHandle<RunCycle>;

  SupervisorNode() : Node("supervisor") {
    declare_parameter<bool>("allow_execution_requests", false);
    rcl_interfaces::msg::ParameterDescriptor startup_only;startup_only.read_only=true;
    declare_parameter<bool>("enable_tool_return", false,startup_only);
    declare_parameter<bool>("pickup_before_cleaning", true,startup_only);
    declare_parameter<bool>("allow_real_contact_execution", false);
    declare_parameter<std::string>("treatment_mode", "noncontact");
    declare_parameter<double>("brushing_timeout_s",900.);
    declare_parameter<bool>("repeat_cycles",false);
    declare_parameter<double>("repeat_loss_s",3.);
    declare_parameter<double>("repeat_translation_m",.010);
    declare_parameter<double>("repeat_rotation_rad",.0872664626);
    declare_parameter<double>("repeat_countdown_s",3.);
    const auto treatment=get_parameter("treatment_mode").as_string();
    if(treatment!="noncontact" && treatment!="brush" && treatment!="brush_rehearsal")throw std::runtime_error("Invalid treatment_mode");

    declare_parameter<std::string>("robot_mode", "fake");
    declare_parameter<bool>("brush_tip_calibrated", false);
    declare_parameter<bool>("marker_layout_verified", false);
    declare_parameter<bool>("workcell_calibrated", false);
    declare_parameter<std::vector<double>>("overview_position_m", {.523924,.236293,.571897});
    declare_parameter<std::vector<double>>("overview_orientation_xyzw",std::vector<double>{});
    declare_parameter<std::string>("overview_mount_frame","camera_link");
    declare_parameter<double>("overview_mount_azimuth_rad",.228345);
    declare_parameter<double>("overview_settle_s",1.);
    declare_parameter<int>("inspection_retry_attempts",3);
    declare_parameter<double>("inspection_height_m", .35);
    declare_parameter<bool>("refine_jaw_at_inspection",false);
    declare_parameter<double>("inspection_settle_s", 1.);
    declare_parameter<double>("approach_distance_m", .06);
    declare_parameter<double>("noncontact_gap_m", .01);
    declare_parameter<int>("maximum_attempts", 3);
    declare_parameter<std::string>("wrist_optical_frame",
                                   "camera_color_optical_frame");
    const double gap = get_parameter("noncontact_gap_m").as_double();
    const auto mode = get_parameter("robot_mode").as_string();
    if ((mode != "fake" && mode != "real") || !std::isfinite(gap) ||
        !std::isfinite(get_parameter("approach_distance_m").as_double()) ||
        !std::isfinite(get_parameter("inspection_height_m").as_double()) ||
        gap < .005 || gap >= get_parameter("approach_distance_m").as_double() ||
        get_parameter("inspection_height_m").as_double() < .25 ||
        get_parameter("maximum_attempts").as_int() < 1 ||
        get_parameter("maximum_attempts").as_int() > 3)
      throw std::runtime_error(
          "Invalid non-contact cycle distances/attempt limit");
    const auto overview=get_parameter("overview_position_m").as_double_array();
    const auto settle=get_parameter("overview_settle_s").as_double();
    if(overview.size()!=3 || !std::all_of(overview.begin(),overview.end(),[](double v){return std::isfinite(v);}) ||
       overview[2]<.3 || overview[2]>1.1 || !std::isfinite(settle) || settle<0 || settle>5)
      throw std::runtime_error("Invalid overview camera position/settling time");
    tracking_sub_=create_subscription<dental_interfaces::msg::JawTracking>(
        "/dental/perception/jaw_tracking",10,
        [this](dental_interfaces::msg::JawTracking::ConstSharedPtr message){
          std::lock_guard<std::mutex> lock(jaw_mutex_);tracking_=*message;jaw_cv_.notify_all();
        });
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ =
        std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, true);
    treat_client_ = rclcpp_action::create_client<Treat>(this,"/dental/motion/treat_target");
    inspect_client_ = rclcpp_action::create_client<Inspect>(
        this, "/dental/perception/inspect");
    select_client_ = create_client<Select>("/dental/targets/select");
    jaw_lock_client_ = create_client<Lock>("/dental/workcell/lock_jaw");
    motion_reset_client_=create_client<AcquireRack>("/dental/motion/reset_after_stop");
    if(get_parameter("enable_tool_return").as_bool()) {
      rack_client_=create_client<AcquireRack>("/dental/workcell/acquire_rack_coarse");
      pick_client_=rclcpp_action::create_client<Tool>(this,"/dental/tools/pick_tool");
      return_client_=rclcpp_action::create_client<Tool>(this,"/dental/tools/return_tool");
      prepare_client_=create_client<Lock>("/dental/tools/prepare_cycle");
      serial_ready_client_=create_client<AcquireRack>("/dental/tools/serial_ready");
      tool_sub_=create_subscription<std_msgs::msg::String>("/dental/tools/attachment_state",rclcpp::QoS(1).transient_local(),
          [this](std_msgs::msg::String::ConstSharedPtr m){tool_attached_=m->data=="attached";tool_detached_=m->data=="detached";});
    }
    jaw_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/dental/workcell/jaw_pose", rclcpp::QoS(1).transient_local(),
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
          std::lock_guard<std::mutex> lock(jaw_mutex_);
          jaw_pose_ = *message;
          jaw_cv_.notify_all();
        });
    stable_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/dental/workcell/jaw_stable", rclcpp::QoS(1).transient_local(),
        [this](std_msgs::msg::Bool::ConstSharedPtr message) {
          jaw_stable_ = message->data;
          jaw_cv_.notify_all();
        });

    // Client used to communicate with the motion-planning node.
    motion_client_ = rclcpp_action::create_client<MoveAction>(
        this, "/dental/motion/move_to_pose");

    // High-level motion requests enter through the supervisor.
    move_server_ = rclcpp_action::create_server<MoveAction>(
        this, "/dental/supervisor/move_to_pose",

        [this](const rclcpp_action::GoalUUID &id,
               std::shared_ptr<const MoveAction::Goal> goal) {
          if(contact_recovery_required_ || motion_stop_unconfirmed_) {
            RCLCPP_ERROR(get_logger(),"Contact recovery required: clear brush, verify stopped, then call /dental/supervisor/reset_after_stop");
            return rclcpp_action::GoalResponse::REJECT;
          }
          // Execution requires explicit launch permission.
          if (goal->execute &&
              !get_parameter("allow_execution_requests").as_bool()) {
            RCLCPP_WARN(get_logger(), "Supervisor rejected execution request: "
                                      "execution permission disabled");

            return rclcpp_action::GoalResponse::REJECT;
          }

          if (goal->target_pose.header.frame_id.empty()) {
            RCLCPP_WARN(get_logger(), "Supervisor rejected empty target frame");
            return rclcpp_action::GoalResponse::REJECT;
          }

          if (!motion_client_->action_server_is_ready()) {
            RCLCPP_WARN(get_logger(), "Motion action server is unavailable");
            return rclcpp_action::GoalResponse::REJECT;
          }

          // Only one supervised motion request at a time.
          if (busy_.exchange(true)) {
            RCLCPP_WARN(get_logger(),
                        "Supervisor is already processing a motion");
            return rclcpp_action::GoalResponse::REJECT;
          }

          begin_request(id);
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },

        [this](const std::shared_ptr<MoveServerHandle> handle) {
          cancel_request(handle->get_goal_id());
          return rclcpp_action::CancelResponse::ACCEPT;
        },

        [this](const std::shared_ptr<MoveServerHandle> handle) {
          forward_motion(handle);
        });

    run_cycle_server_ = rclcpp_action::create_server<RunCycle>(
        this, "/dental/supervisor/run_cycle",
        [this](const rclcpp_action::GoalUUID &id,
               std::shared_ptr<const RunCycle::Goal> goal) {
          CyclePlan plan;
          try{plan=cycle_plan(*goal);}catch(const std::exception &e){RCLCPP_ERROR(get_logger(),"RunCycle rejected: %s",e.what());return rclcpp_action::GoalResponse::REJECT;}
          if(goal->execute && get_parameter("repeat_cycles").as_bool()){
            try{rearm_settings().validate();}catch(const std::exception &e){RCLCPP_ERROR(get_logger(),"RunCycle rejected: %s",e.what());return rclcpp_action::GoalResponse::REJECT;}
            if(!plan.pickup || !plan.deposit){
              RCLCPP_ERROR(get_logger(),"Repeat mode requires the full dock_clean_undock procedure");
              return rclcpp_action::GoalResponse::REJECT;
            }
          }
          if(plan.deposit &&
             ((!plan.manual && !(plan.pickup?tool_detached_:tool_attached_)) || !rack_client_->service_is_ready() || !return_client_->action_server_is_ready() ||
              (plan.pickup && !pick_client_->action_server_is_ready()))) {
            RCLCPP_ERROR(get_logger(),"RunCycle rejected: verify initial tool state (parked for pickup cycle) and rack/tool servers");
            return rclcpp_action::GoalResponse::REJECT;
          }
          if(goal->execute && plan.manual && get_parameter("enable_tool_return").as_bool() && !prepare_client_->service_is_ready()){
            RCLCPP_ERROR(get_logger(),"RunCycle rejected: tool state preparation service is unavailable");return rclcpp_action::GoalResponse::REJECT;
          }
          if(contact_recovery_required_) {
            RCLCPP_ERROR(get_logger(),"RunCycle rejected: clear brush, then acknowledge /dental/supervisor/reset_after_stop after contact fault/cancellation");
            return rclcpp_action::GoalResponse::REJECT;
          }
          const auto treatment=get_parameter("treatment_mode").as_string();
          if(treatment!="noncontact" && treatment!="brush" && treatment!="brush_rehearsal")return rclcpp_action::GoalResponse::REJECT;
          if(treatment!="noncontact" && (!treat_client_->action_server_is_ready() ||
             (treatment=="brush" && goal->execute && get_parameter("robot_mode").as_string()=="real" &&
              !get_parameter("allow_real_contact_execution").as_bool()))) {
            RCLCPP_ERROR(get_logger(),"RunCycle rejected: contact server unavailable or real contact permission disabled");
            return rclcpp_action::GoalResponse::REJECT;
          }
          if (motion_stop_unconfirmed_) {
            RCLCPP_ERROR(get_logger(), "RunCycle rejected: previous motion stop is unconfirmed; verify stopped before acknowledging /dental/supervisor/reset_after_stop");
            return rclcpp_action::GoalResponse::REJECT;
          }
          if (goal->execute &&
              !get_parameter("allow_execution_requests").as_bool()) {
            RCLCPP_WARN(get_logger(), "RunCycle rejected: allow_execution_requests=false");
            return rclcpp_action::GoalResponse::REJECT;
          }
          if (goal->execute &&
              get_parameter("robot_mode").as_string() == "real" &&
              (!get_parameter("brush_tip_calibrated").as_bool() ||
               !get_parameter("marker_layout_verified").as_bool() ||
               !get_parameter("workcell_calibrated").as_bool())) {
            RCLCPP_ERROR(get_logger(), "RunCycle rejected: real verification flags: brush_tip_calibrated=%d, marker_layout_verified=%d, workcell_calibrated=%d",
                get_parameter("brush_tip_calibrated").as_bool(),
                get_parameter("marker_layout_verified").as_bool(),
                get_parameter("workcell_calibrated").as_bool());
            return rclcpp_action::GoalResponse::REJECT;
          }
          const bool motion_ready=motion_client_->action_server_is_ready();
          const bool inspection_ready=inspect_client_->action_server_is_ready();
          const bool selection_ready=select_client_->service_is_ready();
          const bool workcell_ready=jaw_lock_client_->service_is_ready();
          if (!motion_ready || !inspection_ready || !selection_ready || !workcell_ready) {
            RCLCPP_WARN(get_logger(), "RunCycle rejected: dependencies ready: motion=%d, inspection=%d, target_selection=%d, workcell_lock=%d",
                motion_ready,inspection_ready,selection_ready,workcell_ready);
            return rclcpp_action::GoalResponse::REJECT;
          }
          if (busy_.exchange(true)) {
            RCLCPP_WARN(get_logger(), "RunCycle rejected: supervisor busy with another motion or cycle");
            return rclcpp_action::GoalResponse::REJECT;
          }
          begin_request(id);
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<RunCycleHandle> handle) {
          cancel_request(handle->get_goal_id());
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<RunCycleHandle> handle) {
          auto self =
              std::static_pointer_cast<SupervisorNode>(shared_from_this());
          std::thread([self, handle]() { self->run_cycle(handle); }).detach();
        });

    recovery_group_=create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    reset_srv_=create_service<AcquireRack>("/dental/supervisor/reset_after_stop",
        [this](const std::shared_ptr<AcquireRack::Request>,std::shared_ptr<AcquireRack::Response> res){
          reset_after_stop(res);
        },rmw_qos_profile_services_default,recovery_group_);

    RCLCPP_INFO(get_logger(), "Supervisor ready (execution requests %s)",
                get_parameter("allow_execution_requests").as_bool()
                    ? "enabled"
                    : "disabled");
  }

private:
  struct CyclePlan {bool pickup=false,deposit=false,manual=false;};
  struct CycleCancelled : std::runtime_error {using std::runtime_error::runtime_error;};
  dental_supervisor::RearmSettings rearm_settings() const {
    return {get_parameter("repeat_loss_s").as_double(),get_parameter("repeat_translation_m").as_double(),
            get_parameter("repeat_rotation_rad").as_double(),get_parameter("repeat_countdown_s").as_double()};
  }
  static dental_supervisor::RearmPose rearm_pose(const geometry_msgs::msg::Pose &p){
    return {{p.position.x,p.position.y,p.position.z},{p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w}};
  }
  void verify_repeat_permissions(const std::string &treatment){
    if(contact_recovery_required_ || motion_stop_unconfirmed_)
      throw std::runtime_error("Repeat stopped: motion/contact recovery is required");
    if(!get_parameter("allow_execution_requests").as_bool())
      throw std::runtime_error("Repeat stopped: execution permission was disabled");
    if(get_parameter("treatment_mode").as_string()!=treatment)
      throw std::runtime_error("Repeat stopped: treatment mode changed; send a new request");
    if(get_parameter("robot_mode").as_string()=="real"){
      if(!get_parameter("brush_tip_calibrated").as_bool() || !get_parameter("marker_layout_verified").as_bool() ||
         !get_parameter("workcell_calibrated").as_bool())
        throw std::runtime_error("Repeat stopped: real verification flags were disabled");
      if(treatment=="brush" && !get_parameter("allow_real_contact_execution").as_bool())
        throw std::runtime_error("Repeat stopped: contact execution permission was disabled");
    }
  }
  bool wait_for_next_jaw(const std::shared_ptr<RunCycleHandle> &handle,
                        const geometry_msgs::msg::PoseStamped &previous,uint32_t treated,const std::string &treatment){
    dental_supervisor::CycleRearm rearm(rearm_pose(previous.pose),rearm_settings());
    const auto not_before=now().nanoseconds();
    std::string announced;
    while(rclcpp::ok()){
      check_cancel();
      if(!get_parameter("repeat_cycles").as_bool())return false;
      verify_repeat_permissions(treatment);
      dental_interfaces::msg::JawTracking tracking;
      geometry_msgs::msg::PoseStamped pose;
      bool stable;
      {
        std::lock_guard<std::mutex> lock(jaw_mutex_);
        tracking=tracking_;pose=jaw_pose_;stable=jaw_stable_;
      }
      const auto captured=rclcpp::Time(tracking.header.stamp).nanoseconds();
      const double age=(now().nanoseconds()-captured)/1e9;
      const auto pose_stamp=rclcpp::Time(pose.header.stamp).nanoseconds();
      const double pose_age=(now().nanoseconds()-pose_stamp)/1e9;
      const bool fresh=tracking.header.frame_id=="base_link" && captured>not_before && age>=-.1 && age<.8;
      const bool accepted=stable && pose.header.frame_id=="base_link" && pose_stamp>not_before && pose_age>=-.1 && pose_age<2.;
      const auto state=rearm.observe(captured/1e9,fresh,tracking.state==tracking.OCCLUDED,
          tracking.state==tracking.TRACKING && tracking.marker_count>=(tracking.edge_localisation?3:4),
          accepted,rearm_pose(pose.pose));
      using Phase=dental_supervisor::RearmPhase;
      std::string phase;
      if(!fresh)phase="WAITING_FOR_FRESH_JAW_TRACKING";
      else if(state==Phase::WaitingForLoss)phase="WAITING_FOR_JAW_REMOVAL";
      else if(state==Phase::ConfirmingLoss)phase="CONFIRMING_JAW_LOSS";
      else if(state==Phase::WaitingForChangedPose)phase="WAITING_FOR_CHANGED_JAW";
      else if(state==Phase::Countdown)phase="RESTART_IN_"+std::to_string(static_cast<int>(std::ceil(rearm.remaining_s())))+"S";
      else return true;
      if(phase!=announced){cycle_phase(handle,phase,treated);announced=phase;}
      std::unique_lock<std::mutex> lock(jaw_mutex_);jaw_cv_.wait_for(lock,std::chrono::milliseconds(100));
    }
    throw std::runtime_error("Shutdown while waiting for the next jaw");
  }
  CyclePlan cycle_plan(const RunCycle::Goal &goal) const {
    const bool enabled=get_parameter("enable_tool_return").as_bool();
    if(goal.procedure.empty())return {enabled && get_parameter("pickup_before_cleaning").as_bool(),enabled,false};
    if(goal.procedure=="clean_only")return {false,false,true};
    if(goal.procedure!="dock_clean_undock" && goal.procedure!="clean_undock")
      throw std::runtime_error("procedure must be dock_clean_undock, clean_undock, clean_only, or empty for configured behaviour");
    if(!enabled)throw std::runtime_error("This procedure requires enable_tool_return=true at launch");
    return {goal.procedure=="dock_clean_undock",true,true};
  }
  void begin_request(const rclcpp_action::GoalUUID &id) {
    std::lock_guard<std::mutex> lock(cancel_mutex_);request_id_=id;
    cancel_token_=std::make_shared<std::atomic<bool>>(false);user_cancel_requested_=false;forwarded_goal_.reset();
  }
  std::shared_ptr<std::atomic<bool>> token() {
    std::lock_guard<std::mutex> lock(cancel_mutex_);return cancel_token_;
  }
  bool cancelled(){return token()->load();}
  void check_cancel(){if(cancelled())throw CycleCancelled("Cancellation requested; no further waypoints or servo operations will be dispatched");}
  void cancel_request(const rclcpp_action::GoalUUID &id) {
    MoveClientHandle::SharedPtr forwarded;
    {std::lock_guard<std::mutex> lock(cancel_mutex_);if(id!=request_id_)return;user_cancel_requested_=true;cancel_token_->store(true);forwarded=forwarded_goal_.lock();}
    if(forwarded)motion_client_->async_cancel_goal(forwarded);
    jaw_cv_.notify_all();
  }
  void pause(double seconds) {
    const auto end=std::chrono::steady_clock::now()+std::chrono::duration<double>(seconds);
    while(std::chrono::steady_clock::now()<end){check_cancel();std::this_thread::sleep_for(std::chrono::milliseconds(20));}
    check_cancel();
  }
  template<class Action>
  auto action_options(const typename rclcpp_action::Client<Action>::SharedPtr &client,bool actuator=false) {
    typename rclcpp_action::Client<Action>::SendGoalOptions options;
    const auto context=token();const auto generation=++command_generation_;
    options.goal_response_callback=[this,client,context,generation,actuator](typename rclcpp_action::ClientGoalHandle<Action>::SharedPtr accepted){
      if(accepted && context->load())client->async_cancel_goal(accepted);
      if(!accepted && actuator){
        std::lock_guard<std::mutex> lock(cancel_mutex_);
        if(cancel_token_==context && command_generation_==generation)motion_stop_unconfirmed_=false;
      }
    };
    options.result_callback=[this,context,generation,actuator](const typename rclcpp_action::ClientGoalHandle<Action>::WrappedResult &response){
      std::lock_guard<std::mutex> lock(cancel_mutex_);
      if(cancel_token_!=context || command_generation_!=generation)return;
      if(actuator)motion_stop_unconfirmed_=false;
      if constexpr(std::is_same_v<Action,Treat>){
        if(response.result && response.result->contact_started &&
           (context->load() || !response.result->success))contact_recovery_required_=true;
      }
    };
    return options;
  }
  template <typename Future>
  auto await(Future &future, int seconds, const std::string &what,bool interruptible=true) {
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(seconds);
    while(future.wait_for(std::chrono::milliseconds(25))!=std::future_status::ready){
      if(interruptible)check_cancel();
      if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error(what+" timed out; no further robot goals will be sent");
    }
    if(interruptible)check_cancel();
    return future.get();
  }
  void reset_after_stop(const std::shared_ptr<AcquireRack::Response> &res) {
          if(busy_.exchange(true)){res->message="Cycle/motion is still active; wait for its terminal result";return;}
          try{
            if(motion_stop_unconfirmed_)throw std::runtime_error("Previous child motion/tool stop is still unconfirmed; wait for its terminal result before acknowledging recovery");
            if(!motion_reset_client_->service_is_ready())throw std::runtime_error("Motion recovery service unavailable");
            auto future=motion_reset_client_->async_send_request(std::make_shared<AcquireRack::Request>());
            auto reply=await(future,8,"Stationary motion recovery",false);
            if(!reply->success)throw std::runtime_error(reply->message);
            if(!lock_jaw(false))throw std::runtime_error("Cannot unlock jaw after stationary recovery");
            {
              std::lock_guard<std::mutex> lock(cancel_mutex_);
              cancel_token_->store(true);cancel_token_=std::make_shared<std::atomic<bool>>(false);
              forwarded_goal_.reset();++command_generation_;user_cancel_requested_=false;
            }
            contact_recovery_required_=false;motion_stop_unconfirmed_=false;
            res->success=true;res->message="Operator-confirmed brush clear; stationary recovery acknowledged. Prepare the physical tool for the next procedure";
          }catch(const std::exception &e){res->message=e.what();}
          busy_=false;
  }
  void cycle_phase(const std::shared_ptr<RunCycleHandle> &handle,
                   const std::string &phase, uint32_t count) {
    check_cancel();
    auto feedback = std::make_shared<RunCycle::Feedback>();
    feedback->phase = phase;
    feedback->treated_count = count;
    handle->publish_feedback(feedback);
  }
  bool lock_jaw(bool enabled) {
    auto request = std::make_shared<Lock::Request>();
    request->data = enabled;
    auto future = jaw_lock_client_->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
      jaw_lock_client_->remove_pending_request(future);
      throw std::runtime_error("Jaw lock service timed out");
    }
    return future.get()->success;
  }
  geometry_msgs::msg::PoseStamped wait_for_jaw(int64_t not_before=0,int markers=3,bool inspection=false) {
    const auto end =
        std::chrono::steady_clock::now() + std::chrono::seconds(12);
    std::string reason="No tracking data received";
    std::unique_lock<std::mutex> lock(jaw_mutex_);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
      check_cancel();
      const double age =
          (now() - rclcpp::Time(jaw_pose_.header.stamp)).seconds();
      if (jaw_stable_ && jaw_pose_.header.frame_id == "base_link" &&
          age >= -.1 && age < 2. && rclcpp::Time(jaw_pose_.header.stamp).nanoseconds()>not_before &&
          tracking_.state==tracking_.TRACKING && tracking_.marker_count>=(tracking_.edge_localisation?3:markers) &&
          (!inspection || tracking_.inspection_ready) &&
          rclcpp::Time(tracking_.header.stamp).nanoseconds()>not_before &&
          (now()-rclcpp::Time(tracking_.header.stamp)).seconds()<.8)
        return jaw_pose_;
      const double tracking_age=rclcpp::Time(tracking_.header.stamp).nanoseconds()>0
          ?(now()-rclcpp::Time(tracking_.header.stamp)).seconds():-1.;
      std::ostringstream detail;
      detail<<(tracking_.edge_localisation?"edges ":"markers ")<<static_cast<int>(tracking_.marker_count)<<"/"<<(tracking_.edge_localisation?3:markers)
            <<", stable="<<(jaw_stable_?"true":"false")
            <<", tracking state="<<static_cast<int>(tracking_.state)
            <<", tracking age="<<tracking_age<<" s, scene age="
            <<(rclcpp::Time(jaw_pose_.header.stamp).nanoseconds()>0?age:-1.)<<" s";
      if(rclcpp::Time(jaw_pose_.header.stamp).nanoseconds()<=not_before ||
         rclcpp::Time(tracking_.header.stamp).nanoseconds()<=not_before)
        detail<<", waiting for observations captured after overview";
      if(inspection)detail<<", inspection validation="<<(tracking_.inspection_ready?"true":"false");
      if(!tracking_.detail.empty())detail<<"; "<<tracking_.detail;
      reason=detail.str();
      if(std::chrono::steady_clock::now()>end-std::chrono::seconds(10))
        RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),3000,"Jaw acquisition waiting: %s",reason.c_str());
      jaw_cv_.wait_for(lock, std::chrono::milliseconds(100));
    }
    throw std::runtime_error("No fresh settled jaw accepted by workcell: "+reason);
  }
  tf2::Transform link_transform(const std::string &from) {
    const auto message = tf_buffer_->lookupTransform(
        "tool0", from, tf2::TimePointZero, tf2::durationFromSec(1));
    tf2::Transform transform;
    tf2::fromMsg(message.transform, transform);
    return transform;
  }
  static tf2::Matrix3x3 facing(const tf2::Vector3 &outward,
                               const tf2::Vector3 &hint) {
    const auto z = -outward.normalized();
    auto x = hint - z * hint.dot(z);
    if (x.length2() < 1e-6)
      x = tf2::Vector3(0, 1, 0) - z * z.y();
    x.normalize();
    const auto y = z.cross(x).normalized();
    x = y.cross(z).normalized();
    return tf2::Matrix3x3(x.x(), y.x(), z.x(), x.y(), y.y(), z.y(), x.z(),
                          y.z(), z.z());
  }
  geometry_msgs::msg::PoseStamped
  tool_pose(const tf2::Transform &desired,
            const tf2::Transform &tool_from_tip) {
    const auto transform = desired * tool_from_tip.inverse();
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "base_link";
    pose.pose.position.x = transform.getOrigin().x();
    pose.pose.position.y = transform.getOrigin().y();
    pose.pose.position.z = transform.getOrigin().z();
    pose.pose.orientation = tf2::toMsg(transform.getRotation());
    return pose;
  }
  void move(const geometry_msgs::msg::PoseStamped &pose, bool execute,
            const std::string &mode,
            const geometry_msgs::msg::PoseStamped &continuation = geometry_msgs::msg::PoseStamped(),
            bool require_tracking=true) {
    check_cancel();
    if (require_tracking && !jaw_stable_)
      throw std::runtime_error("Jaw moved/scene lost stability; cycle stopped");
    MoveAction::Goal goal;
    goal.target_pose = pose;
    goal.execute = execute;
    goal.planning_mode = mode;
    goal.cartesian_continuation = continuation;
    motion_stop_unconfirmed_ = execute;
    auto future = motion_client_->async_send_goal(goal,action_options<MoveAction>(motion_client_,true));
    auto accepted = await(future, 10, "Motion acceptance");
    if (!accepted) {
      motion_stop_unconfirmed_ = false;
      throw std::runtime_error("Motion rejected a cycle waypoint");
    }
    auto result_future = motion_client_->async_get_result(accepted);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
    while (result_future.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
      if (cancelled() || (require_tracking && !jaw_stable_) || std::chrono::steady_clock::now() > deadline) {
        const bool lost = require_tracking && !jaw_stable_;
        auto cancellation = motion_client_->async_cancel_goal(accepted);
        (void)cancellation;
        if (result_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
          throw std::runtime_error("Motion stop not confirmed; jaw scene remains locked");
        result_future.get();
        motion_stop_unconfirmed_ = false;
        check_cancel();
        throw std::runtime_error(lost ? "Jaw tracking invalidated during motion; active goal cancelled" :
                                      "Motion timed out and was cancelled");
      }
    }
    auto response = result_future.get();
    motion_stop_unconfirmed_ = false;
    check_cancel();
    if (require_tracking && !jaw_stable_)
      throw std::runtime_error("Jaw tracking invalidated as motion completed; cycle stopped");
    if (response.code != rclcpp_action::ResultCode::SUCCEEDED ||
        !response.result || !response.result->success ||
        !response.result->planned || response.result->executed != execute)
      throw std::runtime_error(response.result ? response.result->message
                                               : "Missing motion result");
  }
  void brush(const dental_interfaces::msg::DentalTarget &target,bool rehearsal) {
    check_cancel();
    const double configured_timeout=get_parameter("brushing_timeout_s").as_double();
    if(!std::isfinite(configured_timeout)||configured_timeout<30||configured_timeout>1800)
      throw std::runtime_error("brushing_timeout_s must be between 30 and 1800 seconds");
    Treat::Goal goal;goal.target=target;goal.tool_id="toothbrush";goal.execute=true;
    goal.noncontact_rehearsal=rehearsal;
    motion_stop_unconfirmed_=true;
    auto future=treat_client_->async_send_goal(goal,action_options<Treat>(treat_client_,true));
    auto accepted=await(future,10,"Brushing acceptance");
    if(!accepted){motion_stop_unconfirmed_=false;throw std::runtime_error("Brushing request rejected");}
    auto result_future=treat_client_->async_get_result(accepted);
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::duration<double>(configured_timeout);
    while(result_future.wait_for(std::chrono::milliseconds(50))!=std::future_status::ready){
      if(cancelled() || !jaw_stable_ || std::chrono::steady_clock::now()>deadline){
        auto cancellation=treat_client_->async_cancel_goal(accepted);(void)cancellation;
        if(result_future.wait_for(std::chrono::seconds(5))!=std::future_status::ready){
          contact_recovery_required_=true;
          throw std::runtime_error("Brush stop unconfirmed; verify stopped and physically clear the brush before acknowledging recovery");
        }
        break;
      }
    }
    const auto response=result_future.get();
    motion_stop_unconfirmed_=false;
    if(cancelled()){
      if(!response.result || response.result->contact_started)contact_recovery_required_=true;
      check_cancel();
    }
    if(response.code!=rclcpp_action::ResultCode::SUCCEEDED || !response.result ||
       !response.result->success || !response.result->planned || !response.result->executed){
      if(!response.result || response.result->contact_started)contact_recovery_required_=true;
      throw std::runtime_error(response.result?response.result->message:"Missing brushing result");
    }
  }
  dental_interfaces::msg::DentalFindingArray
  inspect(const std::shared_ptr<RunCycleHandle> &cycle,int treated) {
    const int attempts=get_parameter("inspection_retry_attempts").as_int();
    if(attempts<1 || attempts>3)throw std::runtime_error("inspection_retry_attempts must be 1-3");
    for(int attempt=1;attempt<=attempts;++attempt){
      if(!jaw_stable_)throw std::runtime_error("Jaw scene invalidated before inspection");
      Inspect::Goal goal;goal.region_id=cycle->get_goal()->region_id;
      check_cancel();
      auto future=inspect_client_->async_send_goal(goal,action_options<Inspect>(inspect_client_));
      auto accepted=await(future,5,"Inspection acceptance");
      if(!accepted)throw std::runtime_error("Inspection rejected");
      auto result_future=inspect_client_->async_get_result(accepted);
      const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(12);
      while(result_future.wait_for(std::chrono::milliseconds(25))!=std::future_status::ready){
        if(cancelled()){
          inspect_client_->async_cancel_goal(accepted);
          result_future.wait_for(std::chrono::seconds(3));check_cancel();
        }
        if(std::chrono::steady_clock::now()>end){inspect_client_->async_cancel_goal(accepted);throw std::runtime_error("Inspection result timed out");}
      }
      auto response=result_future.get();check_cancel();
      if(response.code==rclcpp_action::ResultCode::SUCCEEDED && response.result && response.result->success)
        return response.result->findings;
      const std::string reason=response.result?response.result->message:"Missing inspection result";
      const bool transient=response.code==rclcpp_action::ResultCode::ABORTED &&
          (reason.rfind("Insufficient registered surface depth:",0)==0 ||
           reason.rfind("Unstable tooth depth:",0)==0 ||
           reason.rfind("Insufficient stable jaw-base depth reference:",0)==0 ||
           reason.rfind("Jaw-base depth datum inconsistent:",0)==0 ||
           reason.rfind("Camera moved during inspection batch;",0)==0 ||
           reason.rfind("No three fresh synchronised RGB-D/CameraInfo frames received",0)==0 ||
           reason=="Fused RGB-D batch is stale");
      if(!transient)throw std::runtime_error(reason);
      if(attempt==attempts)
        throw std::runtime_error(reason+" (after "+std::to_string(attempts)+" fresh inspection batches)");
      RCLCPP_WARN(get_logger(),"Inspection batch %d/%d rejected; taking a fresh stationary batch: %s",
                  attempt,attempts,reason.c_str());
      cycle_phase(cycle,"RETRYING_INSPECTION_"+std::to_string(attempt+1),treated);
      pause(.3);
    }
    throw std::runtime_error("Inspection attempts exhausted");
  }
  void change_tool(const std::shared_ptr<RunCycleHandle> &handle,
                   const rclcpp_action::Client<Tool>::SharedPtr &client,
                   const std::string &label, int treated) {
    Tool::Goal goal;goal.tool_id="brush";
    check_cancel();
    auto options=action_options<Tool>(client,true);const auto context=token();
    options.feedback_callback=[handle,treated,context](auto,const std::shared_ptr<const Tool::Feedback> f){
      if(context->load())return;
      auto feedback=std::make_shared<RunCycle::Feedback>();feedback->phase=f->phase;feedback->treated_count=treated;handle->publish_feedback(feedback);
    };
    motion_stop_unconfirmed_=true;
    auto future=client->async_send_goal(goal,options);
    auto accepted=await(future,8,label+" acceptance");
    if(!accepted){motion_stop_unconfirmed_=false;throw std::runtime_error(label+" rejected");}
    auto completed=client->async_get_result(accepted);
    const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(360);
    while(completed.wait_for(std::chrono::milliseconds(25))!=std::future_status::ready){
      if(cancelled()){
        client->async_cancel_goal(accepted);
        if(completed.wait_for(std::chrono::seconds(10))!=std::future_status::ready)
          throw CycleCancelled("Tool cancellation requested; stop confirmation still pending; jaw scene remains locked");
        break;
      }
      if(std::chrono::steady_clock::now()>end){client->async_cancel_goal(accepted);throw std::runtime_error(label+" timed out; stop confirmation pending");}
    }
    const auto response=completed.get();
    motion_stop_unconfirmed_=false;
    check_cancel();
    if(response.code!=rclcpp_action::ResultCode::SUCCEEDED || !response.result || !response.result->success)
      throw std::runtime_error(response.result?response.result->message:"Missing "+label+" result");
  }

  void run_cycle(const std::shared_ptr<RunCycleHandle> &handle) {
    struct Guard {
      std::atomic<bool> &busy;
      bool owns=true;
      void release(){if(owns){owns=false;busy=false;}}
      ~Guard() { release(); }
    } guard{busy_};
    auto result = std::make_shared<RunCycle::Result>();
    bool locked = false;
    const auto plan=cycle_plan(*handle->get_goal());
    const auto treatment=get_parameter("treatment_mode").as_string();
    const bool brushing=treatment!="noncontact",rehearsal=treatment=="brush_rehearsal";
    const bool repeat_request=handle->get_goal()->execute && get_parameter("repeat_cycles").as_bool();
    uint64_t completed_cycles=0;
    try {
      if(repeat_request && (!plan.pickup || !plan.deposit))
        throw std::runtime_error("Repeat mode requires the full dock_clean_undock procedure");
      for(;;){
      result=std::make_shared<RunCycle::Result>();
      if(repeat_request)verify_repeat_permissions(treatment);
      const bool execute = handle->get_goal()->execute;
      if(completed_cycles>0 && !tool_detached_)
        throw std::runtime_error("Repeat stopped: tool is no longer confirmed parked/detached");
      if(execute && completed_cycles==0 && plan.manual && get_parameter("enable_tool_return").as_bool()){
        cycle_phase(handle,"PREPARING_TOOL_STATE",0);
        auto request=std::make_shared<Lock::Request>();request->data=!plan.pickup;
        auto future=prepare_client_->async_send_request(request);
        auto response=await(future,8,"Operator-confirmed tool setup",false);check_cancel();
        if(!response->success)throw std::runtime_error(response->message);
        const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
        while(!(plan.pickup?tool_detached_:tool_attached_)){
          if(std::chrono::steady_clock::now()>end)throw std::runtime_error("Confirmed tool state has not reached the supervisor");
          pause(.02);
        }
      }
      if(execute && plan.deposit && !plan.pickup){
        if(!serial_ready_client_->service_is_ready())throw std::runtime_error("Tool serial readiness service unavailable");
        auto future=serial_ready_client_->async_send_request(std::make_shared<AcquireRack::Request>());
        auto response=await(future,5,"Tool serial readiness",false);check_cancel();
        if(!response->success)throw std::runtime_error(response->message);
      }
      lock_jaw(false);  // Overview is the explicit live-localisation stage of each cycle.
      cycle_phase(handle,"MOVING_TO_OVERVIEW",0);
      const auto position=get_parameter("overview_position_m").as_double_array();
      // Reproduce the captured optical pose. Profiles without a quaternion
      // retain the established mount-azimuth convention.
      const auto optical_frame=get_parameter("wrist_optical_frame").as_string();
      const auto tool_from_optical=link_transform(optical_frame);
      const auto orientation=get_parameter("overview_orientation_xyzw").as_double_array();
      tf2::Matrix3x3 overview_rotation;
      if(orientation.empty()) {
        const auto tool_from_mount=link_transform(get_parameter("overview_mount_frame").as_string());
        const auto offset=tool_from_optical.getBasis().transpose()*tool_from_mount.getOrigin();
        const double azimuth=get_parameter("overview_mount_azimuth_rad").as_double();
        if(!std::isfinite(azimuth) || std::hypot(offset.x(),offset.y())<.001)
          throw std::runtime_error("Overview needs a finite mount azimuth and a calibrated lateral camera offset");
        const double yaw=azimuth+std::atan2(offset.y(),offset.x());
        overview_rotation=facing(tf2::Vector3(0,0,1),tf2::Vector3(std::cos(yaw),std::sin(yaw),0));
      } else {
        if(orientation.size()!=4 || !std::all_of(orientation.begin(),orientation.end(),[](double v){return std::isfinite(v);}))
          throw std::runtime_error("overview_orientation_xyzw must contain a finite quaternion");
        tf2::Quaternion rotation(orientation[0],orientation[1],orientation[2],orientation[3]);
        if(std::abs(rotation.length()-1.)>.01)throw std::runtime_error("Overview quaternion must have unit length");
        overview_rotation=tf2::Matrix3x3(rotation.normalized());
        if(overview_rotation.getColumn(2).z()>=0)throw std::runtime_error("Overview camera must face the table");
      }
      const tf2::Transform overview(overview_rotation,tf2::Vector3(position[0],position[1],position[2]));
      // Bootstrap uses the existing table/boundary scene, before the jaw can be observed.
      move(tool_pose(overview,tool_from_optical),
           execute,"ompl",geometry_msgs::msg::PoseStamped(),false);
      if(!execute && (!jaw_stable_ || plan.pickup)){
        result->success=true;
        result->message="Plan-only overview checked; camera has not moved, so jaw acquisition/inspection was not performed";
        guard.release();handle->succeed(result);return;
      }
      int64_t acquired_after=0;
      if(execute){
        pause(get_parameter("overview_settle_s").as_double());
        acquired_after=now().nanoseconds();
      }
      cycle_phase(handle, "LOCALISING_JAW", 0);
      auto jaw = wait_for_jaw(acquired_after,4);
      for (int i = 0; i < 15 && !locked; ++i) {
        locked = lock_jaw(true);
        if (!locked)
          pause(.2);
      }
      if (!locked)
        throw std::runtime_error("Jaw scene could not be locked");
      {
        std::lock_guard<std::mutex> lock(jaw_mutex_);
        jaw = jaw_pose_;
      }
      const auto overview_jaw=jaw;
      if(execute && plan.deposit) {
        cycle_phase(handle,"COARSE_LOCALISING_RACK",0);
        auto future=rack_client_->async_send_request(std::make_shared<AcquireRack::Request>());
        const auto response=await(future,15,"Coarse rack acquisition",false);check_cancel();
        if(!response->success)throw std::runtime_error(response->message);
      }
      if(execute && plan.pickup) {
        cycle_phase(handle,"PICKING_TOOL",0);
        change_tool(handle,pick_client_,"Tool pickup",0);
      }
      tf2::Transform base_from_jaw;
      tf2::fromMsg(jaw.pose, base_from_jaw);
      auto normal = base_from_jaw.getBasis().getColumn(2).normalized();
      auto tangent = base_from_jaw.getBasis().getColumn(0).normalized();
      // Keep the jaw's long axis across the wide image dimension. The two
      // opposite image headings are equivalent; select the nearer one to avoid
      // adding an unnecessary half-turn of the wrist.
      auto incoming_axis=overview.getBasis().getColumn(0);
      if(execute){
        tf2::Transform current_camera;
        tf2::fromMsg(tf_buffer_->lookupTransform("base_link",optical_frame,tf2::TimePointZero,
            tf2::durationFromSec(1)).transform,current_camera);
        incoming_axis=current_camera.getBasis().getColumn(0);
      }
      const auto inspection_axis=tangent.dot(incoming_axis)<0?-tangent:tangent;
      tangent=inspection_axis;
      tf2::Transform camera_pose(
          facing(normal, inspection_axis),
          base_from_jaw * tf2::Vector3(0, .005, .026) +
              normal * get_parameter("inspection_height_m").as_double());
      auto inspection = tool_pose(
          camera_pose,
          link_transform(get_parameter("wrist_optical_frame").as_string()));
      cycle_phase(handle, "MOVING_TO_INSPECTION", 0);
      move(inspection, execute, "view");
      if(execute) {
        // The motion node may choose the opposite equivalent image heading.
        // Return to the executed pose after treatment, not the original proposal.
        // Wait for a post-completion robot sample, rather than retaining a
        // delayed TF from the last part of the transit.
        const auto completed_at=now().nanoseconds();
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
        for(;;) {
          const auto measured=tf_buffer_->lookupTransform("base_link",optical_frame,tf2::TimePointZero,
              tf2::durationFromSec(.2));
          if(rclcpp::Time(measured.header.stamp).nanoseconds()>=completed_at){
            tf2::fromMsg(measured.transform,camera_pose);break;
          }
          if(std::chrono::steady_clock::now()>deadline)
            throw std::runtime_error("No fresh robot TF after inspection transit");
          pause(.02);
        }
        inspection=tool_pose(camera_pose,tool_from_optical);
        if(tangent.dot(camera_pose.getBasis().getColumn(0))<0)tangent=-tangent;
      }
      if(execute && get_parameter("refine_jaw_at_inspection").as_bool()) {
        cycle_phase(handle,"REFINING_JAW_AT_INSPECTION",0);
        pause(get_parameter("inspection_settle_s").as_double());
        if(!lock_jaw(false))throw std::runtime_error("Cannot enable close-view jaw refinement");
        locked=false;
        jaw=wait_for_jaw(now().nanoseconds(),4,true);
        locked=lock_jaw(true);
        if(!locked)throw std::runtime_error("Refined jaw scene could not be locked");
        {
          std::lock_guard<std::mutex> lock(jaw_mutex_);jaw=jaw_pose_;
        }
        tf2::fromMsg(jaw.pose,base_from_jaw);
        normal=base_from_jaw.getBasis().getColumn(2).normalized();
        tangent=base_from_jaw.getBasis().getColumn(0).normalized();
        if(tangent.dot(camera_pose.getBasis().getColumn(0))<0)tangent=-tangent;
      }
      std::map<std::string, int> attempts;
      bool inspection_complete=false;
      const int maximum = get_parameter("maximum_attempts").as_int();
      for (int round = 0; round < 31; ++round) {
        const double settle=get_parameter("inspection_settle_s").as_double();
        if(!std::isfinite(settle) || settle<0 || settle>5)
          throw std::runtime_error("inspection_settle_s must be between 0 and 5 seconds");
        if(execute && settle>0){
          cycle_phase(handle,"SETTLING_FOR_INSPECTION",result->treated_count);
          pause(settle);
        }
        cycle_phase(handle, "INSPECTING", result->treated_count);
        auto findings = inspect(handle,result->treated_count);
        if (!jaw_stable_)
          throw std::runtime_error("Jaw tracking lost during inspection");
        if(findings.findings.empty()){
          cycle_phase(handle,"CONFIRMING_CLEAN",result->treated_count);
          pause(.3);
          findings=inspect(handle,result->treated_count);
        }
        if (findings.findings.empty()) {
          inspection_complete=true;
          result->success = true;
          result->message = "Completed RGB-D inspection: no blemishes remain";
          break;
        }
        auto request = std::make_shared<Select::Request>();
        request->findings = findings;
        for (const auto &entry : attempts)
          if (entry.second >= maximum)
            request->excluded_tooth_ids.push_back(entry.first);
        auto future = select_client_->async_send_request(request);
        if (future.wait_for(std::chrono::seconds(5)) !=
            std::future_status::ready) {
          select_client_->remove_pending_request(future);
          throw std::runtime_error("Target selection timed out");
        }
        auto selected = future.get();
        if (!selected->success)
          throw std::runtime_error(selected->message);
        if (!selected->has_target) {
          inspection_complete=true;
          std::set<std::string> unresolved;
          for (const auto &f : findings.findings)
            unresolved.insert(f.tooth_id);
          std::ostringstream text;
          text << "Unresolved blemishes after at most " << maximum
               << (rehearsal?" rehearsal visits per tooth:":(brushing?" brushing attempts per tooth:":" non-contact attempts per tooth:"));
          for (const auto &id : unresolved)
            text << " " << id;
          result->message = text.str();
          break;
        }
        const auto &finding = selected->target.finding;
        tf2::Vector3 point(finding.position.x, finding.position.y,
                           finding.position.z);
        tf2::Vector3 outward(finding.surface_normal.x, finding.surface_normal.y,
                             finding.surface_normal.z);
        const auto rotation = facing(outward, tangent);
        const auto tool_from_tip = link_transform("dental_brush_tip");
        const auto approach = tool_pose(
            tf2::Transform(
                rotation,
                point +
                    outward * get_parameter("approach_distance_m").as_double()),
            tool_from_tip);
        const auto near = tool_pose(
            tf2::Transform(
                rotation,
                point +
                    outward * get_parameter("noncontact_gap_m").as_double()),
            tool_from_tip);
        cycle_phase(handle, "APPROACHING_" + finding.tooth_id,
                    result->treated_count);
        move(approach, execute, "ompl", near);
        if (!execute) {
          result->success = true;
          result->message = "Plan-only inspection/approach targets and guarded "
                            "Cartesian continuation checked; no motion or "
                            "reinspection performed";
          break;
        }
        cycle_phase(handle, "NONCONTACT_" + finding.tooth_id,
                    result->treated_count);
        move(near, execute, "cartesian");
        if(brushing){
          cycle_phase(handle,(rehearsal?"REHEARSING_":"BRUSHING_")+finding.tooth_id,result->treated_count);
          brush(selected->target,rehearsal);
        }
        if (execute) {
          ++attempts[finding.tooth_id];
          ++result->treated_count;
        }
        cycle_phase(handle, "RETRACTING", result->treated_count);
        move(approach, execute, "cartesian");
        cycle_phase(handle, "RETURNING_TO_INSPECTION", result->treated_count);
        move(inspection, execute, "ompl");
      }
      if (result->message.empty())
        result->message = "Cycle stopped at bounded inspection limit";
      if(execute && plan.deposit) {
        cycle_phase(handle,"RETURNING_TOOL",result->treated_count);
        change_tool(handle,return_client_,"Tool return",result->treated_count);
        cycle_phase(handle,"RETURNING_TO_OVERVIEW",result->treated_count);
        move(tool_pose(overview,tool_from_optical),true,"ompl",geometry_msgs::msg::PoseStamped(),false);
        result->message+="; tool deposited and empty arm returned to overview";
      }
      if(execute && plan.manual && !plan.deposit)result->message+="; tool retained at inspection";
      lock_jaw(false);
      locked = false;
      check_cancel();
      ++completed_cycles;
      if(!repeat_request || !get_parameter("repeat_cycles").as_bool())break;
      if(!plan.pickup || !plan.deposit || !tool_detached_)
        throw std::runtime_error("Repeat stopped: full tool return and empty arm must be confirmed");
      if(!inspection_complete)
        throw std::runtime_error(result->message);
      cycle_phase(handle,"CYCLE_COMPLETE_"+std::to_string(completed_cycles),result->treated_count);
      RCLCPP_INFO(get_logger(),"Repeat cycle %llu completed: %s; empty arm waiting at overview",
          static_cast<unsigned long long>(completed_cycles),result->message.c_str());
      if(!wait_for_next_jaw(handle,overview_jaw,result->treated_count,treatment))break;
      check_cancel();
      if(!get_parameter("repeat_cycles").as_bool())break;
      cycle_phase(handle,"STARTING_CYCLE_"+std::to_string(completed_cycles+1),0);
      }
      if(repeat_request)result->message+="; repeat mode ended after "+std::to_string(completed_cycles)+" completed cycles";
      guard.release();
      if (result->success)
        handle->succeed(result);
      else
        handle->abort(result);
    } catch (const std::exception &e) {
      const bool user_cancelled=user_cancel_requested_;
      token()->store(true); // A late acceptance after any failure must also be cancelled.
      if (locked && !motion_stop_unconfirmed_ && !contact_recovery_required_ && rclcpp::ok()) {
        try {
          lock_jaw(false);
        } catch (const std::exception &) {
        }
      }
      result->success = false;
      result->message =
          std::string(user_cancelled?"Cycle cancelled; no further motion requested: ":"Cycle stopped; no further motion requested: ") +
          e.what();
      guard.release();
      if (rclcpp::ok()) {
        if(user_cancelled) {
          while(rclcpp::ok() && !handle->is_canceling())std::this_thread::sleep_for(std::chrono::milliseconds(1));
          if(rclcpp::ok())handle->canceled(result);
        } else handle->abort(result);
      }
      RCLCPP_ERROR(get_logger(), "%s", result->message.c_str());
    }
  }

  void publish_phase(const std::shared_ptr<MoveServerHandle> &handle,
                     const std::string &phase) {
    auto feedback = std::make_shared<MoveAction::Feedback>();
    feedback->phase = phase;
    handle->publish_feedback(feedback);
  }

  void abort_motion(const std::shared_ptr<MoveServerHandle> &handle,
                    const std::string &reason) {
    token()->store(true);
    auto result = std::make_shared<MoveAction::Result>();
    result->success = false;
    result->planned = false;
    result->executed = false;
    result->message = reason;

    RCLCPP_ERROR(get_logger(), "%s", reason.c_str());

    busy_.store(false);
    if(handle->is_canceling())handle->canceled(result);
    else handle->abort(result);
  }

  void forward_motion(const std::shared_ptr<MoveServerHandle> &handle) {
    publish_phase(handle, "FORWARDING");

    RCLCPP_INFO(get_logger(), "Forwarding pose request to motion planner");

    auto options = rclcpp_action::Client<MoveAction>::SendGoalOptions();
    const auto context=token();motion_stop_unconfirmed_=handle->get_goal()->execute;

    // Called when the motion node accepts or rejects the goal.
    options.goal_response_callback =
        [this, handle,context](MoveClientHandle::SharedPtr motion_handle) {
          if (!motion_handle) {
            motion_stop_unconfirmed_=false;
            abort_motion(handle, "Motion node rejected the forwarded goal");
            return;
          }
          {std::lock_guard<std::mutex> lock(cancel_mutex_);forwarded_goal_=motion_handle;}
          if(context->load())motion_client_->async_cancel_goal(motion_handle);

          RCLCPP_INFO(get_logger(), "Motion node accepted forwarded goal");
        };

    // Forward motion-node feedback to our original caller.
    options.feedback_callback =
        [handle](MoveClientHandle::SharedPtr,
                 const std::shared_ptr<const MoveAction::Feedback> feedback) {
          auto forwarded = std::make_shared<MoveAction::Feedback>(*feedback);

          handle->publish_feedback(forwarded);
        };

    // Propagate the final planning result.
    options.result_callback =
        [this, handle,context](const MoveClientHandle::WrappedResult &response) {
          {std::lock_guard<std::mutex> lock(cancel_mutex_);if(cancel_token_!=context)return;}
          auto result = std::make_shared<MoveAction::Result>();

          if (response.result) {
            *result = *response.result;
          } else {
            result->message = "Motion node returned no result";
          }

          motion_stop_unconfirmed_=false;
          busy_.store(false);
          if(!handle->is_active())return;
          if(handle->is_canceling()) {
            result->success=false;result->message="Supervised motion cancelled; downstream motion returned a terminal result";
            handle->canceled(result);
          } else if (response.code == rclcpp_action::ResultCode::SUCCEEDED &&
              result->success) {
            RCLCPP_INFO(get_logger(), "Supervised motion planning succeeded");
            handle->succeed(result);
          } else {
            RCLCPP_ERROR(get_logger(), "Supervised motion planning failed: %s",
                         result->message.c_str());
            handle->abort(result);
          }

        };

    try {
      // Non-blocking request: executor remains available
      // for feedback, responses and future callbacks.
      motion_client_->async_send_goal(*handle->get_goal(), options);

    } catch (const std::exception &e) {
      abort_motion(handle, std::string("Failed to forward motion request: ") +
                               e.what());
    }
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<Inspect>::SharedPtr inspect_client_;
  rclcpp::Client<Select>::SharedPtr select_client_;
  rclcpp::Client<Lock>::SharedPtr jaw_lock_client_;
  rclcpp::Client<Lock>::SharedPtr prepare_client_;
  rclcpp::Client<AcquireRack>::SharedPtr rack_client_;
  rclcpp::Client<AcquireRack>::SharedPtr motion_reset_client_;
  rclcpp::Client<AcquireRack>::SharedPtr serial_ready_client_;
  rclcpp::Service<AcquireRack>::SharedPtr reset_srv_;
  rclcpp::CallbackGroup::SharedPtr recovery_group_;
  rclcpp_action::Client<Tool>::SharedPtr return_client_,pick_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tool_sub_;
  std::atomic<bool> tool_attached_{false},tool_detached_{false};
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr jaw_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stable_sub_;
  std::mutex jaw_mutex_;
  std::condition_variable jaw_cv_;
  geometry_msgs::msg::PoseStamped jaw_pose_;
  std::atomic<bool> jaw_stable_{false};
  dental_interfaces::msg::JawTracking tracking_;
  rclcpp::Subscription<dental_interfaces::msg::JawTracking>::SharedPtr tracking_sub_;
  std::atomic<bool> motion_stop_unconfirmed_{false};

  std::atomic<bool> busy_{false};

  std::atomic<bool> contact_recovery_required_{false};
  std::mutex cancel_mutex_;
  rclcpp_action::GoalUUID request_id_{};
  std::shared_ptr<std::atomic<bool>> cancel_token_=std::make_shared<std::atomic<bool>>(false);
  std::weak_ptr<MoveClientHandle> forwarded_goal_;
  std::atomic<uint64_t> command_generation_{0};
  std::atomic<bool> user_cancel_requested_{false};
  rclcpp_action::Client<Treat>::SharedPtr treat_client_;
  rclcpp_action::Client<MoveAction>::SharedPtr motion_client_;
  rclcpp_action::Server<MoveAction>::SharedPtr move_server_;
  rclcpp_action::Server<RunCycle>::SharedPtr run_cycle_server_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<SupervisorNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),3);
  executor.add_node(node);executor.spin();

  rclcpp::shutdown();
  return 0;
}
