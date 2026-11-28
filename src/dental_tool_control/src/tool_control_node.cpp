// ChangeTool action server for the custom end effector and the motorised tool rack.
//
// Two servos sit behind one Teensy (firmware/end_effector/servo_controller.ino):
//   channel 0  end effector key   UNLOCK / LOCK
//   channel 1  rack gripper       OPEN / HOLD / CLAMP   (one channel per station)
// Serial protocol, one line each way:
//   PC      -> Teensy : "S <ch> <angle>\n"
//   Teensy  -> PC     : "OK <ch> <angle>\n"  or  "ERR <reason>\n"
// A servo step only counts as done after the matching "OK". Both servos share the
// box 5V, so this node never moves two servos at the same time.
//
// ChangeTool goal:
//   tool_id = "<tool>"  return the held tool (if any), then pick <tool>
//   tool_id = "none"    return the held tool and leave the end effector empty
//
// Pick (Rack v11):  UNLOCK, rack OPEN, OMPL to approach, straight down to dock,
//                   rack CLAMP, LOCK, rack OPEN, straight up to approach.
// Return:           rack OPEN, OMPL to approach, straight down to dock, rack CLAMP,
//                   UNLOCK, straight up to approach, rack HOLD.
//
// Motion goes through MoveToPose (default /dental/supervisor/move_to_pose, which
// keeps the supervisor's execution permission check). Planning mode is carried
// by each MoveToPose goal. With use_motion=false, the integrated rack manager
// opens the rack and completes insertion before requesting this clamp/lock action.
//
// Bench services (no arm motion):
//   /dental/tools/lock        std_srvs/SetBool  true = LOCK, false = UNLOCK
//   /dental/tools/rack_clamp  std_srvs/SetBool  true = CLAMP, false = OPEN (bench_tool)
//
// robot_mode=fake: no serial port; servo steps are simulated with a delay.
// use_motion=false: skip every arm move (servo-only testing).
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "dental_interfaces/action/change_tool.hpp"
#include "dental_interfaces/action/move_to_pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace {
using Steady = std::chrono::steady_clock;

bool baudToSpeed(int baud, speed_t & speed) {
  switch (baud) {
    case 9600: speed = B9600; return true;
    case 19200: speed = B19200; return true;
    case 38400: speed = B38400; return true;
    case 57600: speed = B57600; return true;
    case 115200: speed = B115200; return true;
    default: return false;
  }
}

constexpr int kKeyMaxDeg = 55;     // current firmware KEY_SPAN; firmware owns KEY_REVERSED
constexpr int kServoMaxDeg = 180;  // node-side sanity limit; firmware enforces the real one
const char * kNoTool = "none";
const char * kUnknownTool = "unknown";
}  // namespace

class ToolControlNode final : public rclcpp::Node {
 public:
  using Action = dental_interfaces::action::ChangeTool;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using MoveAction = dental_interfaces::action::MoveToPose;
  using MoveGoalHandle = rclcpp_action::ClientGoalHandle<MoveAction>;
  using SetBool = std_srvs::srv::SetBool;

  ToolControlNode() : Node("tool_control") {
    mode_ = declare_parameter<std::string>("robot_mode", "fake");
    port_ = declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
    baud_ = declare_parameter<int>("baud_rate", 9600);
    ack_timeout_sec_ = declare_parameter<double>("ack_timeout_sec", 3.0);
    fake_move_sec_ = declare_parameter<double>("fake_move_sec", 1.0);
    open_on_goal_ = declare_parameter<bool>("open_serial_on_goal", false);

    key_channel_ = declare_parameter<int>("key_channel", 0);
    key_unlock_deg_ = declare_parameter<int>("key_unlock_deg", 0);
    key_lock_deg_ = declare_parameter<int>("key_lock_deg", 55);

    use_motion_ = declare_parameter<bool>("use_motion", true);
    use_rack_gripper_ = declare_parameter<bool>("use_rack_gripper", true);
    defer_rack_hold_ = declare_parameter<bool>("defer_rack_hold", false);
    motion_action_ = declare_parameter<std::string>(
        "motion_action", "/dental/supervisor/move_to_pose");
    motion_timeout_sec_ = declare_parameter<double>("motion_timeout_sec", 60.0);
    approach_height_m_ = declare_parameter<double>("approach_height_m", 0.12);

    tool_ids_ = declare_parameter<std::vector<std::string>>(
        "tool_ids", std::vector<std::string>{"brush"});
    for (const auto & id : tool_ids_) {
      declareTool(id);
    }
    bench_tool_ = declare_parameter<std::string>(
        "bench_tool", tool_ids_.empty() ? std::string() : tool_ids_.front());
    const auto initial_tool = declare_parameter<std::string>("initial_tool", kNoTool);

    validateParameters(initial_tool);

    // Latched so late subscribers still see which tool is held.
    current_pub_ = create_publisher<std_msgs::msg::String>(
        "/dental/tools/current", rclcpp::QoS(1).reliable().transient_local());
    setCurrent(initial_tool);

    if (mode_ == "real" && !open_on_goal_) {
      speed_t speed{};
      baudToSpeed(baud_, speed);
      openSerial(speed);
    }

    move_client_ = rclcpp_action::create_client<MoveAction>(this, motion_action_);

    server_ = rclcpp_action::create_server<Action>(
        this, "/dental/tools/change_tool",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal) {
          return handleGoal(*goal);
        },
        [](const std::shared_ptr<GoalHandle>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle> h) {
          if (worker_.joinable()) worker_.join();
          worker_ = std::thread([this, h]() {execute(h);});
        });

    lock_srv_ = create_service<SetBool>(
        "/dental/tools/lock",
        [this](const std::shared_ptr<SetBool::Request> req, std::shared_ptr<SetBool::Response> res) {
          benchServo(key_channel_, req->data ? key_lock_deg_ : key_unlock_deg_,
                     req->data ? "LOCK" : "UNLOCK", *res);
        });
    rack_srv_ = create_service<SetBool>(
        "/dental/tools/rack_clamp",
        [this](const std::shared_ptr<SetBool::Request> req, std::shared_ptr<SetBool::Response> res) {
          const auto & t = tools_.at(bench_tool_);
          benchServo(t.rack_channel, req->data ? t.rack_clamp_deg : t.rack_open_deg,
                     std::string("rack ") + (req->data ? "CLAMP" : "OPEN") + " (" + bench_tool_ + ")",
                     *res);
        });
    rack_hold_srv_=create_service<std_srvs::srv::Trigger>("/dental/tools/rack_hold",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> res){
          const auto &tool=tools_.at(bench_tool_);SetBool::Response reply;
          benchServo(tool.rack_channel,tool.rack_hold_deg,"rack HOLD ("+bench_tool_+")",reply);
          res->success=reply.success;res->message=reply.message;
        });
    assume_srv_=create_service<SetBool>("/dental/tools/assume_attached",
        [this](const std::shared_ptr<SetBool::Request> req,std::shared_ptr<SetBool::Response> res){
          if(motion_pending_){res->message="Previous tool motion stop has not been confirmed";return;}
          if(!claim()){res->message="Tool controller is busy; finish/cancel the active operation first";return;}
          // Explicit operator confirmation changes software state only. Never
          // open USB or command either servo while adopting a manual setup.
          setCurrent(req->data?bench_tool_:kNoTool);
          busy_.store(false);res->success=true;
          res->message=req->data?"Operator-confirmed attached tool":"Operator-confirmed empty end effector";
        });
    ready_srv_=create_service<std_srvs::srv::Trigger>("/dental/tools/serial_ready",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> res){
          std::lock_guard<std::mutex> lock(serial_mutex_);res->success=mode_=="fake" || fd_>=0;
          res->message=res->success?"Tool serial connection ready":
              "Tool serial is not initialised. With the arm stationary and tool physically supported, call /dental/tools/lock with data:true before a clean-and-return procedure";
        });

    RCLCPP_INFO(get_logger(),
                "tool_control ready: robot_mode=%s, %zu tool(s), motion %s%s",
                mode_.c_str(), tool_ids_.size(), use_motion_ ? "ON" : "OFF (servo only)",
                mode_ == "fake" ? ", servo moves are SIMULATED" : "");
  }

  ~ToolControlNode() override {
    stopping_.store(true);
    if (worker_.joinable()) worker_.join();
    if (fd_ >= 0) close(fd_);
  }

 private:
  struct Tool {
    int rack_channel{1};
    int rack_open_deg{0};
    int rack_hold_deg{100};
    int rack_clamp_deg{102};
    std::string frame{"base_link"};
    std::vector<double> dock_pose;  // tool0 pose when docked: x y z qx qy qz qw
    bool has_pose{false};
  };

  // ---------- parameters ----------

  void declareTool(const std::string & id) {
    const std::string p = "tools." + id + ".";
    Tool t;
    t.rack_channel = static_cast<int>(declare_parameter<int>(p + "rack_channel", 1));
    t.rack_open_deg = static_cast<int>(declare_parameter<int>(p + "rack_open_deg", 0));
    t.rack_hold_deg = static_cast<int>(declare_parameter<int>(p + "rack_hold_deg", 100));
    t.rack_clamp_deg = static_cast<int>(declare_parameter<int>(p + "rack_clamp_deg", 102));
    t.frame = declare_parameter<std::string>(p + "frame", "base_link");
    t.dock_pose = declare_parameter<std::vector<double>>(p + "dock_pose", std::vector<double>{});
    tools_[id] = t;
  }

  static bool inRange(int v, int lo, int hi) { return v >= lo && v <= hi; }

  void validateParameters(const std::string & initial_tool) {
    std::vector<std::string> errors;
    speed_t speed{};
    if (mode_ != "fake" && mode_ != "real") errors.push_back("robot_mode must be fake or real");
    if (port_.empty()) errors.push_back("serial_port is empty");
    if (!baudToSpeed(baud_, speed)) errors.push_back("unsupported baud_rate");
    if (!std::isfinite(ack_timeout_sec_) || ack_timeout_sec_ <= 0.0 || ack_timeout_sec_ > 30.0) {
      errors.push_back("ack_timeout_sec must be in (0, 30]");
    }
    if (!std::isfinite(fake_move_sec_) || fake_move_sec_ < 0.0 || fake_move_sec_ > 10.0) {
      errors.push_back("fake_move_sec must be in [0, 10]");
    }
    if (!inRange(key_unlock_deg_, 0, kKeyMaxDeg) || !inRange(key_lock_deg_, 0, kKeyMaxDeg) ||
        key_unlock_deg_ == key_lock_deg_) {
      errors.push_back("key_unlock_deg / key_lock_deg must differ and lie in 0..55");
    }
    if (!std::isfinite(motion_timeout_sec_) || motion_timeout_sec_ <= 0.0) {
      errors.push_back("motion_timeout_sec must be positive");
    }
    if (!std::isfinite(approach_height_m_) || approach_height_m_ < 0.10 || approach_height_m_ > 0.30) {
      errors.push_back("approach_height_m must be 0.10..0.30 (bristles must clear the 100 mm seat)");
    }

    const std::set<std::string> unique(tool_ids_.begin(), tool_ids_.end());
    if (tool_ids_.empty() || unique.size() != tool_ids_.size() || unique.count("") ||
        unique.count(kNoTool) || unique.count(kUnknownTool)) {
      errors.push_back("tool_ids must be unique, non-empty and not 'none' or 'unknown'");
    }
    for (auto & [id, t] : tools_) {
      if (t.rack_channel == key_channel_ || !inRange(t.rack_channel, 0, 15)) {
        errors.push_back(id + ": rack_channel must differ from key_channel");
      }
      if (!inRange(t.rack_open_deg, 0, kServoMaxDeg) || !inRange(t.rack_hold_deg, 0, kServoMaxDeg) ||
          !inRange(t.rack_clamp_deg, 0, kServoMaxDeg)) {
        errors.push_back(id + ": rack angles must be in 0..180");
      }
      if (t.frame.empty()) errors.push_back(id + ": frame is empty");
      if (!t.dock_pose.empty()) {
        bool finite = t.dock_pose.size() == 7;
        for (double v : t.dock_pose) finite = finite && std::isfinite(v);
        const double n = finite ? std::sqrt(t.dock_pose[3] * t.dock_pose[3] + t.dock_pose[4] * t.dock_pose[4] +
                                            t.dock_pose[5] * t.dock_pose[5] + t.dock_pose[6] * t.dock_pose[6])
                                : 0.0;
        if (!finite || std::abs(n - 1.0) > 1e-3) {
          errors.push_back(id + ": dock_pose must be 7 finite values x y z qx qy qz qw with a unit quaternion");
        } else {
          t.has_pose = true;
        }
      }
    }
    if (!tools_.count(bench_tool_)) errors.push_back("bench_tool must be one of tool_ids");
    if (initial_tool != kNoTool && !tools_.count(initial_tool)) {
      errors.push_back("initial_tool must be 'none' or one of tool_ids");
    }

    if (!errors.empty()) {
      std::string msg = "Invalid tool_control parameters:";
      for (const auto & e : errors) msg += "\n  - " + e;
      throw std::invalid_argument(msg);
    }
    for (const auto & [id, t] : tools_) {
      if (use_motion_ && !t.has_pose) {
        RCLCPP_WARN(get_logger(), "Tool '%s' has no dock_pose: ChangeTool for it is rejected "
                    "while use_motion is true (bench services still work)", id.c_str());
      }
    }
  }

  // ---------- state ----------

  void setCurrent(const std::string & tool) {
    current_tool_ = tool;
    std_msgs::msg::String msg;
    msg.data = tool;
    current_pub_->publish(msg);
  }

  bool claim() {
    bool expected = false;
    return busy_.compare_exchange_strong(expected, true);
  }

  // ---------- action ----------

  rclcpp_action::GoalResponse handleGoal(const Action::Goal & goal) {
    // Claim first so current_tool_ cannot change underneath the checks below.
    if (!claim()) {
      RCLCPP_WARN(get_logger(), "Reject ChangeTool: tool control is busy");
      return rclcpp_action::GoalResponse::REJECT;
    }
    const auto response = checkGoal(goal);
    if (response == rclcpp_action::GoalResponse::REJECT) busy_.store(false);
    return response;
  }

  rclcpp_action::GoalResponse checkGoal(const Action::Goal & goal) {
    if(motion_pending_)return rclcpp_action::GoalResponse::REJECT;
    const auto & id = goal.tool_id;
    if (id != kNoTool && !tools_.count(id)) {
      RCLCPP_WARN(get_logger(), "Reject ChangeTool: unknown tool '%s'", id.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (current_tool_ == kUnknownTool) {
      RCLCPP_ERROR(get_logger(), "Reject ChangeTool: tool state unknown after a failed change. "
                   "Restore the physical tool state, then select a matching explicit RunCycle procedure");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (mode_ == "real" && fd_ < 0 && !open_on_goal_) {
      RCLCPP_ERROR(get_logger(), "Reject ChangeTool: serial port %s is not open", port_.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (use_motion_) {
      for (const auto & needed : {current_tool_, id}) {
        if (needed != kNoTool && !tools_.at(needed).has_pose) {
          RCLCPP_WARN(get_logger(), "Reject ChangeTool: no dock_pose for '%s'", needed.c_str());
          return rclcpp_action::GoalResponse::REJECT;
        }
      }
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void phase(const std::shared_ptr<GoalHandle> & h, const std::string & text) {
    auto fb = std::make_shared<Action::Feedback>();
    fb->phase = text;
    h->publish_feedback(fb);
    RCLCPP_INFO(get_logger(), "[TOOL] %s", text.c_str());
  }

  void finish(const std::shared_ptr<GoalHandle> & h, bool success, const std::string & msg) {
    auto result = std::make_shared<Action::Result>();
    result->success = success;
    result->message = msg;
    busy_.store(false);
    if(h->is_canceling()) {
      result->success=false;result->message="Tool operation cancelled; verify physical tool state before another operation";
      h->canceled(result);
    } else if (success) {
      RCLCPP_INFO(get_logger(), "[TOOL] SUCCESS: %s", msg.c_str());
      h->succeed(result);
    } else {
      RCLCPP_ERROR(get_logger(), "[TOOL] FAILED: %s", msg.c_str());
      h->abort(result);
    }
  }

  void execute(const std::shared_ptr<GoalHandle> h) {
    active_tool_=h;
    const std::string target = h->get_goal()->tool_id;
    if (target == current_tool_) {
      finish(h, true, "Already holding '" + target + "'");
      return;
    }
    std::string error;
    if (current_tool_ != kNoTool) {
      const std::string held = current_tool_;
      if (!returnTool(h, held, error)) {
        // Stop where we are: reversing half a dock is riskier than leaving it.
        setCurrent(kUnknownTool);
        finish(h, false, "Returning '" + held + "' failed: " + error);
        return;
      }
      setCurrent(kNoTool);
    }
    if (target != kNoTool) {
      if (!pickTool(h, target, error)) {
        setCurrent(kUnknownTool);
        finish(h, false, "Picking '" + target + "' failed: " + error);
        return;
      }
      setCurrent(target);
    }
    phase(h, "DONE");
    finish(h, true, target == kNoTool ? "End effector empty" : "Holding '" + target + "'");
  }

  bool pickTool(const std::shared_ptr<GoalHandle> & h, const std::string & id, std::string & error) {
    const auto & t = tools_.at(id);
    return step(h, "PICK " + id + ": key UNLOCK", [&] {return servo(key_channel_, key_unlock_deg_, error);}) &&
           (!use_motion_ || step(h, "PICK " + id + ": rack OPEN", [&] {return rackServo(t, t.rack_open_deg, error);})) &&
           step(h, "PICK " + id + ": move to approach", [&] {return move(t, approach_height_m_, "ompl", error);}) &&
           step(h, "PICK " + id + ": descend to dock", [&] {return move(t, 0.0, "cartesian", error);}) &&
           step(h, "PICK " + id + ": rack CLAMP", [&] {return rackServo(t, t.rack_clamp_deg, error);}) &&
           step(h, "PICK " + id + ": key LOCK", [&] {return servo(key_channel_, key_lock_deg_, error);}) &&
           step(h, "PICK " + id + ": rack OPEN", [&] {return rackServo(t, t.rack_open_deg, error);}) &&
           step(h, "PICK " + id + ": rise to approach", [&] {return move(t, approach_height_m_, "cartesian", error);});
  }

  bool returnTool(const std::shared_ptr<GoalHandle> & h, const std::string & id, std::string & error) {
    const auto & t = tools_.at(id);
    return step(h, "RETURN " + id + ": rack OPEN", [&] {return rackServo(t, t.rack_open_deg, error);}) &&
           step(h, "RETURN " + id + ": move to approach", [&] {return move(t, approach_height_m_, "ompl", error);}) &&
           step(h, "RETURN " + id + ": descend to dock", [&] {return move(t, 0.0, "cartesian", error);}) &&
           step(h, "RETURN " + id + ": rack CLAMP", [&] {return rackServo(t, t.rack_clamp_deg, error);}) &&
           step(h, "RETURN " + id + ": key UNLOCK", [&] {return servo(key_channel_, key_unlock_deg_, error);}) &&
           step(h, "RETURN " + id + ": rise to approach", [&] {return move(t, approach_height_m_, "cartesian", error);}) &&
           step(h, "RETURN " + id + (defer_rack_hold_ ? ": rack HOLD deferred to motion owner" : ": rack HOLD"),
                [&] {return defer_rack_hold_ || rackServo(t, t.rack_hold_deg, error);});
  }

  template <typename F>
  bool step(const std::shared_ptr<GoalHandle> & h, const std::string & name, F && fn) {
    if (stopping_.load() || h->is_canceling()) return false;
    phase(h, name);
    // The firmware command already sent must finish/ACK; cancellation prevents
    // subsequent commands. There is no mid-servo stop in its current protocol.
    return fn() && !h->is_canceling();
  }

  // ---------- motion ----------

  // Moves tool0 to the dock pose raised by `height` metres along the frame's +Z.
  bool move(const Tool & t, double height, const std::string & mode, std::string & error) {
    if (!use_motion_) return true;
    if (!move_client_->wait_for_action_server(std::chrono::seconds(2))) {
      error = motion_action_ + " unavailable";
      return false;
    }
    MoveAction::Goal goal;
    goal.execute = true;
    goal.planning_mode = mode;
    goal.target_pose.header.frame_id = t.frame;
    // Stamp left at zero so the motion node uses the latest transform.
    goal.target_pose.pose.position.x = t.dock_pose[0];
    goal.target_pose.pose.position.y = t.dock_pose[1];
    goal.target_pose.pose.position.z = t.dock_pose[2] + height;
    goal.target_pose.pose.orientation.x = t.dock_pose[3];
    goal.target_pose.pose.orientation.y = t.dock_pose[4];
    goal.target_pose.pose.orientation.z = t.dock_pose[5];
    goal.target_pose.pose.orientation.w = t.dock_pose[6];

    auto owner=active_tool_.lock();motion_pending_=true;
    auto abandoned=std::make_shared<std::atomic<bool>>(false);
    rclcpp_action::Client<MoveAction>::SendGoalOptions options;
    options.goal_response_callback=[this,owner,abandoned](MoveGoalHandle::SharedPtr accepted){
      if(!accepted){motion_pending_=false;return;}
      if(stopping_ || *abandoned || (owner && (owner->is_canceling() || !owner->is_active())))move_client_->async_cancel_goal(accepted);
    };
    options.result_callback=[this](const MoveGoalHandle::WrappedResult &){motion_pending_=false;};
    auto handle_future = move_client_->async_send_goal(goal,options);
    if (handle_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      *abandoned=true;
      error = "no response to the motion goal";
      return false;
    }
    auto handle = handle_future.get();
    if (!handle) {
      error = "motion goal rejected (is execution enabled?)";
      return false;
    }
    auto result_future = move_client_->async_get_result(handle);
    const auto deadline = Steady::now() + std::chrono::duration<double>(motion_timeout_sec_);
    while (result_future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
      if(owner && owner->is_canceling()){
        move_client_->async_cancel_goal(handle);
        while(!stopping_ && result_future.wait_for(std::chrono::milliseconds(50))!=std::future_status::ready){}
        error="Tool motion cancelled";return false;
      }
      if (stopping_.load() || Steady::now() > deadline) {
        move_client_->async_cancel_goal(handle);
        error = stopping_.load() ? "node shutting down" : "motion timed out";
        return false;
      }
    }
    const auto wrapped = result_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped.result ||
        !wrapped.result->success || !wrapped.result->executed) {
      error = "motion failed: " + (wrapped.result ? wrapped.result->message : std::string("no result"));
      return false;
    }
    return true;
  }

  // ---------- servos ----------

  bool rackServo(const Tool &tool,int angle,std::string &error) {
    return !use_rack_gripper_ || servo(tool.rack_channel,angle,error);
  }

  bool servo(int ch, int angle, std::string & error) {
    if (mode_ == "fake") {
      const auto deadline = Steady::now() + std::chrono::duration<double>(fake_move_sec_);
      while (Steady::now() < deadline && !stopping_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      if (stopping_.load()) {
        error = "node shutting down";
        return false;
      }
      return true;
    }
    std::lock_guard<std::mutex> lock(serial_mutex_);
    if(fd_<0 && open_on_goal_) {
      speed_t speed{};baudToSpeed(baud_,speed);openSerial(speed);
    }
    if(fd_<0){error="serial port "+port_+" is not open";return false;}
    return sendAndWaitAck(ch, angle, error);
  }

  void benchServo(int ch, int angle, const std::string & what, SetBool::Response & res) {
    // Opening USB may reset the key to UNLOCK. Initialise with the tool
    // physically supported through the key service, before opening the rack.
    if (mode_ == "real" && fd_ < 0 && (ch!=key_channel_ || !open_on_goal_)) {
      res.success = false;
      res.message = "serial port " + port_ + " is not open";
      if(open_on_goal_ && ch!=key_channel_)
        res.message += "; USB initialisation is deferred. With the tool physically supported, "
                       "call /dental/tools/lock before using rack services (true=LOCK for an attached tool)";
      return;
    }
    if (!claim()) {
      res.success = false;
      res.message = "busy with a tool change";
      return;
    }
    std::string error;
    res.success = servo(ch, angle, error);
    res.message = res.success ? what + " done (ch " + std::to_string(ch) + " at " +
                                    std::to_string(angle) + " deg)"
                              : what + " failed: " + error;
    RCLCPP_INFO(get_logger(), "[BENCH] %s", res.message.c_str());
    busy_.store(false);
  }

  void openSerial(speed_t speed) {
    fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (fd_ < 0) {
      RCLCPP_ERROR(get_logger(), "Cannot open %s: %s (goals will be rejected)",
                   port_.c_str(), std::strerror(errno));
      return;
    }
    termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcgetattr on %s failed: %s", port_.c_str(), std::strerror(errno));
      close(fd_);
      fd_ = -1;
      return;
    }
    cfmakeraw(&tty);
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cc[VMIN] = 0;   // read() returns after at most VTIME even with no data
    tty.c_cc[VTIME] = 1;  // 0.1 s
    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcsetattr on %s failed: %s", port_.c_str(), std::strerror(errno));
      close(fd_);
      fd_ = -1;
      return;
    }
    // Opening the port can reset the board; the firmware also settles both servos
    // one after the other at start-up (about 1.6 s).
    std::this_thread::sleep_for(std::chrono::milliseconds(2500));
    tcflush(fd_, TCIOFLUSH);
    RCLCPP_INFO(get_logger(), "Serial open: %s @ %d baud", port_.c_str(), baud_);
  }

  // Returns true only when the Teensy acknowledges this exact channel and angle.
  bool sendAndWaitAck(int ch, int angle, std::string & error) {
    tcflush(fd_, TCIFLUSH);  // drop stale replies from an earlier timed-out command
    const std::string cmd = "S " + std::to_string(ch) + " " + std::to_string(angle) + "\n";
    if (write(fd_, cmd.data(), cmd.size()) != static_cast<ssize_t>(cmd.size())) {
      error = "serial write failed: " + std::string(std::strerror(errno));
      return false;
    }
    const std::string expected_ack = "OK " + std::to_string(ch) + " " + std::to_string(angle);
    const auto deadline = Steady::now() + std::chrono::duration<double>(ack_timeout_sec_);
    std::string line;
    char c = 0;
    while (Steady::now() < deadline && !stopping_.load()) {
      const ssize_t n = read(fd_, &c, 1);
      if (n < 0 && errno != EINTR && errno != EAGAIN) {
        error = "serial read failed: " + std::string(std::strerror(errno));
        return false;
      }
      if (n != 1 || c == '\r') continue;
      if (c != '\n') {
        if (line.size() < 64) line += c;
        continue;
      }
      if (line == expected_ack) return true;
      if (line.rfind("ERR", 0) == 0) {
        error = "Teensy replied '" + line + "' to '" + cmd.substr(0, cmd.size() - 1) + "'";
        return false;
      }
      line.clear();  // ignore unrelated output
    }
    error = stopping_.load() ? "node shutting down" : "no acknowledgement from Teensy within timeout";
    return false;
  }

  // ---------- members ----------

  std::string mode_;
  std::string port_;
  int baud_{9600};
  double ack_timeout_sec_{3.0};
  double fake_move_sec_{1.0};
  int key_channel_{0};
  int key_unlock_deg_{0};
  int key_lock_deg_{55};
  bool open_on_goal_{false};
  bool use_motion_{true};
  bool use_rack_gripper_{true};
  bool defer_rack_hold_{false};
  std::string motion_action_;
  double motion_timeout_sec_{60.0};
  double approach_height_m_{0.12};
  std::vector<std::string> tool_ids_;
  std::map<std::string, Tool> tools_;
  std::string bench_tool_;
  std::string current_tool_{kNoTool};

  int fd_{-1};
  std::mutex serial_mutex_;
  std::atomic<bool> busy_{false};
  std::atomic<bool> stopping_{false};
  std::atomic<bool> motion_pending_{false};
  std::weak_ptr<GoalHandle> active_tool_;
  std::thread worker_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr current_pub_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp_action::Client<MoveAction>::SharedPtr move_client_;
  rclcpp::Service<SetBool>::SharedPtr lock_srv_;
  rclcpp::Service<SetBool>::SharedPtr rack_srv_;
  rclcpp::Service<SetBool>::SharedPtr assume_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr rack_hold_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr ready_srv_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  // The sequence runs on its own worker thread, so the executor stays free to
  // deliver motion goal responses and results while the worker waits on them.
  rclcpp::spin(std::make_shared<ToolControlNode>());
  rclcpp::shutdown();
  return 0;
}
