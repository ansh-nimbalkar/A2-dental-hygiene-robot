#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <cctype>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <unordered_set>

#include <utility>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include <Eigen/Core>
#include <boost/variant/get.hpp>
#include <geometric_shapes/shape_operations.h>
#include "shape_msgs/msg/mesh.hpp"

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "dental_interfaces/msg/jaw_tracking.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include "moveit_msgs/msg/object_color.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp/rclcpp.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"

using namespace std::chrono_literals;

class WorkcellNode : public rclcpp::Node {
 public:
  using GetScene = moveit_msgs::srv::GetPlanningScene;
  using ApplyScene = moveit_msgs::srv::ApplyPlanningScene;

  WorkcellNode()
      : Node(
            "dental_workcell",
            rclcpp::NodeOptions()
                .automatically_declare_parameters_from_overrides(true)) {}

  
  void apply_workcell() {
    const auto profile = get_parameter("profile").as_string();
    const auto calibrated = get_parameter("calibrated").as_bool();
    const auto frame = get_parameter("reference_frame").as_string();

    const auto mode = get_parameter_or<std::string>("robot_mode", "fake");
    const bool provisional = mode == "real" && profile == "simulation" && !calibrated &&
        get_parameter_or<bool>("allow_provisional_workcell", false);
    if (!((mode == "fake" && profile == "simulation" && !calibrated) ||
          (mode == "real" && profile == "real" && calibrated) || provisional)) {
      throw std::runtime_error(
          "Workcell profile/calibration must match robot_mode: " + mode);
    }
    if (provisional) {
      RCLCPP_WARN(get_logger(),
          "Commissioning with UNCALIBRATED simulation workcell on real hardware; "
          "profile and calibrated=false are preserved");
    }

    if (frame.empty()) {
      throw std::runtime_error("Workcell reference_frame is empty");
    }

    const auto object_ids =
        get_parameter("object_ids").as_string_array();

    if (object_ids.empty()) {
      throw std::runtime_error("Workcell object registry is empty");
    }

    std::unordered_set<std::string> seen_ids;

    std::vector<moveit_msgs::msg::CollisionObject> changes;
    std::vector<std::string> enabled_ids;
    std::vector<std::string> disabled_ids;

    // TF frames associated with enabled workcell objects.
    std::vector<geometry_msgs::msg::TransformStamped> configured_transforms;
    std::unordered_set<std::string> seen_tf_frames;

    const bool mat_registered = std::find(object_ids.begin(),object_ids.end(),"fixture_mat") != object_ids.end();
    if (mat_registered && get_parameter("objects.fixture_mat.enabled").as_bool()) {
      support_id_ = "fixture_mat";
      const auto dims = read_array("objects.fixture_mat.dimensions_m", 3);
      support_top_ = read_pose("objects.fixture_mat.", "fixture_mat").position.z + dims[2]/2;
    } else if (!mat_registered) {
      disabled_ids.push_back("fixture_mat");  // Remove a mat left by a previous profile.
    }

    // First validate and construct the enabled geometry.
    // No scene changes occur during this stage.
    for (const auto &id : object_ids) {
      if (id.empty() || !seen_ids.insert(id).second) {
        throw std::runtime_error(
            "Empty or duplicate workcell object ID: " + id);
      }

      const std::string prefix = "objects." + id + ".";
      const bool enabled =
          get_parameter(prefix + "enabled").as_bool();

      if (!enabled) {
        disabled_ids.push_back(id);
        continue;
      }

      const auto type =
          get_parameter(prefix + "geometry_type").as_string();

      if (type == "box") {
        changes.push_back(create_box(id, prefix, frame));
      } else if (type == "mesh") {
        changes.push_back(create_mesh(id, prefix, frame));
      } else {
        throw std::runtime_error(
            "Unsupported geometry type for object: " + id);
      }

      enabled_ids.push_back(id);

      // An object may optionally publish a corresponding TF frame.
      // Both the collision geometry and TF use the same YAML pose.
      const auto child_frame =
          get_parameter_or<std::string>(prefix + "tf_frame", "");
      const auto frame_ids = get_parameter_or<std::vector<std::string>>(
          prefix + "frame_ids", std::vector<std::string>{});

      if (child_frame.empty() && !frame_ids.empty()) {
        throw std::runtime_error("Child frames require an object tf_frame: " + id);
      }

      if (!child_frame.empty()) {
        // Avoid cycles and duplicate child-frame ownership.
        if (child_frame == frame ||
            !seen_tf_frames.insert(child_frame).second) {
          throw std::runtime_error(
              "Invalid or duplicate workcell TF frame: " + child_frame);
        }

        const auto pose = read_pose(prefix, id);

        geometry_msgs::msg::TransformStamped transform;
        transform.header.frame_id = frame;
        transform.child_frame_id = child_frame;

        transform.transform.translation.x = pose.position.x;
        transform.transform.translation.y = pose.position.y;
        transform.transform.translation.z = pose.position.z;

        transform.transform.rotation = pose.orientation;

        configured_transforms.push_back(transform);

        // Landmarks are relative to the object's CAD frame, so they follow
        // its configured placement without duplicating world coordinates.
        std::map<int,geometry_msgs::msg::Pose> teeth;
        for (const auto &landmark : frame_ids) {
          if (landmark.empty() || landmark == frame ||
              !seen_tf_frames.insert(landmark).second) {
            throw std::runtime_error(
                "Invalid or duplicate workcell TF frame: " + landmark);
          }
          const auto landmark_pose =
              read_pose(prefix + "frames." + landmark + ".", landmark);
          geometry_msgs::msg::TransformStamped landmark_transform;
          landmark_transform.header.frame_id = child_frame;
          landmark_transform.child_frame_id = landmark;
          landmark_transform.transform.translation.x = landmark_pose.position.x;
          landmark_transform.transform.translation.y = landmark_pose.position.y;
          landmark_transform.transform.translation.z = landmark_pose.position.z;
          landmark_transform.transform.rotation = landmark_pose.orientation;
          configured_transforms.push_back(landmark_transform);
          if (id=="jaw_model" && landmark.size()==8 && landmark.compare(0,6,"tooth_")==0 &&
              std::isdigit(landmark[6]) && std::isdigit(landmark[7])) {
            teeth.emplace(std::stoi(landmark.substr(6)),landmark_pose);
          }
        }
        for (const auto &[index,a] : teeth) {
          const auto next = teeth.find(index+1);
          if (next==teeth.end()) continue;
          const auto &b=next->second;
          geometry_msgs::msg::TransformStamped gap;
          gap.header.frame_id=child_frame;
          const auto suffix=[](int i){return (i<10 ? "0" : "")+std::to_string(i);};
          gap.child_frame_id="gap_"+suffix(index)+"_"+suffix(index+1);
          if (!seen_tf_frames.insert(gap.child_frame_id).second) throw std::runtime_error("Duplicate gap frame");
          auto &t=gap.transform;
          t.translation.x=(a.position.x+b.position.x)/2;
          t.translation.y=(a.position.y+b.position.y)/2;
          t.translation.z=(a.position.z+b.position.z)/2;
          const double heading=std::atan2(b.position.y-a.position.y,b.position.x-a.position.x);
          t.rotation.z=std::sin(heading/2);
          t.rotation.w=std::cos(heading/2);
          configured_transforms.push_back(gap);
        }
      }
    }

    if (mode == "real") {
      for (const auto &required : {"tabletop", "jaw_model", "tool_rack",
                                    "rear_safety_plane", "right_safety_plane"}) {
        if (std::find(enabled_ids.begin(), enabled_ids.end(), required) == enabled_ids.end()) {
          throw std::runtime_error(std::string("Required real workcell object disabled/missing: ") + required);
        }
      }
    }

    // Keep scene RPCs on this node and bound every reply wait. A lost
    // startup response must not leave the workcell silently blocked forever.
    auto get_scene = create_client<GetScene>("/get_planning_scene");
    auto apply_scene = create_client<ApplyScene>("/apply_planning_scene");
    RCLCPP_INFO(get_logger(), "Waiting for MoveIt planning scene services");
    if (!get_scene->wait_for_service(10s) ||
        !apply_scene->wait_for_service(10s)) {
      throw std::runtime_error(
          "MoveIt planning scene services are unavailable");
    }

    // Query the current scene before constructing removals.
    // Only IDs are required here; avoid transferring full mesh geometry.
    RCLCPP_INFO(get_logger(), "Reading existing collision object IDs");
    const auto existing = registered_ids(get_scene);

    for (const auto &id : disabled_ids) {
      if (existing.find(id) == existing.end()) {
        RCLCPP_INFO(
            get_logger(), "Disabled object already absent: %s",
            id.c_str());
        continue;
      }

      moveit_msgs::msg::CollisionObject removal;
      removal.id = id;
      removal.header.frame_id = frame;
      removal.operation =
          moveit_msgs::msg::CollisionObject::REMOVE;

      changes.push_back(removal);

      RCLCPP_INFO(
          get_logger(), "Removing disabled object: %s",
          id.c_str());
    }

    // Apply additions, replacements and removals in one request.
    if (!changes.empty()) {
      auto request = std::make_shared<ApplyScene::Request>();
      request->scene.is_diff = true;
      request->scene.robot_state.is_diff = true;
      request->scene.world.collision_objects = changes;
      // Visual colours do not change the geometry used for collision checking.
      for(const auto &id:enabled_ids){
        moveit_msgs::msg::ObjectColor colour;colour.id=id;
        if(id=="jaw_model"){
          colour.color.r=.94;colour.color.g=.94;colour.color.b=.97;colour.color.a=1.;
        }else if(id=="fixture_mat"){
          colour.color.r=.10;colour.color.g=.10;colour.color.b=.10;colour.color.a=1.;
        }else if(id=="tabletop"){
          colour.color.r=.55;colour.color.g=.42;colour.color.b=.28;colour.color.a=.4;
        }else if(id=="rear_safety_plane" || id=="right_safety_plane" || id=="ceiling"){
          colour.color.r=.22;colour.color.g=.55;colour.color.b=.85;colour.color.a=.18;
        }else{
          colour.color.r=.45;colour.color.g=.58;colour.color.b=.68;colour.color.a=1.;
        }
        request->scene.object_colors.push_back(colour);
      }
      RCLCPP_INFO(get_logger(), "Applying %zu workcell object change(s)", changes.size());
      if (!request_scene<ApplyScene>(apply_scene, request, "ApplyPlanningScene")->success) {
        throw std::runtime_error("MoveIt rejected the workcell collision objects");
      }
    }

    // Verify the resulting planning scene.
    RCLCPP_INFO(get_logger(), "Verifying workcell collision object IDs");
    const auto registered = registered_ids(get_scene);

    for (const auto &id : enabled_ids) {
      if (registered.find(id) == registered.end()) {
        throw std::runtime_error(
            "Enabled object missing from MoveIt: " + id);
      }

      RCLCPP_INFO(
          get_logger(), "Verified collision object: %s",
          id.c_str());
    }

    for (const auto &id : disabled_ids) {
      if (registered.find(id) != registered.end()) {
        throw std::runtime_error(
            "Disabled object still present in MoveIt: " + id);
      }

      RCLCPP_INFO(
          get_logger(), "Verified object absent: %s",
          id.c_str());
    }

    // Publish workcell frames only after the collision scene
    // has been successfully synchronised and verified.
    workcell_transforms_ = std::move(configured_transforms);
    if(get_parameter_or<bool>("external_rack_updates",false))
      workcell_transforms_.erase(std::remove_if(workcell_transforms_.begin(),workcell_transforms_.end(),
          [](const auto&t){return t.child_frame_id=="tool_rack";}),workcell_transforms_.end());

    if (!workcell_transforms_.empty()) {
      tf_broadcaster_ =
          std::make_unique<tf2_ros::TransformBroadcaster>(this);

      // Publish at 10 Hz while this configuration is active.
      tf_timer_ = create_wall_timer(100ms, [this]() {
        const auto stamp = now();

        for (auto &transform : workcell_transforms_) {
          transform.header.stamp = stamp;
        }

        tf_broadcaster_->sendTransform(workcell_transforms_);
      });

      RCLCPP_INFO(
          get_logger(),
          "Publishing %zu configurable workcell TF frame(s)",
          workcell_transforms_.size());
    }

    RCLCPP_INFO(
        get_logger(),
        "Workcell synchronised: %zu enabled, %zu disabled, frame=%s",
        enabled_ids.size(),
        disabled_ids.size(),
        frame.c_str());
    if (get_parameter_or<bool>("enable_localization", false)) {
      setup_localization(frame, apply_scene);
    }
  }

 private:
  static double pose_distance(const geometry_msgs::msg::Pose &a,
                              const geometry_msgs::msg::Pose &b) {
    return std::hypot(std::hypot(a.position.x-b.position.x, a.position.y-b.position.y),
                      a.position.z-b.position.z);
  }
  static double pose_angle(const geometry_msgs::msg::Pose &a,
                           const geometry_msgs::msg::Pose &b) {
    const auto &q=a.orientation; const auto &r=b.orientation;
    return 2*std::acos(std::min(1.0,std::abs(q.x*r.x+q.y*r.y+q.z*r.z+q.w*r.w)));
  }
  void health(bool stable) {
    stable_=stable;
    std_msgs::msg::Bool message;message.data=stable;stable_pub_->publish(message);
  }
  void acknowledge(const builtin_interfaces::msg::Time &stamp) {
    geometry_msgs::msg::PoseStamped message;
    message.header.frame_id=localization_frame_;message.header.stamp=stamp;
    message.pose=current_jaw_pose_;jaw_pose_pub_->publish(message);localized_=true;
  }
  void invalidate_tracking() {
    jaw_candidates_.clear();
    ++tracking_generation_;
    health(false);
  }
  void setup_localization(const std::string &frame,
                         const rclcpp::Client<ApplyScene>::SharedPtr &client) {
    localization_frame_=frame;runtime_apply_=client;
    const auto jaw_frame=get_parameter("objects.jaw_model.tf_frame").as_string();
    auto it=std::find_if(workcell_transforms_.begin(),workcell_transforms_.end(),
        [&](const auto &t){return t.child_frame_id==jaw_frame;});
    if(it==workcell_transforms_.end())throw std::runtime_error("Localisation requires an enabled jaw frame");
    jaw_tf_index_=std::distance(workcell_transforms_.begin(),it);
    current_jaw_pose_=read_pose("objects.jaw_model.","jaw_model");
    const auto support = "objects."+support_id_+".";
    table_pose_=read_pose(support,support_id_);
    table_dimensions_=get_parameter(support+"dimensions_m").as_double_array();
    if(table_dimensions_.size()!=3 || 1-2*(table_pose_.orientation.x*table_pose_.orientation.x+
        table_pose_.orientation.y*table_pose_.orientation.y)<std::cos(.001))
      throw std::runtime_error("Jaw localisation requires a horizontal tabletop");
    table_height_=table_pose_.position.z+table_dimensions_[2]/2.;
    const auto &tq=table_pose_.orientation;
    table_yaw_=std::atan2(2*(tq.w*tq.z+tq.x*tq.y),1-2*(tq.y*tq.y+tq.z*tq.z));
    jaw_pose_pub_=create_publisher<geometry_msgs::msg::PoseStamped>(
        "/dental/workcell/jaw_pose",rclcpp::QoS(1).transient_local());
    stable_pub_=create_publisher<std_msgs::msg::Bool>(
        "/dental/workcell/jaw_stable",rclcpp::QoS(1).transient_local());
    locked_pub_=create_publisher<std_msgs::msg::Bool>(
        "/dental/workcell/jaw_locked",rclcpp::QoS(1).transient_local());
    std_msgs::msg::Bool initial_mode;initial_mode.data=false;locked_pub_->publish(initial_mode);
    localization_started_=std::chrono::steady_clock::now();
    health(false);
    jaw_lock_service_=create_service<std_srvs::srv::SetBool>("/dental/workcell/lock_jaw",
        [this](const std_srvs::srv::SetBool::Request::SharedPtr request,
               std_srvs::srv::SetBool::Response::SharedPtr response){
          if(request->data && (updating_jaw_ || !localized_ || !stable_)) {
            response->success=false;response->message="Wait for a verified, stable jaw scene update";return;
          }
          jaw_locked_=request->data;response->success=true;
          jaw_candidates_.clear();
          if(!jaw_locked_){
            invalidate_tracking();  // Each acquisition stage needs a newly settled sequence.
            localization_started_=std::chrono::steady_clock::now();
            last_jaw_stamp_=now().nanoseconds();  // Reject observations captured before localisation resumed.
          }
          std_msgs::msg::Bool mode;mode.data=jaw_locked_;locked_pub_->publish(mode);
          response->message=jaw_locked_?"Saved jaw pose held for cycle; localisation paused":"Live jaw localisation enabled";
        });
    jaw_subscription_=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/dental/perception/jaw_pose",10,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message){
          try{update_jaw(*message);}catch(const std::exception &e){
            invalidate_tracking();RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Jaw update rejected: %s",e.what());
          }
        });
    tracking_subscription_=create_subscription<dental_interfaces::msg::JawTracking>(
        "/dental/perception/jaw_tracking",10,
        [this](dental_interfaces::msg::JawTracking::ConstSharedPtr message){
          if(jaw_locked_)return;
          if(rclcpp::Time(message->header.stamp).nanoseconds()<=last_jaw_stamp_)return;
          const double age=(now()-rclcpp::Time(message->header.stamp)).seconds();
          if(message->header.frame_id!=localization_frame_ || age<-.1 || age>.7 ||
             (message->state!=message->TRACKING && message->state!=message->OCCLUDED))invalidate_tracking();
          // OCCLUDED sends no pose and cannot refresh the existing 1.5 s
          // watchdog. A brief glare gap holds the last accepted scene.
        });
    update_watchdog_=create_wall_timer(std::chrono::milliseconds(100),[this](){
      const auto current=std::chrono::steady_clock::now();
      if(!jaw_locked_ && stable_ &&
          current-std::max(last_valid_sample_,localization_started_)>1500ms) {
        invalidate_tracking();
        RCLCPP_WARN(get_logger(),"Jaw tracking lost; scene frozen until settled reacquisition");
      }
      if(updating_jaw_ && std::chrono::steady_clock::now()>update_deadline_){
        runtime_apply_->remove_pending_request(pending_update_id_);
        health(false);RCLCPP_FATAL(get_logger(),"Jaw scene update timed out; stopping workcell to avoid inconsistent TF/geometry");
        rclcpp::shutdown();
      }
    });
  }
  void update_jaw(const geometry_msgs::msg::PoseWithCovarianceStamped &message) {
    if(jaw_locked_)return;  // The accepted scene is the cycle snapshot, not a live tracking interlock.
    const double age=(now()-rclcpp::Time(message.header.stamp)).seconds();
    if(message.header.frame_id!=localization_frame_ || age<-.1 || age>1.5 ||
       rclcpp::Time(message.header.stamp).nanoseconds()==0)
      throw std::runtime_error("Jaw observation has a stale/wrong frame or timestamp");
    auto pose=message.pose.pose;auto &p=pose.position;auto &q=pose.orientation;
    for(double v:{p.x,p.y,p.z,q.x,q.y,q.z,q.w})if(!std::isfinite(v))throw std::runtime_error("Non-finite jaw pose");
    const double norm=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
    if(std::abs(norm-1)>.01)throw std::runtime_error("Invalid jaw quaternion");
    q.x/=norm;q.y/=norm;q.z/=norm;q.w/=norm;
    if(1-2*(q.x*q.x+q.y*q.y)<std::cos(3.141592653589793/180))
      throw std::runtime_error("Jaw tilt exceeds the horizontal-table model");
    if(std::abs(p.z-table_height_)>.002)
      throw std::runtime_error("Jaw base Z="+std::to_string(p.z)+" differs from tabletop Z="+std::to_string(table_height_));
    const double yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
    p.z=table_height_;q.x=0;q.y=0;q.z=std::sin(yaw/2);q.w=std::cos(yaw/2);
    const double ct=std::cos(table_yaw_),st=std::sin(table_yaw_);
    const double ex=std::abs(ct)*table_dimensions_[0]/2+std::abs(st)*table_dimensions_[1]/2;
    const double ey=std::abs(st)*table_dimensions_[0]/2+std::abs(ct)*table_dimensions_[1]/2;
    const auto minimum=get_parameter_or<std::vector<double>>("jaw_bounds_min_m",
        {table_pose_.position.x-ex,table_pose_.position.y-ey,table_height_-.002});
    const auto maximum=get_parameter_or<std::vector<double>>("jaw_bounds_max_m",
        {table_pose_.position.x+ex,table_pose_.position.y+ey,table_height_+.002});
    if(minimum.size()!=3 || maximum.size()!=3)throw std::runtime_error("Invalid jaw localisation bounds");
    const double xyz[]={p.x,p.y,p.z};
    for(int i=0;i<3;++i){
      const double covariance=message.pose.covariance[i*7];
      if(!std::isfinite(covariance) || covariance<0 || covariance>.0001)
        throw std::runtime_error("Jaw covariance exceeds the 10 mm standard-deviation limit on axis "+std::to_string(i));
      if(xyz[i]<minimum[i] || xyz[i]>maximum[i])
        throw std::runtime_error("Jaw axis "+std::to_string(i)+"="+std::to_string(xyz[i])+
                                 " outside ["+std::to_string(minimum[i])+","+std::to_string(maximum[i])+"]");
    }
    // The v12 CAD footprint is 188 x 187.2 mm. Check the whole oriented base,
    // rather than an unrelated hard-coded centre box.
    const auto footprint=get_parameter_or<std::vector<double>>("jaw_footprint_size_m",{.188,.1872});
    if(footprint.size()!=2 || footprint[0]<=0 || footprint[1]<=0)
      throw std::runtime_error("Invalid jaw footprint dimensions");
    const double dx=p.x-table_pose_.position.x,dy=p.y-table_pose_.position.y;
    const double relative=yaw-table_yaw_,c=std::abs(std::cos(relative)),s=std::abs(std::sin(relative));
    if(std::abs(ct*dx+st*dy)+(c*footprint[0]+s*footprint[1])/2>table_dimensions_[0]/2 ||
       std::abs(-st*dx+ct*dy)+(s*footprint[0]+c*footprint[1])/2>table_dimensions_[1]/2)
      throw std::runtime_error("Jaw footprint extends beyond the configured tabletop");
    const auto received=std::chrono::steady_clock::now();
    if(rclcpp::Time(message.header.stamp).nanoseconds()<=last_jaw_stamp_)return;
    last_jaw_stamp_=rclcpp::Time(message.header.stamp).nanoseconds();
    last_valid_sample_=received;
    if(updating_jaw_){
      if(pose_distance(pose,pending_jaw_pose_)>.002 || pose_angle(pose,pending_jaw_pose_)>.01)invalidate_tracking();
      return;
    }
    if(localized_ && stable_ && pose_distance(pose,current_jaw_pose_)<.002 && pose_angle(pose,current_jaw_pose_)<.01){
      jaw_candidates_.clear();acknowledge(message.header.stamp);return;
    }
    health(false);
    geometry_msgs::msg::PoseStamped sample;sample.header=message.header;sample.pose=pose;
    jaw_candidates_.push_back(sample);
    if(jaw_candidates_.size()>5)jaw_candidates_.erase(jaw_candidates_.begin());
    // Require three recent poses agreeing with the newest observation. An
    // isolated glare outlier must not discard the entire settled sequence.
    std::vector<const geometry_msgs::msg::PoseStamped*> consensus;
    for(const auto &entry:jaw_candidates_)
      if(pose_distance(pose,entry.pose)<.002 && pose_angle(pose,entry.pose)<.01)
        consensus.push_back(&entry);
    if(consensus.size()<3 ||
       (rclcpp::Time(message.header.stamp)-rclcpp::Time(consensus.front()->header.stamp)).seconds()<.8)return;
    double x=0,y=0,sy=0,cy=0;
    for(const auto *entry:consensus){
      x+=entry->pose.position.x;y+=entry->pose.position.y;
      const auto &r=entry->pose.orientation;const double a=2*std::atan2(r.z,r.w);sy+=std::sin(a);cy+=std::cos(a);
    }
    p.x=x/consensus.size();p.y=y/consensus.size();
    const double settled_yaw=std::atan2(sy,cy);q.z=std::sin(settled_yaw/2);q.w=std::cos(settled_yaw/2);
    jaw_candidates_.clear();
    if(localized_ && pose_distance(pose,current_jaw_pose_)<.002 && pose_angle(pose,current_jaw_pose_)<.01){
      health(true);acknowledge(message.header.stamp);return;
    }
    auto request=std::make_shared<ApplyScene::Request>();
    request->scene.is_diff=true;request->scene.robot_state.is_diff=true;
    moveit_msgs::msg::CollisionObject object;object.id="jaw_model";
    object.header.frame_id=localization_frame_;object.pose=pose;
    object.operation=object.MOVE;request->scene.world.collision_objects.push_back(object);
    updating_jaw_=true;pending_jaw_pose_=pose;update_deadline_=std::chrono::steady_clock::now()+3s;
    const auto stamp=message.header.stamp;
    const auto generation=tracking_generation_;
    auto pending=runtime_apply_->async_send_request(request,
        [this,pose,stamp,generation](rclcpp::Client<ApplyScene>::SharedFuture future){
          updating_jaw_=false;
          if(!future.get()->success){health(false);RCLCPP_ERROR(get_logger(),"MoveIt rejected jaw pose update");return;}
          current_jaw_pose_=pose;auto &t=workcell_transforms_.at(jaw_tf_index_).transform;
          t.translation.x=pose.position.x;t.translation.y=pose.position.y;t.translation.z=pose.position.z;
          t.rotation=pose.orientation;
          health(generation==tracking_generation_ && std::chrono::steady_clock::now()-last_valid_sample_<1500ms);
          acknowledge(stamp);
        });
    pending_update_id_=pending.request_id;
  }

  template <typename Service>
  typename Service::Response::SharedPtr request_scene(
      const typename rclcpp::Client<Service>::SharedPtr &client,
      const typename Service::Request::SharedPtr &request,
      const std::string &operation) {
    constexpr int attempts = 3;
    for (int attempt = 1; attempt <= attempts && rclcpp::ok(); ++attempt) {
      auto future = client->async_send_request(request);
      const auto status = rclcpp::spin_until_future_complete(
          shared_from_this(), future, 5s);
      if (status == rclcpp::FutureReturnCode::SUCCESS) {
        const auto response = future.get();
        if (!response) {
          throw std::runtime_error(operation + " returned no response");
        }
        return response;
      }
      client->remove_pending_request(future);
      if (status == rclcpp::FutureReturnCode::INTERRUPTED) {
        throw std::runtime_error(operation + " interrupted");
      }
      RCLCPP_WARN(
          get_logger(), "%s reply timed out (attempt %d/%d)",
          operation.c_str(), attempt, attempts);
    }
    throw std::runtime_error(operation + " failed after bounded retries");
  }

  std::unordered_set<std::string> registered_ids(
      const rclcpp::Client<GetScene>::SharedPtr &client) {
    auto request = std::make_shared<GetScene::Request>();
    request->components.components = request->components.WORLD_OBJECT_NAMES;
    const auto response = request_scene<GetScene>(
        client, request, "GetPlanningScene");
    std::unordered_set<std::string> ids;
    for (const auto &object : response->scene.world.collision_objects) {
      ids.insert(object.id);
    }
    return ids;
  }

  std::vector<double> read_array(
      const std::string &name,
      const std::size_t expected_size) {
    const auto values = get_parameter(name).as_double_array();

    if (values.size() != expected_size) {
      throw std::runtime_error(
          "Incorrect array size for parameter: " + name);
    }

    for (const double value : values) {
      if (!std::isfinite(value)) {
        throw std::runtime_error(
            "Non-finite value in parameter: " + name);
      }
    }

    return values;
  }

  geometry_msgs::msg::Pose read_pose(
      const std::string &prefix,
      const std::string &id) {

    const auto position =
        read_array(prefix + "position_m", 3);

    const auto orientation =
        read_array(prefix + "orientation_xyzw", 4);

    const double norm_squared =
        orientation[0] * orientation[0] +
        orientation[1] * orientation[1] +
        orientation[2] * orientation[2] +
        orientation[3] * orientation[3];

    if (std::abs(norm_squared - 1.0) > 0.01) {
      throw std::runtime_error(
          "Invalid orientation quaternion for: " + id);
    }

    geometry_msgs::msg::Pose pose;

    pose.position.x = position[0];
    pose.position.y = position[1];
    pose.position.z = (support_id_=="fixture_mat" && (id=="jaw_model" || id=="tool_rack"))
        ? support_top_ : position[2];

    pose.orientation.x = orientation[0];
    pose.orientation.y = orientation[1];
    pose.orientation.z = orientation[2];
    pose.orientation.w = orientation[3];

    return pose;
  }

  moveit_msgs::msg::CollisionObject create_box(
      const std::string &id,
      const std::string &prefix,
      const std::string &frame) {

    const auto dimensions =
        read_array(prefix + "dimensions_m", 3);

    for (const double dimension : dimensions) {
      if (dimension <= 0.0) {
        throw std::runtime_error(
            "Invalid box dimensions for: " + id);
      }
    }

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive.dimensions = {
        dimensions[0],
        dimensions[1],
        dimensions[2]
    };

    moveit_msgs::msg::CollisionObject object;
    object.id = id;
    object.header.frame_id = frame;
    object.pose.orientation.w = 1.0;

    object.primitives.push_back(primitive);
    object.primitive_poses.push_back(read_pose(prefix, id));

    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    RCLCPP_INFO(
        get_logger(),
        "Configured box '%s': %.3f x %.3f x %.3f m",
        id.c_str(),
        dimensions[0],
        dimensions[1],
        dimensions[2]);

    return object;
  }

  moveit_msgs::msg::CollisionObject create_mesh(
      const std::string &id,
      const std::string &prefix,
      const std::string &frame) {

    const auto resource =
        get_parameter(prefix + "mesh_resource").as_string();

    if (resource.empty()) {
      throw std::runtime_error(
          "Empty mesh resource for object: " + id);
    }

    const auto scale =
        read_array(prefix + "mesh_scale", 3);

    for (const double value : scale) {
      if (value <= 0.0) {
        throw std::runtime_error(
            "Invalid mesh scale for object: " + id);
      }
    }

    // Load STL geometry and apply the configured scale.
    const Eigen::Vector3d mesh_scale(
        scale[0], scale[1], scale[2]);

    std::unique_ptr<shapes::Mesh> mesh(
        shapes::createMeshFromResource(resource, mesh_scale));

    if (!mesh) {
      throw std::runtime_error(
          "Unable to load mesh: " + resource);
    }

    // Convert geometric_shapes mesh into a ROS message.
    shapes::ShapeMsg shape_message;

    if (!shapes::constructMsgFromShape(
            mesh.get(), shape_message)) {
      throw std::runtime_error(
          "Failed to convert mesh: " + resource);
    }

    const auto *mesh_message =
        boost::get<shape_msgs::msg::Mesh>(&shape_message);

    if (!mesh_message ||
        mesh_message->vertices.empty() ||
        mesh_message->triangles.empty()) {
      throw std::runtime_error(
          "Invalid mesh geometry for object: " + id);
    }

    moveit_msgs::msg::CollisionObject object;

    object.id = id;
    object.header.frame_id = frame;
    object.pose.orientation.w = 1.0;

    object.meshes.push_back(*mesh_message);
    object.mesh_poses.push_back(read_pose(prefix, id));
    if(id=="jaw_model" || id=="tool_rack"){
      // MOVE changes the object frame in this MoveIt version, not mesh_poses.
      object.pose=object.mesh_poses.front();
      object.mesh_poses.front()=geometry_msgs::msg::Pose();
      object.mesh_poses.front().orientation.w=1.0;
    }
    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    RCLCPP_INFO(
        get_logger(),
        "Configured mesh '%s': %zu vertices, %zu triangles",
        id.c_str(),
        mesh_message->vertices.size(),
        mesh_message->triangles.size());

    return object;
  }

  std::vector<geometry_msgs::msg::TransformStamped>
    workcell_transforms_;

  std::unique_ptr<tf2_ros::TransformBroadcaster>
      tf_broadcaster_;

  rclcpp::TimerBase::SharedPtr tf_timer_;
  std::string localization_frame_;
  std::size_t jaw_tf_index_=0;
  geometry_msgs::msg::Pose current_jaw_pose_,pending_jaw_pose_,table_pose_;
  std::vector<geometry_msgs::msg::PoseStamped> jaw_candidates_;
  std::vector<double> table_dimensions_;
  std::string support_id_="tabletop";
  double support_top_=0.;
  double table_height_=0,table_yaw_=0;
  uint64_t tracking_generation_=0;
  int64_t last_jaw_stamp_=0;
  bool updating_jaw_=false,jaw_locked_=false,localized_=false,stable_=false;
  std::chrono::steady_clock::time_point localization_started_;
  std::chrono::steady_clock::time_point last_valid_sample_;
  int64_t pending_update_id_=0;
  std::chrono::steady_clock::time_point update_deadline_;
  rclcpp::Client<ApplyScene>::SharedPtr runtime_apply_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr jaw_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stable_pub_,locked_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr jaw_subscription_;
  rclcpp::Subscription<dental_interfaces::msg::JawTracking>::SharedPtr tracking_subscription_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr jaw_lock_service_;
  rclcpp::TimerBase::SharedPtr update_watchdog_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<WorkcellNode>();

    node->apply_workcell();
    rclcpp::spin(node);

  } catch (const std::exception &e) {
    RCLCPP_ERROR(
        rclcpp::get_logger("dental_workcell"),
        "Workcell startup failed: %s",
        e.what());

    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
