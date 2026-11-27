#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace dental_supervisor {
struct RearmPose {
  std::array<double,3> xyz{};
  std::array<double,4> xyzw{0.,0.,0.,1.};
  bool valid() const {
    double norm=0.;
    for(double v:xyz)if(!std::isfinite(v))return false;
    for(double v:xyzw){if(!std::isfinite(v))return false;norm+=v*v;}
    return std::abs(norm-1.)<.02;
  }
  double distance(const RearmPose &other) const {
    double squared=0.;
    for(int i=0;i<3;++i)squared+=(xyz[i]-other.xyz[i])*(xyz[i]-other.xyz[i]);
    return std::sqrt(squared);
  }
  double angle(const RearmPose &other) const {
    double dot=0.,a=0.,b=0.;
    for(int i=0;i<4;++i){dot+=xyzw[i]*other.xyzw[i];a+=xyzw[i]*xyzw[i];b+=other.xyzw[i]*other.xyzw[i];}
    return 2*std::acos(std::clamp(std::abs(dot)/std::sqrt(a*b),0.,1.));
  }
};
struct RearmSettings {
  double loss_s=3.,translation_m=.010,rotation_rad=.0872664626,countdown_s=3.;
  void validate() const {
    if(!std::isfinite(loss_s)||loss_s<3.||!std::isfinite(translation_m)||translation_m<=0.||
       !std::isfinite(rotation_rad)||rotation_rad<=0.||rotation_rad>3.1415926536||
       !std::isfinite(countdown_s)||countdown_s<0.)
      throw std::runtime_error("Repeat mode needs >=3 s jaw loss, positive pose-change thresholds and a nonnegative countdown");
  }
};
enum class RearmPhase {WaitingForLoss,ConfirmingLoss,WaitingForChangedPose,Countdown,Ready};

// Only distinct, fresh image-time observations advance either timer. Stale
// streams/invalid geometry cannot impersonate a deliberate jaw-removal event.
class CycleRearm {
public:
  CycleRearm(RearmPose previous,RearmSettings settings={}):previous_(previous),settings_(settings){
    settings_.validate();
    if(!previous_.valid())throw std::runtime_error("Invalid previous overview jaw pose");
  }
  RearmPhase observe(double captured_s,bool fresh,bool occluded,bool tracking,
                     bool stable,const RearmPose &pose={}) {
    if(!fresh||!std::isfinite(captured_s))return interrupt();
    if(last_capture_ && captured_s<=*last_capture_)return phase_;
    if(last_capture_ && captured_s-*last_capture_>.8)interrupt();
    last_capture_=captured_s;
    if(!loss_confirmed_){
      if(!occluded)return interrupt();
      if(!loss_since_)loss_since_=captured_s;
      phase_=RearmPhase::ConfirmingLoss;
      if(captured_s-*loss_since_+1e-9>=settings_.loss_s){
        loss_confirmed_=true;phase_=RearmPhase::WaitingForChangedPose;
      }
      return phase_;
    }
    const bool changed=pose.valid() &&
        (pose.distance(previous_)+1e-12>=settings_.translation_m ||
         pose.angle(previous_)+1e-12>=settings_.rotation_rad);
    if(!tracking||!stable||!changed)return interrupt();
    if(!countdown_since_ || pose.distance(candidate_)>.003 || pose.angle(candidate_)>.02){
      countdown_since_=captured_s;candidate_=pose;
    }
    phase_=captured_s-*countdown_since_+1e-9>=settings_.countdown_s?RearmPhase::Ready:RearmPhase::Countdown;
    return phase_;
  }
  double remaining_s() const {
    return countdown_since_ && last_capture_?
        std::max(0.,settings_.countdown_s-(*last_capture_-*countdown_since_)):settings_.countdown_s;
  }
private:
  RearmPhase interrupt(){
    loss_since_.reset();countdown_since_.reset();
    phase_=loss_confirmed_?RearmPhase::WaitingForChangedPose:RearmPhase::WaitingForLoss;
    return phase_;
  }
  RearmPose previous_,candidate_;
  RearmSettings settings_;
  std::optional<double> last_capture_,loss_since_,countdown_since_;
  bool loss_confirmed_=false;
  RearmPhase phase_=RearmPhase::WaitingForLoss;
};
} // namespace dental_supervisor
