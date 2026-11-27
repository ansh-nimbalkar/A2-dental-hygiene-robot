#include "cycle_rearm.hpp"
#include <gtest/gtest.h>
#include <limits>
using namespace dental_supervisor;
namespace {
RearmPose moved(double x=.02,double yaw=0.){
  return {{x,0,0},{0,0,std::sin(yaw/2),std::cos(yaw/2)}};
}
void loss(CycleRearm &r,double start=10.){
  for(int i=0;i<=6;++i)r.observe(start+.5*i,true,true,false,false);
}
}
TEST(CycleRearm, RequiresThreeFullSecondsOfDistinctFreshOcclusion){
  CycleRearm r({});
  for(int i=0;i<6;++i)
    EXPECT_EQ(r.observe(10.+.5*i,true,true,false,false),RearmPhase::ConfirmingLoss);
  EXPECT_EQ(r.observe(13.,true,true,false,false),RearmPhase::WaitingForChangedPose);
  EXPECT_EQ(r.observe(13.5,true,false,true,true,moved()),RearmPhase::Countdown);
  for(int i=1;i<6;++i)
    EXPECT_EQ(r.observe(13.5+.5*i,true,false,true,true,moved()),RearmPhase::Countdown);
  EXPECT_EQ(r.observe(16.5,true,false,true,true,moved()),RearmPhase::Ready);
}
TEST(CycleRearm, BriefOcclusionCannotArmEvenWhenJawMoves){
  CycleRearm r({});
  for(int i=0;i<6;++i)r.observe(10.+.5*i,true,true,false,false);
  for(int i=0;i<20;++i)
    EXPECT_EQ(r.observe(13.+.5*i,true,false,true,true,moved()),RearmPhase::WaitingForLoss);
}
TEST(CycleRearm, StaleCameraOrInvalidGeometryIsNotJawRemoval){
  for(bool fresh:{false,true}){
    CycleRearm r({});
    for(int i=0;i<10;++i)r.observe(10.+.5*i,fresh,false,false,false);
    EXPECT_EQ(r.observe(15.,true,false,true,true,moved()),RearmPhase::WaitingForLoss);
  }
}
TEST(CycleRearm, DuplicateAndInterruptedFramesCannotAdvanceLossTimer){
  CycleRearm r({});r.observe(10.,true,true,false,false);
  for(int i=0;i<40;++i)
    EXPECT_EQ(r.observe(10.,true,true,false,false),RearmPhase::ConfirmingLoss);
  r.observe(10.,false,true,false,false);
  EXPECT_EQ(r.observe(13.,true,true,false,false),RearmPhase::ConfirmingLoss);
  for(int i=1;i<=5;++i)r.observe(13.+.5*i,true,true,false,false);
  EXPECT_EQ(r.observe(15.6,true,false,true,true,moved()),RearmPhase::WaitingForLoss);
}
TEST(CycleRearm, SamePoseAndJitterCannotTriggerAnotherCycle){
  CycleRearm r({});loss(r);
  for(int i=1;i<40;++i)
    EXPECT_EQ(r.observe(13.+.5*i,true,false,true,true,moved(.003,.02)),RearmPhase::WaitingForChangedPose);
}
TEST(CycleRearm, EitherTranslationOrRotationCanConfirmANewJaw){
  for(const auto &pose:{moved(.012,0),moved(0,.12)}){
    CycleRearm r({});loss(r);
    for(int i=1;i<=6;++i)
      EXPECT_EQ(r.observe(13.+.5*i,true,false,true,true,pose),RearmPhase::Countdown);
    EXPECT_EQ(r.observe(16.5,true,false,true,true,pose),RearmPhase::Ready);
  }
}
TEST(CycleRearm, UnsettledWorkcellCannotBeginCountdown){
  CycleRearm r({});loss(r);
  for(int i=1;i<20;++i)
    EXPECT_EQ(r.observe(13.+.5*i,true,false,true,false,moved()),RearmPhase::WaitingForChangedPose);
}
TEST(CycleRearm, MovementOrOcclusionRestartsTheClearCountdown){
  CycleRearm r({});loss(r);
  r.observe(13.5,true,false,true,true,moved());
  r.observe(14.,true,false,true,true,moved());
  EXPECT_EQ(r.observe(14.5,true,false,true,true,moved(.025)),RearmPhase::Countdown);
  EXPECT_GT(r.remaining_s(),2.9);
  EXPECT_EQ(r.observe(15.,true,true,false,false),RearmPhase::WaitingForChangedPose);
  for(int i=0;i<=5;++i)
    EXPECT_EQ(r.observe(15.5+.5*i,true,false,true,true,moved(.025)),RearmPhase::Countdown);
  EXPECT_EQ(r.observe(18.5,true,false,true,true,moved(.025)),RearmPhase::Ready);
}
TEST(CycleRearm, InvalidPoseAndQuaternionSignCannotImpersonatePoseChange){
  CycleRearm r({});loss(r);
  RearmPose sign;sign.xyzw[3]=-1.;
  EXPECT_EQ(r.observe(13.5,true,false,true,true,sign),RearmPhase::WaitingForChangedPose);
  auto invalid=moved();invalid.xyzw={0,0,0,0};
  EXPECT_EQ(r.observe(14.,true,false,true,true,invalid),RearmPhase::WaitingForChangedPose);
}
TEST(CycleRearm, ConfigurationCannotShortenTheRequiredThreeSecondLoss){
  EXPECT_THROW((CycleRearm({},RearmSettings{2.9,.01,.1,3.})),std::runtime_error);
  EXPECT_THROW((CycleRearm({},RearmSettings{3.,0.,.1,3.})),std::runtime_error);
  EXPECT_THROW((CycleRearm({},RearmSettings{3.,.01,.1,-1.})),std::runtime_error);
  EXPECT_THROW((CycleRearm({},RearmSettings{std::numeric_limits<double>::quiet_NaN(),.01,.1,3.})),std::runtime_error);
}
