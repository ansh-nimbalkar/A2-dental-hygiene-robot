#include "joint_motion.hpp"
#include <gtest/gtest.h>

namespace dm=dental_motion;
namespace {
constexpr double pi=dm::full_turn/2;
constexpr double degree=pi/180.;
struct Point { std::vector<double> positions; };
struct Trajectory {
  std::vector<std::string> joint_names;
  std::vector<Point> points;
};
struct Plan {
  struct { Trajectory joint_trajectory; } trajectory_;
  struct { struct {
    std::vector<std::string> name;
    std::vector<double> position;
  } joint_state; } start_state_;
};
Plan plan(std::vector<Point> points) {
  Plan p;p.trajectory_.joint_trajectory={{"wrist_3_joint"},std::move(points)};
  p.start_state_.joint_state.name={"wrist_3_joint"};
  p.start_state_.joint_state.position={0.};return p;
}
}

TEST(JointMotion, ChoosesTwoDegreeDirectionAcrossAngleBoundary) {
  EXPECT_NEAR(dm::nearest_revolute_position(-179*degree,179*degree,-2*pi,2*pi),181*degree,1e-12);
  EXPECT_NEAR(dm::nearest_revolute_position(179*degree,-179*degree,-2*pi,2*pi),-181*degree,1e-12);
}
TEST(JointMotion, RespectsHardBoundsWhenShorterWindingIsUnavailable) {
  EXPECT_NEAR(dm::nearest_revolute_position(-179*degree,179*degree,-pi,pi),-179*degree,1e-12);
  EXPECT_THROW(dm::nearest_revolute_position(pi,0.,-.1,.1),std::invalid_argument);
  EXPECT_THROW(dm::nearest_revolute_position(0.,0.,1.,-1.),std::invalid_argument);
}
TEST(JointMotion, HandlesMultipleTurnsAndRejectsNonfiniteGoals) {
  EXPECT_NEAR(std::abs(dm::nearest_revolute_position(9*pi,0.,-2*pi,2*pi)),pi,1e-12);
  EXPECT_THROW(dm::nearest_revolute_position(NAN,0.),std::invalid_argument);
}
TEST(JointMotion, WristTravelHasExtraWeightWithoutIgnoringArmMotion) {
  const std::vector<std::string> names={"elbow_joint","wrist_1_joint"};
  const auto a=dm::joint_travel(names,{0.,0.},{.1,.4});
  const auto b=dm::joint_travel(names,{0.,0.},{.4,.1});
  EXPECT_NEAR(a.total,b.total,1e-12);EXPECT_GT(a.cost(),b.cost());
  EXPECT_THROW(dm::joint_travel(names,{0.},{0.,0.}),std::invalid_argument);
}
TEST(JointMotion, ScoresWholeTrajectoryRatherThanEndpoint) {
  Trajectory direct{{"wrist_3_joint"},{{{0.}},{{.1}}}};
  Trajectory detour{{"wrist_3_joint"},{{{0.}},{{1.}},{{.1}}}};
  EXPECT_GT(dm::trajectory_travel(detour).cost(),dm::trajectory_travel(direct).cost());
  EXPECT_NEAR(dm::trajectory_travel(detour).wrist,1.9,1e-12);
}
TEST(JointMotion, RawFullTurnCannotBeHiddenByEquivalentEndpoint) {
  auto p=plan({{{0.}},{{dm::full_turn}},{{0.}}});std::string reason;
  EXPECT_FALSE(dm::trajectory_within_joint_limit(p,dm::full_turn-1e-6,reason));
  EXPECT_NE(reason.find("peak 360."),std::string::npos);
}
TEST(JointMotion, ReportsPeakRatherThanFirstLimitCrossing) {
  auto p=plan({{{0.}},{{1.1}},{{2.}}});std::string reason;
  EXPECT_FALSE(dm::trajectory_within_joint_limit(p,1.,reason));
  EXPECT_NE(reason.find("peak 114.591559"),std::string::npos);
  EXPECT_TRUE(dm::trajectory_within_joint_limit(p,dm::full_turn-1e-6,reason));
}
TEST(JointMotion, RejectsMalformedOrNonfiniteTrajectories) {
  auto p=plan({{{0.}},{{NAN}}});std::string reason;
  EXPECT_FALSE(dm::trajectory_within_joint_limit(p,1.,reason));
  p.trajectory_.joint_trajectory.points.back().positions.clear();
  EXPECT_FALSE(dm::trajectory_within_joint_limit(p,1.,reason));
  p.trajectory_.joint_trajectory.points.clear();
  EXPECT_FALSE(dm::trajectory_within_joint_limit(p,1.,reason));
}
TEST(JointMotion, NoopMustMatchRecordedStart) {
  auto p=plan({{{0.}}});std::string reason;
  EXPECT_TRUE(dm::trajectory_within_joint_limit(p,1.,reason));
  p.trajectory_.joint_trajectory.points.front().positions[0]=.1;
  EXPECT_FALSE(dm::trajectory_within_joint_limit(p,1.,reason));
}
