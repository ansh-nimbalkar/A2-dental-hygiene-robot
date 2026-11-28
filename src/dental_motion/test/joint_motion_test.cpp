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
TEST(JointMotion, BroadWindowAllowsLargeTransitAndKeepsCommissioningOverride) {
  std::string reason;
  EXPECT_TRUE(dm::trajectory_within_joint_limit(plan({{{0.}},{{165*degree}}}),pi,reason));
  EXPECT_FALSE(dm::trajectory_within_joint_limit(plan({{{0.}},{{181*degree}}}),pi,reason));
  EXPECT_DOUBLE_EQ(dm::joint_window_limit(pi),pi);
  EXPECT_DOUBLE_EQ(dm::joint_window_limit(pi,.7),.7);
  for(double value:{0.,-1.,std::numeric_limits<double>::quiet_NaN(),dm::full_turn})
    EXPECT_THROW(dm::joint_window_limit(value),std::invalid_argument);
}
TEST(JointMotion, BroadRawWindowPreservesShortAngleBoundaryCrossing) {
  auto p=plan({{{179*degree}},{{181*degree}}});std::string reason;
  EXPECT_TRUE(dm::trajectory_within_joint_limit(p,pi,reason));
  EXPECT_TRUE(dm::transit_without_joint_loops(p.trajectory_.joint_trajectory,reason));
}
TEST(JointMotion, TransitCannotLoopOutAndBackWithinAngularWindow) {
  auto p=plan({{{0.}},{{170*degree}},{{-170*degree}},{{0.}}});std::string reason;
  EXPECT_TRUE(dm::trajectory_within_joint_limit(p,pi,reason));
  EXPECT_FALSE(dm::transit_without_joint_loops(p.trajectory_.joint_trajectory,reason));
  EXPECT_NE(reason.find("wrist_3_joint"),std::string::npos);
  EXPECT_TRUE(dm::transit_without_joint_loops(plan({{{0.}},{{165*degree}}}).trajectory_.joint_trajectory,reason));
}
TEST(JointMotion, Rejects270DegreeWristRouteAndAcceptsNearest90DegreeRoute) {
  std::string reason;
  EXPECT_FALSE(dm::transit_without_joint_loops(plan({{{0.}},{{-270*degree}}}).trajectory_.joint_trajectory,reason));
  const double nearest=dm::nearest_revolute_position(-270*degree,0.,-2*pi,2*pi);
  EXPECT_NEAR(nearest,90*degree,1e-12);
  EXPECT_TRUE(dm::transit_without_joint_loops(plan({{{0.}},{{nearest}}}).trajectory_.joint_trajectory,reason));
}
TEST(JointMotion, TightCorridorContainsShortBoundaryCrossing) {
  const auto range=dm::joint_path_interval(179*degree,181*degree,150*degree,15*degree);
  EXPECT_NEAR(range.first,164*degree,1e-12);EXPECT_NEAR(range.second,196*degree,1e-12);
  EXPECT_THROW(dm::joint_path_interval(0.,180*degree,150*degree,15*degree),std::invalid_argument);
}
TEST(JointMotion, RejectsUnnecessaryBacktrackingButAllowsSmallObstacleDetour) {
  std::string reason;
  EXPECT_FALSE(dm::transit_without_joint_loops(plan({{{0.}},{{135*degree}},{{90*degree}}}).trajectory_.joint_trajectory,reason));
  EXPECT_NE(reason.find("detour"),std::string::npos);
  EXPECT_TRUE(dm::transit_without_joint_loops(plan({{{0.}},{{-10*degree}},{{90*degree}}}).trajectory_.joint_trajectory,reason));
}
TEST(JointMotion, TransitBudgetsAndEmptyPathsAreValidated) {
  std::string reason;Trajectory empty;
  EXPECT_FALSE(dm::transit_without_joint_loops(empty,reason));
  const auto t=plan({{{0.}},{{.1}}}).trajectory_.joint_trajectory;
  EXPECT_THROW(dm::transit_without_joint_loops(t,reason,dm::full_turn),std::invalid_argument);
  EXPECT_THROW(dm::transit_without_joint_loops(t,reason,pi,-1.),std::invalid_argument);
}
