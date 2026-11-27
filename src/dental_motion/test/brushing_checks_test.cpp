#include "brushing_checks.hpp"
#include <gtest/gtest.h>
#include <limits>
using namespace dental_motion;
namespace {
Eigen::Isometry3d hover() {
  auto p = Eigen::Isometry3d::Identity();
  p.translation().z() = .01;
  p.linear() = Eigen::AngleAxisd(3.141592653589793, Eigen::Vector3d::UnitX())
                   .toRotationMatrix();
  return p;
}
} // namespace
TEST(BrushStroke, ZeroCompressionAndCompleteRetraction) {
  const auto h = hover();
  const auto points =
      brush_points(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitZ(),
                   Eigen::Isometry3d::Identity(), h, {});
  ASSERT_EQ(points.size(), 23u);
  for (size_t i = 0; i + 1 < points.size(); ++i) {
    EXPECT_NEAR(points[i].z(), 0, 1e-12);
    EXPECT_LE(std::abs(points[i].x()), .002500001);
  }
  EXPECT_LT((points.back() - h.translation()).norm(), 1e-12);
  EXPECT_NEAR(points[1].x(), -.0025, 1e-12);
  EXPECT_NEAR(points[2].x(), .0025, 1e-12);
}
TEST(BrushStroke, EdgeStrokeStaysOnCrown) {
  auto h = hover();
  h.translation().x() = .0026;
  const auto points = brush_points({.0026, 0, 0}, Eigen::Vector3d::UnitZ(),
                                   Eigen::Isometry3d::Identity(), h, {});
  for (size_t i = 0; i + 1 < points.size(); ++i)
    EXPECT_LE(std::abs(points[i].x()), .002750001);
  EXPECT_GT(points[2].x() - points[1].x(), .0005);
}
TEST(BrushStroke, InvalidGeometryCannotStartContact) {
  EXPECT_THROW(brush_points({.004, 0, 0}, Eigen::Vector3d::UnitZ(),
                            Eigen::Isometry3d::Identity(), hover(), {}),
               std::runtime_error);
  auto h = hover();
  h.translation().z() = 0;
  EXPECT_THROW(brush_points(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitZ(),
                            Eigen::Isometry3d::Identity(), h, {}),
               std::runtime_error);
  EXPECT_THROW(brush_points(Eigen::Vector3d::Zero(), -Eigen::Vector3d::UnitZ(),
                            Eigen::Isometry3d::Identity(), hover(), {}),
               std::runtime_error);
}
TEST(BrushStroke, InvalidSettingsFail) {
  EXPECT_THROW((BrushStroke{.01, 3, .003}).validate(), std::runtime_error);
  EXPECT_THROW((BrushStroke{.001, 0, .003}).validate(), std::runtime_error);
  EXPECT_THROW((BrushStroke{.001, 3, std::numeric_limits<double>::quiet_NaN()})
                   .validate(),
               std::runtime_error);
}
TEST(ContactForce, BaselineSubtractionAndCutoff) {
  ForceReading r{{0, 0, 12}, "tool0_controller", 10., 20.};
  EXPECT_TRUE(force_fault(r, {0, 0, 11}, r.frame, 2, 10.1, 20.1).empty());
  r.force.x() = 2.;
  EXPECT_EQ(force_fault(r, {0, 0, 11}, r.frame, 2, 10.1, 20.1),
            "Contact force limit exceeded");
}
TEST(ContactForce, InvalidStaleAndMissingLimitFail) {
  ForceReading r{{0, 0, 0}, "tool0_controller", 10., 20.};
  EXPECT_FALSE(force_fault(r, {0, 0, 0}, r.frame, 0, 10.1, 20.1).empty());
  EXPECT_FALSE(force_fault(r, {0, 0, 0}, "other", 2, 10.1, 20.1).empty());
  EXPECT_FALSE(force_fault(r, {0, 0, 0}, r.frame, 2, 10.3, 20.1).empty());
  EXPECT_FALSE(force_fault(r, {0, 0, 0}, r.frame, 2, 10.1, 20.3).empty());
  r.force.z() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(force_fault(r, {0, 0, 0}, r.frame, 2, 10.1, 20.1).empty());
}

TEST(BrushStroke, RehearsalPreservesTcpAndMaintainsStandoff) {
  const auto h = hover();
  const auto points =
      brush_points(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitZ(),
                   Eigen::Isometry3d::Identity(), h, {}, .01);
  ASSERT_EQ(points.size(), 23u);
  for (const auto &p : points)
    EXPECT_NEAR(p.z(), .01, 1e-12);
  EXPECT_LT((points.back() - h.translation()).norm(), 1e-12);
  EXPECT_THROW(brush_points(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitZ(),
                            Eigen::Isometry3d::Identity(), h, {}, -.001),
               std::runtime_error);
  auto low = h;
  low.translation().z() = .006;
  EXPECT_THROW(brush_points(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitZ(),
                            Eigen::Isometry3d::Identity(), low, {}, .01),
               std::runtime_error);
}

TEST(BrushStroke, RaisedContactPreservesRehearsalXYAndReturnsToOriginalHover) {
  const auto h=hover();
  const BrushStroke stroke;
  const auto contact=brush_points(Eigen::Vector3d::Zero(),Eigen::Vector3d::UnitZ(),
                                Eigen::Isometry3d::Identity(),h,stroke,.004);
  const auto rehearsal=brush_points(Eigen::Vector3d::Zero(),Eigen::Vector3d::UnitZ(),
                                  Eigen::Isometry3d::Identity(),h,stroke,.01);
  ASSERT_EQ(contact.size(),rehearsal.size());
  for(std::size_t i=0;i+1<contact.size();++i){
    EXPECT_NEAR(contact[i].x(),rehearsal[i].x(),1e-12);
    EXPECT_NEAR(contact[i].y(),rehearsal[i].y(),1e-12);
    EXPECT_NEAR(rehearsal[i].z()-contact[i].z(),.006,1e-12);
    EXPECT_NEAR(contact[i].z(),.004,1e-12);
  }
  EXPECT_LT((contact.back()-rehearsal.back()).norm(),1e-12);
}

TEST(BrushStroke, RaisedPlaneFollowsToothNormalAndNeverChangesTheTargetOrHover) {
  auto tooth=Eigen::Isometry3d::Identity();
  tooth.linear()=Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitY()).toRotationMatrix();
  tooth.translation()=Eigen::Vector3d(.2,.1,.03);
  const Eigen::Vector3d point=tooth.translation(),normal=tooth.linear().col(2);
  auto h=hover();h.linear()=tooth.linear()*h.linear();h.translation()=point+.01*normal;
  const auto points=brush_points(point,normal,tooth,h,{},.004);
  for(std::size_t i=0;i+1<points.size();++i)
    EXPECT_NEAR((points[i]-point).dot(normal),.004,1e-12);
  EXPECT_LT((points.back()-h.translation()).norm(),1e-12);
  EXPECT_THROW(brush_points(point,normal,tooth,h,{},.02),std::runtime_error);
}

TEST(BrushStroke, SlightlyWiderFasterDefaultsStillHaveBoundedSettings) {
  EXPECT_NO_THROW((BrushStroke{.0025,10,.035}).validate());
  EXPECT_THROW((BrushStroke{.0026,10,.035}).validate(),std::runtime_error);
  EXPECT_THROW((BrushStroke{.0025,10,.036}).validate(),std::runtime_error);
  EXPECT_THROW(brush_points(Eigen::Vector3d::Zero(),Eigen::Vector3d::UnitZ(),
                           Eigen::Isometry3d::Identity(),hover(),{},.031),std::runtime_error);
}
