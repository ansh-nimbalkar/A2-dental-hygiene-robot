#include "tooth_orientation.hpp"
#include <gtest/gtest.h>
#include <limits>

using dental_supervisor::tooth_aligned_rotation;
namespace {
constexpr double pi=3.141592653589793;
tf2::Matrix3x3 rpy(double roll,double pitch,double yaw){
  tf2::Matrix3x3 r;r.setRPY(roll,pitch,yaw);return r;
}
double angle(const tf2::Matrix3x3 &a,const tf2::Matrix3x3 &b){
  tf2::Quaternion qa,qb;a.getRotation(qa);b.getRotation(qb);return qa.angleShortestPath(qb);
}
void parallel(const tf2::Matrix3x3 &r,const tf2::Vector3 &outward,const tf2::Vector3 &axis){
  const auto n=outward.normalized();
  const auto projected=(axis-n*axis.dot(n)).normalized();
  EXPECT_NEAR(std::abs(r.getColumn(0).dot(projected)),1.,1e-12);
  EXPECT_NEAR(r.getColumn(2).dot(-n),1.,1e-12);
  EXPECT_NEAR(r.determinant(),1.,1e-12);
}
}
TEST(ToothOrientation, FollowsIndividualCrownInsteadOfWholeJaw){
  const auto tooth=rpy(0,0,.7),current=rpy(pi,0,0);
  const auto r=tooth_aligned_rotation({0,0,1},tooth,current);
  parallel(r,{0,0,1},tooth.getColumn(0));
  EXPECT_NEAR(r.getColumn(0).dot(tooth.getColumn(0)),1.,1e-12);
  EXPECT_NEAR(angle(r,current),.7,1e-12);
}
TEST(ToothOrientation, ChoosesNearerParallelHeadingInsteadOfHalfTurn){
  const auto tooth=rpy(0,0,pi-.15),current=rpy(pi,0,0);
  const auto r=tooth_aligned_rotation({0,0,1},tooth,current);
  parallel(r,{0,0,1},tooth.getColumn(0));
  EXPECT_NEAR(r.getColumn(0).dot(tooth.getColumn(0)),-1.,1e-12);
  EXPECT_NEAR(angle(r,current),.15,1e-12);
}
TEST(ToothOrientation, FollowsTiltedJawAndProjectedSurfaceNormal){
  const auto tooth=rpy(.12,.18,.6),current=rpy(pi,0,.2);
  const auto outward=(tooth.getColumn(2)+.02*tooth.getColumn(0)).normalized();
  parallel(tooth_aligned_rotation(outward,tooth,current),outward,tooth.getColumn(0));
}
TEST(ToothOrientation, NearestFullRotationAcrossAllTeethAndIncomingHeadings){
  for(double yaw:{-.89,-.76,-.57,-.31,-.068,.068,.31,.57,.76,.89})
    for(double incoming:{-2.8,-1.,0.,1.,2.8}){
      const auto tooth=rpy(.1,-.08,yaw),current=rpy(pi-.2,.15,incoming);
      const auto r=tooth_aligned_rotation(tooth.getColumn(2),tooth,current);
      parallel(r,tooth.getColumn(2),tooth.getColumn(0));
      const auto other=r*rpy(0,0,pi);
      EXPECT_LE(angle(r,current),angle(other,current)+1e-12);
    }
}
TEST(ToothOrientation, AlreadyAlignedHeadingDoesNotChange){
  const auto tooth=rpy(0,0,.8),current=tooth*rpy(pi,0,0);
  EXPECT_NEAR(angle(tooth_aligned_rotation({0,0,1},tooth,current),current),0.,1e-7);
}
TEST(ToothOrientation, InvalidNormalsOrDegenerateAxesAreRejected){
  const auto tooth=rpy(0,0,0),current=rpy(pi,0,0);
  EXPECT_THROW(tooth_aligned_rotation({0,0,0},tooth,current),std::runtime_error);
  EXPECT_THROW(tooth_aligned_rotation({1,0,0},tooth,current),std::runtime_error);
  EXPECT_THROW(tooth_aligned_rotation({0,0,std::numeric_limits<double>::quiet_NaN()},tooth,current),std::runtime_error);
  auto bad=tooth;bad[0][0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(tooth_aligned_rotation({0,0,1},bad,current),std::runtime_error);
}
