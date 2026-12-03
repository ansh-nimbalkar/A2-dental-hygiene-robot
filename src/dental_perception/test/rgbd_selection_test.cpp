#include "dental_perception/rgbd_selection.hpp"
#include <gtest/gtest.h>

namespace dp=dental_perception;
namespace {
dp::Exposure frame(int64_t stamp){return {stamp,"camera_color_optical_frame",640,480};}
constexpr int64_t now=11000000000;
}
TEST(RgbdSelection, ChoosesEarlierFreshPairWhileNewestRobotTfIsDelayed) {
  const std::vector<dp::Exposure> frames{frame(10700000000),frame(10800000000),frame(10900000000)};
  std::string reason;std::vector<int64_t> lookups;
  auto ready=[&](const auto &e){lookups.push_back(e.stamp_ns);return e.stamp_ns<=10800000000;};
  const auto selected=dp::select_rgbd(frames,frames,frames[0],now,10600000000,10600000000,ready,reason);
  ASSERT_TRUE(selected);EXPECT_EQ(selected->rgb,1u);EXPECT_EQ(selected->depth,1u);
  EXPECT_EQ(lookups.front(),10900000000);for(auto stamp:lookups)EXPECT_GT(stamp,0);
}
TEST(RgbdSelection, BothRgbAndDepthNeedTheirOwnExposureTf) {
  const auto rgb=frame(10900000000),depth=frame(10920000000);std::string reason;
  auto ready=[&](const auto &e){return e.stamp_ns==rgb.stamp_ns;};
  EXPECT_FALSE(dp::select_rgbd({rgb},{depth},rgb,now,0,0,ready,reason));
  EXPECT_EQ(reason,"Waiting for exposure-time TF");
}
TEST(RgbdSelection, CanRetrySameExposureAfterTfArrivesWithoutReusingConsumedFrames) {
  const auto rgb=frame(10900000000);std::string reason;bool arrived=false;
  auto ready=[&](const auto &){return arrived;};
  EXPECT_FALSE(dp::select_rgbd({rgb},{rgb},rgb,now,10800000000,10800000000,ready,reason));
  arrived=true;
  EXPECT_TRUE(dp::select_rgbd({rgb},{rgb},rgb,now,10800000000,10800000000,ready,reason));
  EXPECT_FALSE(dp::select_rgbd({rgb},{rgb},rgb,now,rgb.stamp_ns,rgb.stamp_ns,ready,reason));
}
TEST(RgbdSelection, NearestRegisteredDepthIsPreferredOverNewestArrival) {
  const auto rgb=frame(10900000000);std::string reason;
  auto selected=dp::select_rgbd({rgb},{frame(10940000000),frame(10899000000)},rgb,now,0,0,{},reason);
  ASSERT_TRUE(selected);EXPECT_EQ(selected->depth,1u);
}
TEST(RgbdSelection, OutOfOrderDeliveryStillChoosesNewestExposure) {
  std::vector<dp::Exposure> frames{frame(10900000000),frame(10800000000)};std::string reason;
  auto selected=dp::select_rgbd(frames,frames,frames[0],now,0,0,{},reason);
  ASSERT_TRUE(selected);EXPECT_EQ(selected->rgb,0u);
}
TEST(RgbdSelection, MissingStaleFutureZeroOrReusedInputCannotAuthoriseInspection) {
  std::string reason;
  for(auto stamp:{int64_t(0),int64_t(10000000000),int64_t(11200000000)}){
    auto e=frame(stamp);EXPECT_FALSE(dp::select_rgbd({e},{e},e,now,0,0,{},reason));
  }
  auto e=frame(10900000000);
  EXPECT_FALSE(dp::select_rgbd({e},{e},std::nullopt,now,0,0,{},reason));
  EXPECT_FALSE(dp::select_rgbd({e},{},e,now,0,0,{},reason));
  EXPECT_FALSE(dp::select_rgbd({},{e},e,now,0,0,{},reason));
  EXPECT_FALSE(dp::select_rgbd({e},{e},e,now,0,e.stamp_ns,{},reason));
}
TEST(RgbdSelection, WrongFramesDimensionsOrExcessiveSkewAreRejectedBeforeTf) {
  const auto rgb=frame(10900000000);std::string reason;int calls=0;
  auto ready=[&](const auto &){++calls;return true;};
  auto bad=rgb;bad.frame="camera_depth_optical_frame";
  EXPECT_FALSE(dp::select_rgbd({rgb},{bad},rgb,now,0,0,ready,reason));
  bad=rgb;bad.width=320;
  EXPECT_FALSE(dp::select_rgbd({rgb},{bad},rgb,now,0,0,ready,reason));
  EXPECT_FALSE(dp::select_rgbd({rgb},{rgb},bad,now,0,0,ready,reason));
  EXPECT_FALSE(dp::select_rgbd({rgb},{frame(10800000000)},rgb,now,0,0,ready,reason));
  EXPECT_EQ(calls,0);
}
TEST(RgbdSelection, UnavailableSceneTfAlsoKeepsPairPending) {
  auto rgb=frame(10900000000);std::string reason;
  bool scene_ready=false;
  auto ready=[&](const auto &){return scene_ready;};
  EXPECT_FALSE(dp::select_rgbd({rgb},{rgb},rgb,now,0,0,ready,reason));
  scene_ready=true;EXPECT_TRUE(dp::select_rgbd({rgb},{rgb},rgb,now,0,0,ready,reason));
}
TEST(RgbdSelection, LatchedFactoryCameraInfoCanKeepItsOriginalTimestamp) {
  auto rgb=frame(10900000000),info=frame(0);std::string reason;
  EXPECT_TRUE(dp::select_rgbd({rgb},{rgb},info,now,0,0,{},reason));
}
TEST(RgbdSelection, RgbOnlyIgnoresMissingBadAndDelayedDepthAndItsTf) {
  const auto rgb=frame(10900000000);auto depth=frame(10920000000);depth.frame="bad_depth";
  std::string reason;std::vector<int64_t> looked_up;
  auto ready=[&](const auto &e){looked_up.push_back(e.stamp_ns);return e.stamp_ns==rgb.stamp_ns;};
  for(const auto &depths:{std::vector<dp::Exposure>{},std::vector<dp::Exposure>{depth}}){
    auto choice=dp::select_rgbd({rgb},depths,rgb,now,0,0,ready,reason,false);
    ASSERT_TRUE(choice);EXPECT_FALSE(choice->depth);EXPECT_EQ(choice->rgb,0u);
  }
  for(auto time:looked_up)EXPECT_EQ(time,rgb.stamp_ns);
}
TEST(RgbdSelection, RgbOnlyStillRequiresFreshRegisteredRgbAndExposureTf) {
  auto rgb=frame(10900000000);std::string reason;
  EXPECT_FALSE(dp::select_rgbd({rgb},{},rgb,now,0,0,[](const auto&){return false;},reason,false));
  EXPECT_EQ(reason,"Waiting for exposure-time TF");
  auto wrong=rgb;wrong.width=320;
  EXPECT_FALSE(dp::select_rgbd({rgb},{},wrong,now,0,0,{},reason,false));
  EXPECT_FALSE(dp::select_rgbd({rgb},{},rgb,now+1000000000,0,0,{},reason,false));
}
