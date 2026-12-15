#include <gtest/gtest.h>
#include "go_planner_perception/elevation_stair_layer.cuh"
#include "go_planner_perception/dynamic_tracker.hpp"

TEST(ElevationLayer, StairRequiresRepeatedConsistentRise) {
  EXPECT_TRUE(go_planner_perception::is_continuous_stair({0.f,.15f,.30f},.18f,.04f));
  EXPECT_FALSE(go_planner_perception::is_continuous_stair({0.f,.15f,.15f},.18f,.04f));
  EXPECT_FALSE(go_planner_perception::is_continuous_stair({0.f,.15f,.05f},.18f,.04f));
}

TEST(ElevationLayer, AccumulatesSlidesAndOnlyFillsOneLocallySupportedCell) {
  go_planner_perception::ElevationStairLayer layer(8,8,.05f);
  layer.observe(2,3,.20f,3);layer.observe(4,3,.22f,2);
  std::vector<float> height;std::vector<std::uint8_t> valid,measured,stance,interpolated;
  layer.materialize(height,valid,measured,stance,interpolated);
  const auto center=3u*8u+3u;
  EXPECT_EQ(valid[center],1);EXPECT_EQ(measured[center],0);EXPECT_EQ(interpolated[center],1);
  EXPECT_NEAR(height[center],.21f,1e-5);
  // No recursive fill: a cell supported only by the interpolated center stays unknown.
  EXPECT_EQ(valid[3u*8u+2u],1);  // direct observation
  EXPECT_EQ(valid[2u*8u+3u],0);
  layer.slide(1,0);
  layer.materialize(height,valid,measured,stance,interpolated);
  EXPECT_EQ(measured[3u*8u+1u],1);  // preserved overlap, shifted with the 3D map
  EXPECT_EQ(measured[3u*8u+7u],0);  // newly exposed strip is unknown
}

TEST(ElevationLayer, StanceSeedIsSupportOnlyAndDoesNotBecomeMeasured) {
  go_planner_perception::ElevationStairLayer layer(20,20,.05f);
  layer.seedDualCylinderFootprint(.50f,.50f,0.f,.12f);
  std::vector<float> height;std::vector<std::uint8_t> valid,measured,stance,interpolated;
  layer.materialize(height,valid,measured,stance,interpolated);
  const auto center=10u*20u+10u;
  EXPECT_EQ(valid[center],1);EXPECT_EQ(stance[center],1);EXPECT_EQ(measured[center],0);
}

TEST(ElevationLayer, InterpolatesSingleFiveCmShadowCellAcrossThreeCmSpeedBumpEdge) {
  go_planner_perception::ElevationStairLayer layer(8,8,.05f);
  // 0.031 m step difference across a 1-cell (5 cm) rear LiDAR shadow behind a 0.03 m threshold.
  layer.observe(2,3,-0.456f,4);
  layer.observe(4,3,-0.487f,4);
  std::vector<float> height;std::vector<std::uint8_t> valid,measured,stance,interpolated;
  layer.materialize(height,valid,measured,stance,interpolated);
  const auto shadow=3u*8u+3u;
  EXPECT_EQ(valid[shadow],1);
  EXPECT_EQ(measured[shadow],0);
  EXPECT_EQ(interpolated[shadow],1);
  EXPECT_NEAR(height[shadow],-0.4715f,1e-4);

  // Larger > 0.04 m cliff gap must NOT be interpolated into false support.
  go_planner_perception::ElevationStairLayer cliff(8,8,.05f);
  cliff.observe(2,3,0.00f,4);
  cliff.observe(4,3,0.06f,4);
  cliff.materialize(height,valid,measured,stance,interpolated);
  EXPECT_EQ(valid[shadow],0);
  EXPECT_EQ(interpolated[shadow],0);
}

TEST(DynamicTrack, ConstantVelocityPredictionIsFiniteAndMonotone) {
  go_planner_perception::DynamicTrack track;track.stamp_s=1.;track.confidence=.2;
  track.update({1.,0.,0.},1.1);track.update({1.1,0.,0.},1.2);
  const auto future=track.predict(.5);EXPECT_TRUE(std::isfinite(future[0]));
  EXPECT_GT(future[0],track.position[0]);EXPECT_GT(track.velocity[0],0.);
}
TEST(DynamicTrack, BoundingCenterDoesNotUseChangingReturnDensity){
  const auto center=go_planner_perception::observedBoxCenter({1.,2.,3.},{3.,4.,5.});
  EXPECT_DOUBLE_EQ(center[0],2.);EXPECT_DOUBLE_EQ(center[1],3.);EXPECT_DOUBLE_EQ(center[2],4.);
  EXPECT_FALSE(go_planner_perception::compatibleTrackShape({.2,.2,.2},{.8,.2,.2}));
  EXPECT_TRUE(go_planner_perception::compatibleTrackShape({.28,.33,.62},{.29,.32,.61}));
}
TEST(DynamicTrack, HorizontalEvidenceRejectsVerticalJitterAndOneFrameJump){
  go_planner_perception::HorizontalMotionEvidence vertical,jump,jitter;
  for(int i=0;i<10;++i){
    vertical.add({1.,2.,.04*i},1.+.1*i);
    jump.add({i<4?0.:.30,0.,0.},1.+.1*i);
    jitter.add({i%2?.02:-.02,0.,0.},1.+.1*i);
  }
  EXPECT_FALSE(vertical.coherent());EXPECT_FALSE(jump.coherent());EXPECT_FALSE(jitter.coherent());
}
TEST(DynamicTrack, HorizontalEvidenceAcceptsPersistentMotionAndResetsAcrossGap){
  go_planner_perception::HorizontalMotionEvidence moving;
  for(int i=0;i<8;++i)moving.add({1.,-.035*i,0.},1.+.1*i);
  EXPECT_TRUE(moving.coherent());
  moving.add({1.,-.3,0.},3.);EXPECT_FALSE(moving.coherent());
}

int main(int argc,char** argv){
  testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}
