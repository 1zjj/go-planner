#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include "go_planner_common/payload_sampler.hpp"

TEST(PayloadSampler, LongRodHasNinetySixPointsAndAllCorners) {
  const auto payload=go_planner_common::load_payload_yaml(
      GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  ASSERT_EQ(payload.boxes.size(),1u);
  EXPECT_NEAR(payload.boxes[0].size[1],1.5,1e-12);
  EXPECT_NEAR(payload.mass_kg,1.2,1e-12);
  const auto points=go_planner_common::sample_payload_surface(payload,96,0.035);
  ASSERT_EQ(points.size(),96u);
  const auto corners=std::count_if(points.begin(),points.end(),[](const auto& p){return p.is_corner;});
  EXPECT_EQ(corners,8);
  for (const auto& p:points) EXPECT_NEAR(p.radius,0.035,1e-12);
  for (int mask=0;mask<8;++mask) {
    const double x=(mask&1)?0.0225:-0.0225;
    const double y=(mask&2)?0.75:-0.75;
    const double z=(mask&4)?0.0225:-0.0225;
    EXPECT_TRUE(std::any_of(points.begin(),points.end(),[&](const auto& p){
      return p.is_corner && std::abs(p.xyz[0]-x)<1e-12 &&
             std::abs(p.xyz[1]-y)<1e-12 && std::abs(p.xyz[2]-z)<1e-12;
    }));
  }
}

TEST(PayloadSampler, CompositeGeometryRetainsEightCornersPerPart) {
  const auto payload=go_planner_common::load_payload_yaml(
      GO_PLANNER_TEST_PAYLOADS,"irregular_frame");
  const auto points=go_planner_common::sample_payload_surface(payload,96,0.035);
  ASSERT_EQ(points.size(),96u);
  const auto corners=std::count_if(points.begin(),points.end(),[](const auto& p){return p.is_corner;});
  EXPECT_EQ(corners,8*payload.boxes.size());
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
