#include <gtest/gtest.h>
#include <random>
#include <go_planner_control/safety_core.hpp>
using namespace go_planner_control;
go_planner_msgs::WholeBodyTraj makeTrajectory(){
  go_planner_msgs::WholeBodyTraj t;t.header.frame_id="world";t.header.stamp=ros::Time(10);
  t.trajectory_id=1;t.dt=ros::Duration(.08);t.horizon_steps=3;t.points.resize(3);
  for(int i=0;i<3;++i){t.points[i].x=.1*.08*(i+1);t.points[i].vx=.1;t.points[i].q[0]=.2*.08*(i+1);t.points[i].dq[0]=.2;}return t;
}
TEST(ControlSafety,FreshnessRejectsFutureAndStale){
  EXPECT_TRUE(freshStamp(10.,9.95,.1));EXPECT_FALSE(freshStamp(10.,9.8,.1));
  EXPECT_FALSE(freshStamp(10.,10.03,.1));EXPECT_FALSE(freshStamp(10.,0.,.1));
  // Cloud freshness threshold relaxed to 0.35 s for 10 Hz LiDAR pipeline latency (105-202 ms)
  // while still strictly halting genuine stream dropouts (> 0.35 s).
  EXPECT_NEAR(kCloudFreshnessS,0.35,1e-9);
  EXPECT_TRUE(freshStamp(10.,9.79,kCloudFreshnessS));   // 210 ms age -> fresh
  EXPECT_TRUE(freshStamp(10.,9.66,kCloudFreshnessS));   // 340 ms age -> fresh
  EXPECT_FALSE(freshStamp(10.,9.64,kCloudFreshnessS));  // 360 ms age -> stale halt
}
TEST(ControlSafety,CandidateValidation){
  auto t=makeTrajectory();std::string reason;EXPECT_TRUE(validTrajectory(t,reason));
  t.points[1].vx=.3;EXPECT_FALSE(validTrajectory(t,reason));
  t=makeTrajectory();t.points[1].vx=-.30;t.points[1].vy=0.;EXPECT_TRUE(validTrajectory(t,reason));
  t=makeTrajectory();t.points[1].vx=-.35;t.points[1].vy=0.;EXPECT_FALSE(validTrajectory(t,reason));
  t=makeTrajectory();t.points[1].q[2]=std::numeric_limits<double>::quiet_NaN();EXPECT_FALSE(validTrajectory(t,reason));
}
TEST(ControlSafety,AfterStepMessageInterpolatesWithoutInitialJump){
  auto t=makeTrajectory();EXPECT_NEAR(trajectoryAt(t,0.).x,0.,1e-9);EXPECT_NEAR(trajectoryAt(t,0.).q[0],0.,1e-9);
  EXPECT_NEAR(trajectoryAt(t,.04).x,.004,1e-9);EXPECT_NEAR(trajectoryAt(t,.12).x,.012,1e-9);
  EXPECT_NEAR(trajectoryAt(t,.12).q[0],.024,1e-9);
}
TEST(ControlSafety,RawShieldIgnoresGroundAndExactSelfOnly){
  std::vector<ShieldSphere> current{{0,0,.4,.2}},future{{.1,0,.4,.2}};
  EXPECT_TRUE(std::isinf(rawPreviewClearance({{.1,0,0}},current,future,0)));
  EXPECT_TRUE(std::isinf(rawPreviewClearance({{0,0,.4}},current,future,0,true)));
  EXPECT_NEAR(rawPreviewClearance({{.32,0,.4}},current,future,0),.02,1e-9);
}
TEST(ControlSafety,IntrudingScenePointInsideSelfProxyIsNotMasked){
  std::vector<ShieldSphere> current{{0,0,.4,.2}},future{{.1,0,.4,.2}};
  EXPECT_LT(rawPreviewClearance({{0,0,.4}},current,future,0),.03);
}
TEST(ControlSafety,HardClearanceAndSmoothSlowdown){
  EXPECT_EQ(protectionScale(.0299),0.);
  EXPECT_EQ(protectionScale(std::numeric_limits<double>::quiet_NaN()),0.);
  EXPECT_NEAR(protectionScale(.03),.25,1e-9);
  EXPECT_NEAR(protectionScale(.065),.625,1e-9);
  EXPECT_NEAR(protectionScale(.10),1.,1e-9);
  EXPECT_EQ(protectionScale(.2),1.);
}
TEST(ControlSafety,ActualLateralFeedbackHitsEvenWhenNominalStraightIsClear){
  const std::vector<ShieldPoint> obstacle{{0.,.14,.4}};
  const std::vector<ShieldSphere> current{{0.,0.,.4,.1}};
  const auto nominal=advanceBodyCommand({0,0,0},.15,0.,0.,.2);
  const auto corrected=advanceBodyCommand({0,0,0},0.,.15,0.,.2);
  EXPECT_GT(rawPreviewClearance(obstacle,current,{{nominal.x,nominal.y,.4,.1}},0),.03);
  EXPECT_LT(rawPreviewClearance(obstacle,current,{{corrected.x,corrected.y,.4,.1}},0),.03);
}
TEST(ControlSafety,ActualBodyCommandUsesMeasuredYawAndYawRate){
  const auto rotated=advanceBodyCommand({0,0,1.5707963267948966},.1,0.,0.,1.);
  EXPECT_NEAR(rotated.x,0.,1e-10);EXPECT_NEAR(rotated.y,.1,1e-10);
  const auto turning=advanceBodyCommand({0,0,0},1.,0.,1.,1.5707963267948966);
  EXPECT_NEAR(turning.x,1.,1e-10);EXPECT_NEAR(turning.y,1.,1e-10);
}
TEST(ControlSafety,ExactBroadphaseMatchesExhaustiveIncludingSignedDistances){
  std::mt19937 generator(73421);
  std::uniform_real_distribution<double> center(-2.,2.),point(-8.,8.),radius(.02,.4);
  for(int fixture=0;fixture<80;++fixture){
    std::vector<ShieldSphere> spheres;std::vector<ShieldPoint> points;
    for(int i=0;i<40;++i)spheres.push_back({center(generator),center(generator),center(generator),radius(generator)});
    for(int i=0;i<100;++i)points.push_back({point(generator),point(generator),point(generator)});
    if(fixture%2==0){const auto& s=spheres[fixture%40];points.push_back({s.x,s.y,s.z});}
    double exhaustive=std::numeric_limits<double>::infinity();
    for(const auto& p:points)for(const auto& s:spheres)exhaustive=std::min(exhaustive,surfaceDistance(p,s));
    const double optimized=rawPreviewClearance(points,{},spheres,-100.);
    EXPECT_NEAR(optimized,exhaustive,1e-12)<<"fixture="<<fixture;
    EXPECT_EQ(optimized<.03,exhaustive<.03);
    EXPECT_NEAR(protectionScale(optimized),protectionScale(exhaustive),1e-12);
  }
}
TEST(ControlSafety,ExactBroadphaseDoesNotPruneDeeperPenetrationInsideAabb){
  const std::vector<ShieldSphere> spheres{{0,0,1,.1},{1,0,1,.4}};
  const std::vector<ShieldPoint> points{{0,0,1},{1,0,1},{50,50,50}};
  EXPECT_NEAR(rawPreviewClearance(points,{},spheres,0.),-.4,1e-12);
  EXPECT_TRUE(std::isinf(rawPreviewClearance(points,{}, {},0.)));
}
TEST(ControlSafety,NonUniformTimeFromStartValidatesAndInterpolatesAccurately){
  go_planner_msgs::WholeBodyTraj t;t.header.frame_id="world";t.header.stamp=ros::Time(10);
  t.trajectory_id=2;t.dt=ros::Duration(.08);t.horizon_steps=25;t.points.resize(25);
  double cum_t=0.,x=0.;
  for(int i=0;i<25;++i){
    const double sdt=(i<10)?.08:.16;
    cum_t+=sdt;x+=.1*sdt;
    t.points[i].time_from_start=cum_t;t.points[i].x=x;t.points[i].vx=.1;
    t.points[i].q[0]=.2*cum_t;t.points[i].dq[0]=.2;
  }
  std::string reason;
  EXPECT_TRUE(validTrajectory(t,reason));
  EXPECT_NEAR(trajectoryDuration(t),3.20,1e-9);
  EXPECT_NEAR(trajectoryAt(t,0.04).x,0.004,1e-9);
  EXPECT_NEAR(trajectoryAt(t,0.80).x,0.080,1e-9);
  EXPECT_NEAR(trajectoryAt(t,1.60).x,0.160,1e-9);
  EXPECT_NEAR(trajectoryAt(t,2.40).q[0],0.480,1e-9);
  t.points[12].time_from_start=t.points[11].time_from_start;
  EXPECT_FALSE(validTrajectory(t,reason));
}
TEST(ControlSafety,StartupEscapeAllowsPullingAwayFromRestWithoutDeepening){
  // Grazing at 0.015 m from rest: pulling away to 0.025 m with no deepening -> allowed.
  EXPECT_TRUE(startupEscapeAllowed(true,0.015,0.014,0.025));
  // Moving deeper (min = 0.010 < 0.015 - 0.002) -> blocked.
  EXPECT_FALSE(startupEscapeAllowed(true,0.015,0.010,0.025));
  // Not improving enough (end = 0.017 <= 0.015 + 0.003) -> blocked.
  EXPECT_FALSE(startupEscapeAllowed(true,0.015,0.015,0.017));
  // Already moving (not from_rest) -> startup escape does not apply.
  EXPECT_FALSE(startupEscapeAllowed(false,0.015,0.015,0.025));
  // Slowdown arm-scale decoupling: preserves < 3 cm hard stop (0.0) and task15 coupled mode
  // (floor=0.0), boosts arm scale to >= 0.70 in [0.03, 0.10) m slowdown when preview allows,
  // and falls back to coupled base_scale when allow_arm_boost=false or startup_escape_mode=true.
  EXPECT_NEAR(slowdownArmScale(0.0,0.70,false,true),0.0,1e-9);
  EXPECT_NEAR(slowdownArmScale(0.35,0.70,false,true),0.70,1e-9);
  EXPECT_NEAR(slowdownArmScale(0.85,0.70,false,true),0.85,1e-9);
  EXPECT_NEAR(slowdownArmScale(1.0,0.70,false,true),1.0,1e-9);
  EXPECT_NEAR(slowdownArmScale(0.35,0.70,false,false),0.35,1e-9);
  EXPECT_NEAR(slowdownArmScale(0.35,0.70,true,true),0.35,1e-9);
  EXPECT_NEAR(slowdownArmScale(0.35,0.0,false,true),0.35,1e-9);
  // Continuation eligibility: preserves active escape while clearance holds/rises,
  // but immediately revokes eligibility if clearance degrades > 5 mm below floor.
  EXPECT_TRUE(startupEscapeEligible(true,false,0.015,0.0));
  EXPECT_TRUE(startupEscapeEligible(false,true,0.018,0.015));
  EXPECT_TRUE(startupEscapeEligible(false,true,0.012,0.015));
  EXPECT_FALSE(startupEscapeEligible(false,true,0.009,0.015));
  EXPECT_FALSE(startupEscapeEligible(false,false,0.015,0.0));
  EXPECT_FALSE(startupEscapeEligible(true,true,0.031,0.015));
}
TEST(ControlSafety,StartupEscapeWzFloorOvercomesWheelLegStiction){
  // In-place turn (|vx| < 0.03) with tiny scaled wz = -0.064 boosts to -0.18 rad/s.
  EXPECT_NEAR(applyStartupEscapeWzFloor(0.0,-0.064,0.18,0.50),-0.18,1e-9);
  EXPECT_NEAR(applyStartupEscapeWzFloor(0.005,0.05,0.18,0.50),0.18,1e-9);
  // Larger turn already above floor stays intact (clamped to max_wz).
  EXPECT_NEAR(applyStartupEscapeWzFloor(0.0,-0.32,0.18,0.50),-0.32,1e-9);
  EXPECT_NEAR(applyStartupEscapeWzFloor(0.0,0.80,0.18,0.50),0.50,1e-9);
  // Zero/sub-deadband wz (< 0.045 rad/s jitter) or translating escape (|vx| >= 0.015) is untouched.
  EXPECT_NEAR(applyStartupEscapeWzFloor(0.0,0.0,0.18,0.50),0.0,1e-9);
  EXPECT_NEAR(applyStartupEscapeWzFloor(0.0,0.005,0.18,0.50),0.005,1e-9);
  EXPECT_NEAR(applyStartupEscapeWzFloor(0.0,-0.030,0.18,0.50),-0.030,1e-9);
  EXPECT_NEAR(applyStartupEscapeWzFloor(0.02,-0.06,0.18,0.50),-0.06,1e-9);
}
int main(int argc,char** argv){testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
