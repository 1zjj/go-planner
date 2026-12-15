#include <gtest/gtest.h>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <random>
#include "go_planner_common/robot_kinematics.cuh"

TEST(PiperForwardKinematics, MatchesUrdfKdlAcrossRandomJointStates) {
  KDL::Tree tree;
  ASSERT_TRUE(kdl_parser::treeFromFile(GO_PLANNER_TEST_URDF, tree));
  KDL::Chain chain;
  ASSERT_TRUE(tree.getChain("base", "piper_link6", chain));
  KDL::ChainFkSolverPos_recursive solver(chain);
  std::mt19937_64 rng(20261211);
  std::uniform_real_distribution<double> d(-1.0,1.0);
  for (int sample=0;sample<1000;++sample) {
    double q[6];
    q[0]=d(rng)*2.0; q[1]=1.5+d(rng)*1.2; q[2]=-1.4+d(rng)*1.2;
    q[3]=d(rng)*1.2; q[4]=d(rng)*0.9; q[5]=d(rng)*1.5;
    go_planner_common::Transform3d links[7];
    go_planner_common::piper_fk_from_base(q,links);
    KDL::JntArray joints(6);
    for (int i=0;i<6;++i) joints(i)=q[i];
    KDL::Frame expected;
    ASSERT_EQ(0,solver.JntToCart(joints,expected));
    for (int r=0;r<3;++r) {
      EXPECT_NEAR(links[6].v[4*r+3],expected.p[r],1e-5);
      for (int c=0;c<3;++c)
        EXPECT_NEAR(links[6].v[4*r+c],expected.M(r,c),1e-5);
    }
  }
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
