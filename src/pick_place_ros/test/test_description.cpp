// The robot model that RViz shows and the kinematics that plan the motions must be the same arm.
#include <gtest/gtest.h>

#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <random>

#include "pick_place_ros/conversions.hpp"
#include "urdf/model.h"

using namespace pick_place;

TEST(Description, ForwardKinematicsAgree) {
  KDL::Tree tree;
  ASSERT_TRUE(kdl_parser::treeFromFile(URDF_FILE, tree));
  KDL::Chain chain;
  ASSERT_TRUE(tree.getChain("base_link", "tool", chain));
  ASSERT_EQ(chain.getNrOfJoints(), static_cast<unsigned>(kJoints));
  KDL::ChainFkSolverPos_recursive solver(chain);
  const Arm arm;
  std::mt19937 rng(1);
  for (int i = 0; i < 200; ++i) {
    Joints q;
    KDL::JntArray kq(kJoints);
    for (int j = 0; j < kJoints; ++j)
      kq(j) = q[j] = std::uniform_real_distribution<double>(arm.lower[j], arm.upper[j])(rng);
    KDL::Frame f;
    ASSERT_GE(solver.JntToCart(kq, f), 0);
    const Pose p = arm.forward(q);
    EXPECT_LT((p.p - Vec3{f.p.x(), f.p.y(), f.p.z()}).norm(), 1e-9);
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) EXPECT_NEAR(p.r(r, c), f.M(r, c), 1e-9);
  }
}

TEST(Description, LimitsAgree) {
  urdf::Model model;
  ASSERT_TRUE(model.initFile(URDF_FILE));
  const Arm arm;
  for (int j = 0; j < kJoints; ++j) {
    const auto joint = model.getJoint(joint_names()[j]);
    ASSERT_TRUE(joint);
    EXPECT_DOUBLE_EQ(joint->limits->lower, arm.lower[j]);
    EXPECT_DOUBLE_EQ(joint->limits->upper, arm.upper[j]);
    EXPECT_DOUBLE_EQ(joint->limits->velocity, arm.max_velocity[j]);
  }
}

TEST(Conversions, TrajectoryAndPartSurviveTheRoundTrip) {
  const Arm arm;
  const Trajectory t = time_path(arm, {{}, {0.5, -0.4, 0.3, 0.2, -0.1, 1.0}});
  const Trajectory back = from_msg(to_msg(t));
  ASSERT_EQ(back.size(), t.size());
  for (size_t i = 0; i < t.size(); ++i) {
    EXPECT_NEAR(back[i].time, t[i].time, 1e-8);
    EXPECT_EQ(back[i].position, t[i].position);
  }
  const Part part{4, {0.1, -0.2, 0.03}, -2.5, {0.03, 0.02, 0.01}};
  const Part p = from_msg(to_msg(part));
  EXPECT_EQ(p.id, 4);
  EXPECT_NEAR(p.yaw, part.yaw, 1e-12);
}

TEST(Conversions, BadTrajectoriesAreRefused) {
  auto m = to_msg(time_path(Arm{}, {{}, {0.5, 0, 0, 0, 0, 0}}));
  auto swapped = m;
  swapped.points[1].time_from_start = swapped.points[0].time_from_start;
  EXPECT_THROW(from_msg(swapped), std::invalid_argument);
  m.joint_names[2] = "other";
  EXPECT_THROW(from_msg(m), std::invalid_argument);
}
