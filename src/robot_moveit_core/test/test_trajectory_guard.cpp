#include <cmath>
#include <limits>
#include <gtest/gtest.h>
#include "robot_moveit_core/trajectory_guard.hpp"

using robot_moveit_core::checkTrajectory;
using robot_moveit_core::MotionLimits;

static trajectory_msgs::msg::JointTrajectory path(const std::vector<double> & positions)
{
  trajectory_msgs::msg::JointTrajectory result;
  result.joint_names = {"joint"};
  for (std::size_t i = 0; i < positions.size(); ++i) {
    trajectory_msgs::msg::JointTrajectoryPoint p;
    p.positions = {positions[i]};
    p.time_from_start.sec = static_cast<int>(i);
    result.points.push_back(p);
  }
  return result;
}

TEST(TrajectoryGuard, AcceptsSmallContinuousPath)
{
  EXPECT_TRUE(checkTrajectory(path({0, 0.05, 0.10}), {"joint"}, {0}, MotionLimits{}).ok);
}
TEST(TrajectoryGuard, RejectsJumpIncludingInitialState)
{
  EXPECT_FALSE(checkTrajectory(path({0, 0.4}), {"joint"}, {0}, MotionLimits{}).ok);
  EXPECT_FALSE(checkTrajectory(path({1, 1.05}), {"joint"}, {0}, MotionLimits{}).ok);
  EXPECT_FALSE(checkTrajectory(path({3.13, -3.13}), {"joint"}, {3.13}, MotionLimits{}).ok);
}
TEST(TrajectoryGuard, RejectsGradualDetourAndOscillation)
{
  std::vector<double> detour, oscillation;
  for (int i = 0; i < 15; ++i) {
    detour.push_back(i * 0.09);
    oscillation.push_back((i % 2) * 0.1);
  }
  EXPECT_FALSE(checkTrajectory(path(detour), {"joint"}, {0}, MotionLimits{}).ok);
  EXPECT_FALSE(checkTrajectory(path(oscillation), {"joint"}, {0}, MotionLimits{}).ok);
}
TEST(TrajectoryGuard, RejectsMalformedAndNonfiniteData)
{
  EXPECT_FALSE(checkTrajectory(path({}), {"joint"}, {0}, MotionLimits{}).ok);
  EXPECT_FALSE(checkTrajectory(path({0}), {"joint"}, {0}, MotionLimits{}).ok);
  EXPECT_FALSE(checkTrajectory(path({0, NAN}), {"joint"}, {0}, MotionLimits{}).ok);
  EXPECT_FALSE(checkTrajectory(path({0, 0.1}), {"other"}, {0}, MotionLimits{}).ok);
  auto p = path({0, 0.1});
  p.points[1].time_from_start.sec = 0;
  EXPECT_FALSE(checkTrajectory(p, {"joint"}, {0}, MotionLimits{}).ok);
  p = path({0, 0.1});
  p.points[1].positions.clear();
  EXPECT_FALSE(checkTrajectory(p, {"joint"}, {0}, MotionLimits{}).ok);
}
TEST(TrajectoryGuard, HandlesJointOrder)
{
  auto p = path({0, 0.1});
  p.joint_names = {"b", "a"};
  p.points[0].positions = {0.2, 0};
  p.points[1].positions = {0.3, 0.1};
  EXPECT_TRUE(checkTrajectory(p, {"a", "b"}, {0, 0.2}, MotionLimits{}).ok);
  p.joint_names = {"a", "a"};
  EXPECT_FALSE(checkTrajectory(p, {"a", "b"}, {0, 0.2}, MotionLimits{}).ok);
}

TEST(TrajectoryGuard, RejectsInvalidLimits)
{
  MotionLimits limits;
  limits.max_step = NAN;
  EXPECT_FALSE(checkTrajectory(path({0, 0.1}), {"joint"}, {0}, limits).ok);
  limits = MotionLimits{};
  limits.max_excursion = -1;
  EXPECT_FALSE(checkTrajectory(path({0, 0.1}), {"joint"}, {0}, limits).ok);
}

TEST(TrajectoryGuard, SingleJointRejectsReversalAndOvershoot)
{
  MotionLimits limits;
  limits.max_step = 0.1;
  limits.max_excursion = 0.05 + 1e-4;
  limits.max_travel = 0.05 + 1e-4;
  EXPECT_TRUE(checkTrajectory(path({0, 0.025, 0.05}), {"joint"}, {0}, limits).ok);
  EXPECT_TRUE(checkTrajectory(path({0, -0.025, -0.05}), {"joint"}, {0}, limits).ok);
  EXPECT_FALSE(checkTrajectory(path({0, -0.01, 0.05}), {"joint"}, {0}, limits).ok);
  EXPECT_FALSE(checkTrajectory(path({0, 0.06, 0.05}), {"joint"}, {0}, limits).ok);
}
