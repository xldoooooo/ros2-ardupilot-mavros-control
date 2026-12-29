/** @file test_reference_state.cpp
 * @brief Exercise target ownership at flight-mode boundaries without a ROS executor.
 */
#include <gtest/gtest.h>

#include <cmath>
#include "onboard_control/reference_state.hpp"

namespace onboard_control
{
TEST(ReferenceState, MotionAccumulatesBeforeSaturationAndBoundsEachIntegratedTarget)
{
  ReferenceState state;
  const double pi = std::acos(-1.);
  const Eigen::Vector3d measured(1., 2., .15);
  state.hover_at(measured, pi);
  state.add_motion({1., 1., -.5}, .5, 2.5, 1., 1.);
  state.add_motion({2., 3., -1.}, .75, 2.5, 1., 1.);
  EXPECT_EQ(state.current().velocity, Eigen::Vector3d(1.5, 2., -1.));
  EXPECT_DOUBLE_EQ(state.yaw_rate(), 1.);
  state.integrate_motion(measured, .25, .25, .1);
  EXPECT_DOUBLE_EQ(state.current().position.x(), 1.15);
  EXPECT_DOUBLE_EQ(state.current().position.y(), 2.2);
  EXPECT_DOUBLE_EQ(state.current().position.z(), .1);
  EXPECT_DOUBLE_EQ(state.current().yaw, -pi + .25);
  EXPECT_DOUBLE_EQ(normalize_angle(pi), pi);
  EXPECT_DOUBLE_EQ(normalize_angle(-pi), -pi);
}

TEST(ReferenceState, HoverTakeoffAndCalibrationKeepDifferentPartsOfTheTarget)
{
  ReferenceState state;
  state.add_motion({1., 2., 3.}, 1., 3., 3., 1.);
  state.hover_at({2., -1., .3}, .4);
  state.retain_takeoff_height(.8);
  EXPECT_EQ(state.current().position, Eigen::Vector3d(2., -1., .8));
  EXPECT_DOUBLE_EQ(state.current().yaw, .4);
  EXPECT_TRUE(state.current().velocity.isZero());
  EXPECT_DOUBLE_EQ(state.yaw_rate(), 0.);
  state.add_motion({1., 2., 3.}, 1., 3., 3., 1.);
  state.follow_calibration({4., 5.}, -.2);
  EXPECT_EQ(state.current().position, Eigen::Vector3d(4., 5., .8));
  EXPECT_DOUBLE_EQ(state.current().yaw, -.2);
  EXPECT_TRUE(state.current().velocity.isZero());
  EXPECT_DOUBLE_EQ(state.yaw_rate(), 0.);
}

TEST(ReferenceState, SearchAndBrakingCarryTurnRateUntilAnExplicitHold)
{
  ReferenceState state;
  GeneratedReference sample;
  sample.yaw_rate = .2;
  state.sample(sample);
  sample.yaw_rate = -.6;
  sample.control.position = {1., 2., 3.};
  sample.control.velocity = {4., 5., 6.};
  sample.control.acceleration = {7., 8., 9.};
  sample.control.yaw = .7;
  state.follow_search(sample);
  EXPECT_EQ(state.current().velocity, sample.control.velocity);
  EXPECT_DOUBLE_EQ(state.yaw_rate(), .2);
  state.stop_translation();
  EXPECT_EQ(state.current().position, sample.control.position);
  EXPECT_TRUE(state.current().velocity.isZero());
  EXPECT_TRUE(state.current().acceleration.isZero());
  EXPECT_DOUBLE_EQ(state.yaw_rate(), .2);
  state.follow_brake(sample.control);
  EXPECT_DOUBLE_EQ(state.yaw_rate(), .2);
  state.hold_translation_at({-1., -2., -3.});
  EXPECT_EQ(state.current().position, Eigen::Vector3d(-1., -2., -3.));
  EXPECT_DOUBLE_EQ(state.current().yaw, .7);
  EXPECT_DOUBLE_EQ(state.yaw_rate(), .2);
  state.begin_braking(sample.control, {-1., -2., -3.});
  EXPECT_EQ(state.current().velocity, sample.control.velocity);
  EXPECT_EQ(state.current().acceleration, Eigen::Vector3d(-1., -2., -3.));
  EXPECT_DOUBLE_EQ(state.yaw_rate(), 0.);
  state.sample(sample);
  state.hold_target();
  EXPECT_EQ(state.current().position, sample.control.position);
  EXPECT_DOUBLE_EQ(state.current().yaw, .7);
  EXPECT_TRUE(state.current().velocity.isZero());
  EXPECT_TRUE(state.current().acceleration.isZero());
  EXPECT_DOUBLE_EQ(state.yaw_rate(), 0.);
}

TEST(ReferenceState, LineCorrectionCommitsOnlyHorizontalComponents)
{
  ReferenceState state;
  GeneratedReference sample;
  sample.control.position.z() = 3.;
  sample.control.velocity.z() = 6.;
  sample.control.acceleration.z() = 9.;
  sample.control.yaw = .7;
  sample.yaw_rate = .8;
  state.sample(sample);
  ControlReference candidate;
  candidate.position = {1., 2., 100.};
  candidate.velocity = {4., 5., 100.};
  candidate.acceleration = {7., 8., 100.};
  candidate.yaw = -.7;
  state.apply_line_correction(candidate);
  EXPECT_EQ(state.current().position, Eigen::Vector3d(1., 2., 3.));
  EXPECT_EQ(state.current().velocity, Eigen::Vector3d(4., 5., 6.));
  EXPECT_EQ(state.current().acceleration, Eigen::Vector3d(7., 8., 9.));
  EXPECT_DOUBLE_EQ(state.current().yaw, .7);
  EXPECT_DOUBLE_EQ(state.yaw_rate(), .8);
}

TEST(ReferenceState, PlannerAndMapJoinLimitAgainstThePreviousTick)
{
  ReferenceState state;
  state.hover_at(Eigen::Vector3d::Zero(), .25);
  ControlReference polynomial;
  polynomial.position = {1., 2., 3.};
  polynomial.yaw = -1.;
  EXPECT_FALSE(state.follow_planner(polynomial, 1., .04, .5));
  EXPECT_EQ(state.current().position, polynomial.position);
  EXPECT_DOUBLE_EQ(state.current().yaw, .27);
  EXPECT_DOUBLE_EQ(state.yaw_rate(), .5);
  const double previous = state.current().yaw;
  GeneratedReference sample;
  sample.control.yaw = .26;
  sample.yaw_rate = 1.;
  state.sample(sample);
  EXPECT_TRUE(state.limit_waypoint_yaw(previous, .04, .5));
  EXPECT_DOUBLE_EQ(state.current().yaw, .26);
  EXPECT_DOUBLE_EQ(state.yaw_rate(), (.26 - previous) / .04);
}
}  // namespace onboard_control
