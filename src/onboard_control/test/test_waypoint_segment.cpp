/** @file test_waypoint_segment.cpp
 * @brief Pin generation, permission-gated map joins and completion to deterministic ticks.
 */
#include <gtest/gtest.h>

#include "onboard_control/tag_search.hpp"
#include "onboard_control/waypoint_segment.hpp"

namespace onboard_control
{
namespace
{
using namespace std::chrono_literals;
using Method = ReferenceGeneratorType;
using Phase = ReferencePhase;
using Goal = WaypointSegment::Goal;
const Goal initial{{1., 0., 1.}, 0.};
constexpr WaypointSegment::RetargetLimits limits{.125, .25, .5};

/** Start a profile at the same boundary used after committing its initial sample. */
WaypointSegment begin(Method method)
{
  WaypointSegment segment;
  segment.select(method);
  segment.prepare(ReferenceGeneratorParameters{});
  segment.anchor(initial);
  const auto sample = segment.initial_sample({0., 0., 1.}, 0.);
  segment.started(2, sample);
  return segment;
}
}  // namespace

TEST(WaypointSegment, ProfileLifetimeIsSeparateFromPointSelectionAndFinalHold)
{
  auto segment = begin(Method::kJerkLimitedSCurve);
  EXPECT_TRUE(segment.has_profile());
  EXPECT_FALSE(segment.needs_start(2));
  EXPECT_TRUE(segment.needs_start(3));
  EXPECT_EQ(tag::Search::motion_method(segment.method()), Method::kJerkLimitedSCurve);
  segment.next_point();
  EXPECT_TRUE(segment.needs_start(2));
  segment.anchor(initial);
  const auto sample = segment.initial_sample(initial.position, initial.yaw);
  segment.started(3, sample);
  segment.hold_final_point();
  EXPECT_EQ(segment.phase(), Phase::kComplete);
  EXPECT_TRUE(segment.initialized());
  segment.clear_join();
  segment.revoke_line_check();
  segment.release_profile();
  EXPECT_FALSE(segment.has_profile());
  EXPECT_FALSE(segment.initialized());
  EXPECT_EQ(segment.method(), Method::kJerkLimitedSCurve);
  segment.retire();
  EXPECT_TRUE(segment.step());
  EXPECT_EQ(tag::Search::motion_method(segment.method()), Method::kTrapezoidalProfile);
  EXPECT_EQ(segment.phase(), Phase::kIdle);
}

TEST(WaypointSegment, RetargetUsesStrictMotionAndInclusiveTimeAcrossPoints)
{
  auto segment = begin(Method::kStepPosition);
  const auto now = WaypointSegment::Time{} + 1s;
  EXPECT_FALSE(segment.accept_retarget(now, {{1.125, 0., 1.}, .25}, limits));
  EXPECT_TRUE(segment.accept_retarget(now, {{1.25, 0., 1.}, .25}, limits));
  EXPECT_FALSE(segment.accept_retarget(now + 499ms, {{1.5, 0., 1.}, .25}, limits));
  EXPECT_TRUE(segment.retarget_pending());
  EXPECT_DOUBLE_EQ(segment.accepted_goal().position.x(), 1.25);
  EXPECT_TRUE(segment.accept_retarget(now + 500ms, {{1.5, 0., 1.}, .25}, limits));
  EXPECT_FALSE(segment.retarget_pending());
  EXPECT_DOUBLE_EQ(segment.accepted_goal().position.x(), 1.5);
  segment.next_point();
  segment.anchor(initial);
  segment.started(3, segment.initial_sample(initial.position, initial.yaw));
  EXPECT_FALSE(segment.accept_retarget(now + 999ms, {initial.position, .5}, limits));
  EXPECT_TRUE(segment.retarget_pending());
  EXPECT_FALSE(segment.accept_retarget(now + 999ms, initial, limits));
  EXPECT_FALSE(segment.retarget_pending());  // A withdrawn projection does not leave a stale wait.
  EXPECT_TRUE(segment.accept_retarget(now + 1s, {initial.position, .5}, limits));
  EXPECT_FALSE(segment.accept_retarget(now + 2s, {initial.position, .5 + 2. * std::acos(-1.)}, limits));
}

TEST(WaypointSegment, MovingCorrectionsJoinOnlyAfterClearanceAndKeepTheOriginalBaseline)
{
  auto segment = begin(Method::kStepPosition);
  const Goal first{{1., .25, 1.}, .125}, second{{1., .5, 1.}, .25};
  segment.await_line_check();
  EXPECT_EQ(segment.advance(.125).control.position, initial.position);
  EXPECT_TRUE(segment.line_check_pending());
  segment.line_cleared(first, .5);
  EXPECT_FALSE(segment.line_check_pending());
  const auto moving = segment.advance(.25);
  EXPECT_FALSE(moving.finished);
  EXPECT_DOUBLE_EQ(moving.control.position.y(), .125);
  EXPECT_GT(moving.control.velocity.y(), 0.);
  segment.join_target(second, .5);
  const auto resumed = segment.advance(0.);
  EXPECT_EQ(resumed.control.position, moving.control.position);
  EXPECT_EQ(resumed.control.velocity, moving.control.velocity);
  EXPECT_EQ(resumed.control.acceleration, moving.control.acceleration);
  const auto settled = segment.advance(.5);
  EXPECT_TRUE(settled.finished);
  EXPECT_EQ(settled.control.position, second.position);
  EXPECT_DOUBLE_EQ(settled.control.yaw, second.yaw);
}

TEST(WaypointSegment, RestartResetsProfileAtMeasuredStopAndRebasesTheNextJoin)
{
  auto segment = begin(Method::kTrapezoidalProfile);
  segment.await_line_check();
  segment.wait_for_plan();
  segment.replace_profile(ReferenceGeneratorParameters{});
  EXPECT_FALSE(segment.needs_start(2));
  EXPECT_EQ(segment.phase(), Phase::kIdle);
  const Goal stopped{{1., .25, 1.}, .125};
  segment.resume_line(stopped.position, stopped.yaw, stopped);
  EXPECT_FALSE(segment.line_check_pending());
  EXPECT_EQ(segment.advance(0.).control.position, stopped.position);
  segment.join_target({initial.position, 0.}, .25);
  const auto returned = segment.advance(.25);
  EXPECT_EQ(returned.control.position, initial.position);
  EXPECT_DOUBLE_EQ(returned.control.yaw, 0.);
  segment.calibration_finished();
  EXPECT_FALSE(segment.initialized());
  EXPECT_TRUE(segment.has_profile());
  segment.anchor(initial);
  EXPECT_EQ(segment.initial_sample(stopped.position, stopped.yaw).control.position, stopped.position);
}

TEST(WaypointSegment, LineAndYawCanBothPostponeACompletedGenerator)
{
  auto segment = begin(Method::kStepPosition);
  GeneratedReference sample;
  sample.phase = Phase::kComplete;
  EXPECT_FALSE(segment.sampled(sample));
  EXPECT_EQ(segment.phase(), Phase::kComplete);  // Still observable before the ordinary line guard.
  EXPECT_FALSE(segment.finish_tick(false, true));
  EXPECT_EQ(segment.phase(), Phase::kCruising);
  segment.sampled_checked_line(sample);
  EXPECT_EQ(segment.phase(), Phase::kCruising);
  sample.finished = true;
  segment.sampled_checked_line(sample);
  EXPECT_FALSE(segment.finish_tick(true, false));
  EXPECT_EQ(segment.phase(), Phase::kCruising);
  segment.sampled_planner(false, true);
  EXPECT_EQ(segment.phase(), Phase::kCruising);
  segment.sampled_planner(true, false);
  EXPECT_EQ(segment.phase(), Phase::kCruising);
  segment.sampled_planner(true, true);
  EXPECT_TRUE(segment.finish_tick(true, true));
  EXPECT_EQ(segment.phase(), Phase::kComplete);
}
}  // namespace onboard_control
