/** @file test_waypoint_task.cpp
 * @brief Exercise route, flight lock and action ordering with a deterministic clock and no ROS.
 */
#include <gtest/gtest.h>

#include "onboard_control/waypoint_task.hpp"

namespace onboard_control
{
namespace
{
using namespace std::chrono_literals;

struct Point
{
  struct {double x{}, y{}, z{};} position;
  double yaw{};
  bool is_inspection{}, is_calibration{};
};

using Task = WaypointTask<Point>;
constexpr Task::Configuration straight{
  0, ReferenceGeneratorType::kTrapezoidalProfile, TrackingControllerType::kPositionPdDob};
constexpr Task::Configuration line{
  3, ReferenceGeneratorType::kJerkLimitedSCurve, TrackingControllerType::kTrajectoryPdDob};
const Task::Route route{{{1., 0., .2}}, {{2., 0., 1.}, .3, true, true}, {{3., 0., 10.}}};
}  // namespace

TEST(WaypointTask, TakeoffLockFollowsCancellationAndSurvivesArmedHandover)
{
  Task task;
  task.accept(straight, route, false);
  task.prepare_takeoff(line.strategy);
  task.release_if_disarmed(false);
  EXPECT_FALSE(task.locked());
  EXPECT_EQ(task.strategy(), line.strategy);
  task.lock_takeoff(line);
  task.release_if_disarmed(true);
  EXPECT_FALSE(task.change_locked(true, line));
  EXPECT_FALSE(task.change_locked(false, straight));
  EXPECT_TRUE(task.change_locked(true, {0, line.generator, line.tracking}));
  EXPECT_TRUE(task.change_locked(true, {3, straight.generator, line.tracking}));
  EXPECT_TRUE(task.change_locked(true, {3, line.generator, straight.tracking}));
  EXPECT_TRUE(task.change_locked(true, {3, line.generator, line.tracking, MotionGuardMode::kEnforce}));
  task.release_if_disarmed(false);
  EXPECT_FALSE(task.change_locked(true, straight));
}

TEST(WaypointTask, ReprojectionUsesUploadAndStopsAtFirstInvalidRemainingPoint)
{
  Task task;
  task.accept(straight, route, false);
  task.start(route);
  EXPECT_FALSE(task.previous());
  ASSERT_TRUE(task.advance());
  NavigationTransform frame;
  frame.translation = {4., 3., -.2};
  ASSERT_TRUE(task.reproject(frame));
  EXPECT_DOUBLE_EQ(task.previous()->position.z, 0.);  // The previous point is no longer a target.
  EXPECT_DOUBLE_EQ(task.current()->position.x, 6.);
  EXPECT_DOUBLE_EQ(task.next()->position.z, 9.8);
  frame.translation = {1., 1., 42.};
  EXPECT_FALSE(task.reproject(frame));
  EXPECT_DOUBLE_EQ(task.current()->position.x, 3.);
  EXPECT_DOUBLE_EQ(task.current()->position.z, 43.);
  EXPECT_DOUBLE_EQ(task.next()->position.z, 9.8);
  EXPECT_TRUE(task.current()->is_inspection && task.current()->is_calibration);
  ASSERT_TRUE(task.reproject(NavigationTransform{}));
  EXPECT_DOUBLE_EQ(task.current()->position.x, 2.);
  task.accept(straight, route, true);
  task.start(route);
  EXPECT_FALSE(task.has_map_source());
  EXPECT_TRUE(task.reproject(frame));
  EXPECT_DOUBLE_EQ(task.current()->position.x, 1.);
}

TEST(WaypointTask, StartGateCountsRetryEdgesAndCannotResumeALatchedFailure)
{
  Task task({.125, 2}, {.125, 2});
  task.accept(line, route, false);
  task.start(route);
  task.await_start();
  const Task::Time now{};
  EXPECT_TRUE(task.check_start(now, false, 0., .2).new_failure);
  EXPECT_FALSE(task.check_start(now + 124ms, true, .3, .2).new_failure);
  const auto failed = task.check_start(now + 125ms, true, .3, .2);
  EXPECT_EQ(failed.state, WaypointStartState::kAbnormal);
  EXPECT_TRUE(failed.new_failure);
  EXPECT_EQ(failed.failures, 2);
  EXPECT_EQ(task.check_start(now + 1s, true, .2, .2).state, WaypointStartState::kAbnormal);
  task.clear_failures();
  EXPECT_TRUE(task.start_pending());
  EXPECT_EQ(task.check_start(now + 2s, true, .2, .2).state, WaypointStartState::kReady);
  task.activate();
  EXPECT_FALSE(task.start_pending());
}

TEST(WaypointTask, MappedArrivalDefersAdvanceUntilAfterBothBusinessActions)
{
  Task task({.125, 2}, {.125, 2});
  task.accept(line, route, false);
  task.start(route);
  ASSERT_TRUE(task.advance());
  const Task::Time now{};
  const Eigen::Vector2d mapped{4., 1.};
  auto observe = [&](auto dt, double x, double speed, bool finished = true) {
      return task.check_arrival(now + dt, {x, 1., 1.}, {speed, 0., 0.}, finished,
        &mapped, {.5, .1, .125});
    };
  EXPECT_FALSE(observe(0ms, 4., .2, false).new_failure);
  EXPECT_FALSE(observe(1ms, 4.5, .2).new_failure);
  EXPECT_TRUE(observe(2ms, 4., .2).new_failure);
  EXPECT_EQ(task.arrival_failures(), 1);
  task.restart_arrival();
  EXPECT_EQ(task.arrival_failures(), 0);
  auto holding = observe(3ms, 4., .1);
  EXPECT_EQ(holding.state, WaypointArrivalState::kHolding);
  EXPECT_FALSE(holding.capture || holding.calibrate);
  auto reached = observe(128ms, 4., .1);
  EXPECT_TRUE(reached.capture && reached.calibrate);
  EXPECT_EQ(task.number(), 2U);
  ASSERT_TRUE(task.advance());
  EXPECT_FALSE(task.next());
  EXPECT_FALSE(task.advance());
  EXPECT_FALSE(task.current());  // The planner clears its path while the route is exhausted.
  task.retain_final_point();
  ASSERT_TRUE(task.current());
  EXPECT_EQ(task.displayed_number(), 3U);
  EXPECT_TRUE(task.locked());
}

TEST(WaypointTask, AMapLineMustMeetTheSameToleranceInBothProjections)
{
  Task task;
  task.accept(line, route, false);
  task.start(route);
  const Eigen::Vector2d live{1., 0.};
  const Eigen::Vector3d accepted{1., 0., .22};
  const auto measure = [&](double z) {
      return task.check_arrival({}, {1., 0., z}, Eigen::Vector3d::Zero(), true, &live,
        {.015, .1, 0.}, &accepted);
    };
  EXPECT_EQ(measure(.2).state, WaypointArrivalState::kApproaching);
  EXPECT_EQ(measure(.22).state, WaypointArrivalState::kApproaching);
  EXPECT_EQ(measure(.21).state, WaypointArrivalState::kReached);
}

TEST(WaypointTask, CancellationAndOtherInterruptionsKeepDistinctInternalProgress)
{
  for (auto exit : {TaskExit::kCancelled, TaskExit::kExternalMode, TaskExit::kFailed, TaskExit::kDisarmed}) {
    Task task;
    task.accept(line, route, false);
    task.start(route);
    ASSERT_TRUE(task.advance());
    if (exit == TaskExit::kCancelled || exit == TaskExit::kDisarmed) {task.discard_source();}
    task.interrupt(exit);
    task.reset_attempts();
    task.release_if_disarmed(exit != TaskExit::kDisarmed);
    EXPECT_FALSE(task.current());
    EXPECT_FALSE(task.has_map_source());
    EXPECT_EQ(task.displayed_number(), 0U);
    EXPECT_EQ(task.count(), 0U);
    EXPECT_EQ(task.index(), exit == TaskExit::kCancelled ? 0U : 1U);
    EXPECT_EQ(task.locked().has_value(), exit != TaskExit::kDisarmed);
  }
}
}  // namespace onboard_control
