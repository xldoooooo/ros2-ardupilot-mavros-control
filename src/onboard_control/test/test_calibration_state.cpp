/** @file test_calibration_state.cpp
 * @brief Exercise calibration events with explicit clocks and no node, executor or devices.
 */
#include <chrono>
#include <gtest/gtest.h>

#include "onboard_control/calibration_run.hpp"

namespace onboard_control
{
namespace
{
using namespace std::chrono_literals;
using Settlement = CalibrationRun::Settlement;
const CalibrationRun::Time t0{10s};

TEST(CalibrationRun, OwnerHeartbeatsAndStrictTimeouts)
{
  CalibrationRun run;
  run.begin(t0, {"service", "session", 4}, 8, 15, 1);
  EXPECT_FALSE(run.active());
  run.claim_sent();
  EXPECT_FALSE(run.owner_lost("other", t0 + 1s));
  EXPECT_FALSE(run.renewal_due(t0 + 2s));
  run.claimed(t0 + 2s, true);
  EXPECT_EQ(run.state().stage, CalibrationStage::kSearch);
  EXPECT_FALSE(run.owner_lost("", t0 + 2s));
  EXPECT_TRUE(run.owner_lost("", t0 + 2s + 1ns));
  EXPECT_FALSE(run.owner_lost(run.state().source, t0 + 3s));
  EXPECT_FALSE(run.renewal_due(t0 + 4s - 1ns));
  EXPECT_TRUE(run.renewal_due(t0 + 4s));
  run.renewal_sent(t0 + 4s);
  EXPECT_FALSE(run.renewal_due(t0 + 4s));
  EXPECT_FALSE(run.owner_lost("", t0 + 4s));
  EXPECT_FALSE(run.timed_out(t0 + 4s, 4.));
  EXPECT_TRUE(run.timed_out(t0 + 4s + 1ns, 4.));
}

TEST(CalibrationRun, FusedWindowIsTaskScopedAndStopRetainsRequestIdentity)
{
  CalibrationRun run;
  const auto & state = run.state();
  run.begin(t0, {"service", "session", 4}, 8, 15, 1);
  run.claim_sent();
  run.claimed(t0, false);
  EXPECT_EQ(state.stage, CalibrationStage::kPrepare);
  EXPECT_EQ(run.next_sequence(), 1U);
  run.clear_sent();
  EXPECT_FALSE(run.cleared(false, "service", 5));
  EXPECT_FALSE(run.cleared(true, "other", 5));
  EXPECT_EQ(state.stage, CalibrationStage::kClear);
  EXPECT_EQ(state.window_revision, 4U);
  ASSERT_TRUE(run.cleared(true, "service", 5));
  EXPECT_EQ(state.stage, CalibrationStage::kStart);
  EXPECT_EQ(state.window_revision, 5U);
  EXPECT_EQ(run.next_sequence(), 2U);
  run.started("job-1");
  EXPECT_TRUE(run.tracks("job-1"));
  EXPECT_FALSE(run.tracks("job-2"));
  run.observe_application(false, 8);
  EXPECT_FALSE(state.follow_fusion);
  run.observe_application(false, 9);
  run.observe_application(false, 8);
  EXPECT_TRUE(state.follow_fusion);
  run.applied(40);
  EXPECT_FALSE(run.continues(true));
  EXPECT_EQ(run.settle(t0 + 1s, true, {0., 0.}, 0., false, 0., 6), Settlement::Complete);
  run.stop();
  EXPECT_FALSE(run.active());
  EXPECT_FALSE(run.tracks("job-1"));
  EXPECT_FALSE(state.follow_fusion);
  EXPECT_EQ(state.job, "job-1");
  EXPECT_EQ(state.source, "onboard-calibration-15");
  EXPECT_EQ(run.next_sequence(), 3U);
  EXPECT_TRUE(run.continues(true));
  EXPECT_FALSE(run.continues(false));
  EXPECT_TRUE(run.matches_previous("service", "session", 6, true, false));
  EXPECT_FALSE(run.matches_previous("other", "session", 6, true, false));
  EXPECT_FALSE(run.matches_previous("service", "other", 6, true, false));
  EXPECT_FALSE(run.matches_previous("service", "session", 5, true, false));
  EXPECT_FALSE(run.matches_previous("service", "session", 6, false, false));
  EXPECT_FALSE(run.matches_previous("service", "session", 6, true, true));
  run.begin_task();
  EXPECT_FALSE(run.continues(true));
  run.begin(t0 + 2s, {"service", "session", 6}, 9, 100, 1);
  EXPECT_TRUE(state.job.empty());
  EXPECT_EQ(state.application_stamp, 0);
  EXPECT_EQ(run.next_sequence(), 4U);
}

TEST(CalibrationRun, FusionDwellRestartsOnLossOrExcessReferenceMotion)
{
  CalibrationRun run;
  run.begin(t0, {"service", "session", 4}, 8, 15, 1);
  run.claim_sent();
  run.claimed(t0, false);
  run.clear_sent();
  ASSERT_TRUE(run.cleared(true, "service", 5));
  run.started("job");
  run.observe_application(true, 8);
  EXPECT_TRUE(run.state().follow_fusion);
  run.applied(20);
  const auto settle = [&](auto dt, bool fused, double x) {
      return run.settle(t0 + dt, fused, {x, 0.}, 1., true, .125, 6);
    };
  EXPECT_EQ(settle(1s, true, 1.), Settlement::Waiting);
  EXPECT_EQ(settle(2s, false, 1.), Settlement::Waiting);
  EXPECT_EQ(run.state().stable_since, CalibrationRun::Time{});
  EXPECT_EQ(settle(3s, true, 1.), Settlement::Waiting);
  EXPECT_EQ(settle(4s - 1ns, true, 2.), Settlement::Waiting);
  EXPECT_EQ(settle(4s, true, 2.), Settlement::Settling);
  EXPECT_EQ(run.state().stable_since, CalibrationRun::Time{});
  EXPECT_FALSE(run.continues(true));
  EXPECT_EQ(settle(5s, true, 2.), Settlement::Waiting);
  EXPECT_EQ(settle(6s, true, 2.125), Settlement::Complete);
  EXPECT_TRUE(run.continues(true));
}

TEST(CalibrationRun, SimulatedArrivalKeepsFiveSecondBoundaryWithoutSavingAWindow)
{
  CalibrationRun run;
  run.simulate(t0);
  EXPECT_FALSE(run.finish_simulation(t0 + 5s - 1ns));
  EXPECT_TRUE(run.active());
  EXPECT_TRUE(run.finish_simulation(t0 + 5s));
  EXPECT_FALSE(run.active());
  EXPECT_FALSE(run.continues(true));
}
}  // namespace
}  // namespace onboard_control
