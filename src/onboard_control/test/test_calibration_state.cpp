/** @file test_calibration_state.cpp
 * @brief Exercise calibration events with explicit clocks and no node, executor or devices.
 */
#include <chrono>
#include <cmath>
#include <limits>
#include <gtest/gtest.h>
#include <rclcpp/time.hpp>

#include "onboard_control/calibration_run.hpp"
#include "onboard_control/calibration_evidence.hpp"
#include "onboard_control/calibration_hold.hpp"

namespace onboard_control
{
namespace
{
using namespace std::chrono_literals;
using Settlement = CalibrationRun::Settlement;
using Fusion = CalibrationRun::Fusion;
// A nonzero steady time distinguishes a live transaction from an unset timestamp.
const CalibrationRun::Time t0{10s};

/** Start all four callbacks together unless the test supplies a specific delivery order. */
Fusion simultaneous(CalibrationRun::Time entered, CalibrationRun::SourceStamps sources = {})
{
  return {{entered, entered, entered, entered}, sources};
}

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
  run.applied(t0, 40, 9, 6);
  EXPECT_FALSE(run.continues(true));
  EXPECT_EQ(run.settle(t0 + 1s, simultaneous(t0 + 1ns), {0., 0.}, 0., false, 0.), Settlement::Complete);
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
  run.applied(t0, 20, 9, 6);
  const auto settle = [&](auto dt, bool fused, double x) {
      const auto evidence = fused ? std::optional{simultaneous(t0 + dt)} : std::nullopt;
      return run.settle(t0 + dt, evidence, {x, 0.}, 1., true, .125);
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

TEST(CalibrationEvidence, ClaimAndReleaseRequireFreshMatchingIdentities)
{
  CalibrationEvidence evidence;
  CalibrationEvidence::Status status;
  CalibrationEvidence::Extnav extnav;
  status.service_available = true;
  status.service_instance_id = "service";
  status.tag_search_protocol = 1;
  evidence.observe(status);
  const auto & samples = evidence.samples();
  const auto heartbeat = samples.status_time;
  EXPECT_TRUE(evidence.available(heartbeat + 3s));
  EXPECT_FALSE(evidence.available(heartbeat + 3s + 1ns));
  EXPECT_FALSE(evidence.can_claim(heartbeat, false, 1));
  extnav.service_available = extnav.odin_available = true;
  extnav.odin_session_id = "session";
  evidence.observe(extnav);
  EXPECT_TRUE(evidence.can_claim(heartbeat + 3s, true, 1));
  EXPECT_FALSE(evidence.can_claim(heartbeat + 3s, true, 2));
  EXPECT_FALSE(evidence.current(heartbeat + 3s + 1ns));
  CalibrationRun run;
  run.begin(t0, {"service", "session", 1}, 4, 15, 1);
  EXPECT_TRUE(evidence.same_session(run.state()));
  extnav.odin_session_id = "another";
  evidence.observe(extnav);
  EXPECT_FALSE(evidence.same_session(run.state()));
  run.started("job");
  status.resources_released = true;
  status.job_id = "job";
  status.automatic_owner_releasing = true;
  evidence.observe(status);
  EXPECT_FALSE(evidence.released(run.state(), samples.status_time - 1ns));
  status.automatic_owner_releasing = false;
  evidence.observe(status);
  EXPECT_FALSE(evidence.released(run.state(), samples.status_time));
  EXPECT_TRUE(evidence.released(run.state(), samples.status_time - 1ns));
  status.job_id = "other";
  evidence.observe(status);
  EXPECT_FALSE(evidence.released(run.state(), samples.status_time - 1ns));
}

TEST(CalibrationEvidence, FrozenJobRequiresServiceAndFinalBridgeAgreement)
{
  CalibrationEvidence evidence;
  CalibrationEvidence::Status status;
  CalibrationEvidence::Extnav extnav;
  CalibrationRun run;
  run.begin(t0, {"service", "session", 1}, 4, 15, 1);
  run.started("job");
  status.job_id = "job";
  status.state = status.STATE_SUCCEEDED;
  status.application_state = status.APPLICATION_APPLIED_ACK;
  status.resources_released = status.window_saved = status.extnav_applied = true;
  status.extnav_revision = 5;
  extnav.correction_valid = extnav.final_sample_available = extnav.final_sample_correction_valid = true;
  extnav.applied_job_id = status.job_id;
  extnav.revision = extnav.final_sample_revision = status.extnav_revision;
  extnav.final_sample_odin_session_id = "session";
  evidence.observe(status);
  EXPECT_FALSE(evidence.applied(run.state()));
  evidence.observe(extnav);
  ASSERT_TRUE(evidence.applied(run.state()));
  status.application_state = status.APPLICATION_APPLIED_STATUS;
  evidence.observe(status);
  EXPECT_TRUE(evidence.applied(run.state()));
  for (auto * field : {&status.job_source_id, &status.service_odin_session_id,
      &status.window_odin_session_id, &status.odin_session_id})
  {
    *field = "unrelated";
    evidence.observe(status);
    EXPECT_FALSE(evidence.applied(run.state()));
    field->clear();
  }
  for (auto flag : {&status.resources_released, &status.window_saved, &status.extnav_applied,
      &extnav.correction_valid, &extnav.final_sample_available, &extnav.final_sample_correction_valid})
  {
    *flag = false;
    evidence.observe(status);
    evidence.observe(extnav);
    EXPECT_FALSE(evidence.applied(run.state()));
    *flag = true;
  }
  // Matching the current bridge is insufficient if no newer revision was applied.
  extnav.revision = extnav.final_sample_revision = status.extnav_revision = 4;
  evidence.observe(status);
  evidence.observe(extnav);
  EXPECT_FALSE(evidence.applied(run.state()));
}

/** A single mismatched status between ticks cannot leave a running dwell or replace its window. */
TEST(CalibrationEvidence, OneInterruptedApplicationRequiresANewDwell)
{
  CalibrationRun run;
  run.begin(t0, {"service", "session", 4}, 8, 15, 1);
  run.started("job");
  run.applied(t0 + 1s, 100, 9, 5);
  const auto settle = [&run](auto dt) {
      return run.settle(t0 + dt, simultaneous(t0 + dt), {0., 0.}, 1., false, 0.);
    };
  EXPECT_EQ(settle(2s), Settlement::Waiting);
  run.interrupt_fusion();
  EXPECT_EQ(settle(4s), Settlement::Waiting);
  EXPECT_EQ(run.state().stable_since, CalibrationRun::Time{});
  EXPECT_EQ(run.state().applied_revision, 9U);
  EXPECT_EQ(run.state().window_revision, 5U);
  run.applied(t0 + 4s, 200, 9, 5);
  EXPECT_EQ(settle(5s), Settlement::Waiting);
  EXPECT_EQ(settle(6s - 1ns), Settlement::Waiting);
  EXPECT_EQ(run.settle(t0 + 6s, simultaneous(t0 + 6s - 1ns), {0., 0.}, 1., false, 0.), Settlement::Waiting);
  EXPECT_EQ(settle(6s), Settlement::Complete);
}

/** A clock 400 ms ahead can prove 300 ms of progress only after another full 300 ms. */
TEST(CalibrationRun, SourceSpanExcludesInitialClockOffset)
{
  CalibrationRun run;
  run.begin(t0, {"service", "session", 4}, 8, 15, 1);
  run.started("job");
  run.applied(t0, 1, 9, 5);
  auto observation = simultaneous(t0 + 1s, {1'400'000'000, 0, 1'000'000'000, 1'000'000'000});
  const auto settle = [&]() {
      return run.settle(observation.entered[0], observation, {0., 0.}, .3, false, 0.);
    };
  EXPECT_EQ(settle(), Settlement::Waiting);
  observation.entered.fill(t0 + 1300ms);
  observation.source_ns = {1'699'999'999, 0, 1'300'000'000, 1'300'000'000};
  EXPECT_EQ(settle(), Settlement::Waiting);
  observation.source_ns[0] += 1;
  EXPECT_EQ(settle(), Settlement::Complete);
}

/** A clock step after a good first frame cannot pay for a subsequent slow source. */
TEST(CalibrationRun, LeadingStepCannotCoverLaterBacklog)
{
  CalibrationRun run;
  run.begin(t0, {"service", "session", 4}, 8, 15, 1);
  run.started("job");
  run.applied(t0, 1, 9, 5);
  const auto settle = [&](int tick, std::int64_t velocity_stamp) {
      const auto stamp = 1'000'000'000 + tick * 25'000'000;
      const auto entered = t0 + 1s + tick * 25ms;
      const auto evidence = simultaneous(entered, {stamp, velocity_stamp, stamp, stamp});
      return run.settle(entered, evidence, {0., 0.}, .3, false, 0.);
    };
  EXPECT_EQ(settle(0, 1'000'000'000), Settlement::Waiting);
  // Velocity gains 400 ms at tick one, then advances by just 1 ms per 25 ms.
  for (int tick = 1; tick <= 13; ++tick) {
    EXPECT_EQ(settle(tick, 1'425'000'000 + (tick - 1) * 1'000'000), Settlement::Waiting);
  }
  // The same clock resumes at real speed, with no further jump or loss of identity.
  EXPECT_EQ(settle(23, 1'687'000'000), Settlement::Waiting);
  EXPECT_EQ(settle(24, 1'712'000'000), Settlement::Complete);
}

TEST(CalibrationEvidence, FusionKeepsDistinctAcquisitionAndReceiptBoundaries)
{
  CalibrationEvidence evidence;
  geometry_msgs::msg::PoseStamped pose;
  geometry_msgs::msg::TwistStamped velocity;
  pose.pose.orientation.w = 1.;
  pose.header.stamp.nanosec = 100;
  velocity.header.stamp.nanosec = 101;
  evidence.observe(pose);
  evidence.observe(velocity);
  const auto & samples = evidence.samples();
  EXPECT_TRUE(evidence.velocity_ready(samples.velocity_time + 1s, 1.));
  EXPECT_FALSE(evidence.velocity_ready(samples.velocity_time + 1s + 1ns, 1.));
  CalibrationRun run;
  run.begin(t0, {"service", "session", 1}, 4, 15, 1);
  const auto application = t0 + 1s;
  run.applied(application, 100, 5, 2);
  VehicleKinematics vehicle;
  vehicle.position.x() = .25;
  vehicle.velocity.x() = .125;
  const LocalMeasurements<>::Evidence fresh{true, application + 1ns, application + 1ns, 101};
  CalibrationEvidence::Fcu fcu{vehicle, 0., fresh, fresh};
  const auto fused = [&](auto age, std::int64_t ros_now = 101) {
      return evidence.fusion(samples.pose_time + age, ros_now, run.state(), fcu, 1., .25, .125);
    };
  EXPECT_FALSE(fused(1ns));
  pose.header.stamp.nanosec = 101;
  velocity.header.stamp.nanosec = 100;
  evidence.observe(pose);
  evidence.observe(velocity);
  EXPECT_FALSE(fused(1ns));
  velocity.header.stamp.nanosec = 101;
  evidence.observe(velocity);
  EXPECT_TRUE(fused(1s - 1ns));
  EXPECT_FALSE(fused(1s));
  EXPECT_TRUE(fused(1ns, 1'000'000'101));
  EXPECT_FALSE(fused(1ns, 1'000'000'102));
  // The bridge callback might have entered before the controller acquired its application lock.
  evidence.observe(pose, application);
  EXPECT_FALSE(fused(1ns));
  evidence.observe(pose, application + 5ns);
  evidence.observe(velocity, application - 1ns);
  EXPECT_FALSE(fused(1ns));
  evidence.observe(velocity, application + 5ns);
  fcu.pose.entered = fcu.velocity.entered = application + 5ns;
  const auto delayed = fused(1ns);
  ASSERT_TRUE(delayed);
  EXPECT_EQ(delayed->entered, simultaneous(application + 5ns).entered);
  EXPECT_EQ(delayed->source_ns, (CalibrationRun::SourceStamps{101, 101, 101, 101}));
  fcu.pose = fcu.velocity = fresh;
  for (auto * sample : {&fcu.pose, &fcu.velocity}) {
    // A callback may wait for the control lock until after application.
    sample->entered = t0;
    EXPECT_FALSE(fused(1ns));
    sample->entered = application;
    EXPECT_FALSE(fused(1ns));
    *sample = fresh;
    sample->source_ns = 100;
    EXPECT_FALSE(fused(1ns));
    sample->source_ns = 1'000'000'101;
    EXPECT_TRUE(fused(1ns));
    sample->source_ns = 1'000'000'102;
    EXPECT_FALSE(fused(1ns));
    sample->source_ns.reset();
    EXPECT_TRUE(fused(1ns));
    *sample = fresh;
  }
  velocity.twist.linear.x = -.125;
  evidence.observe(velocity);
  EXPECT_FALSE(fused(1ns));
}

/** Rejected old deliveries must not refresh or move the physical calibration anchor. */
TEST(CalibrationEvidence, OnlyAdvancingRawSamplesRefreshTheHold)
{
  CalibrationEvidence evidence;
  const auto offer = [&evidence](std::int64_t stamp, double x, std::int64_t arrival,
    CalibrationRun::Time received, bool anchored = false) {
      auto raw = std::make_shared<nav_msgs::msg::Odometry>();
      raw->header.frame_id = "odom";
      raw->child_frame_id = "fcu";
      raw->header.stamp = rclcpp::Time(stamp);
      raw->pose.pose.orientation.w = 1.;
      raw->pose.pose.position.x = x;
      evidence.observe(raw, arrival, received, anchored);
    };
  const auto & samples = evidence.samples();
  // Use a genuine separate epoch for duplicate handling. The exact 5 s boundary is tested below.
  constexpr std::int64_t arrival = 15'000'000'001;
  offer(10'000'000'000, 0., arrival, t0);
  const auto initial = samples.raw_time;
  for (const auto stamp : {10'000'000'000LL, 9'900'000'000LL, 9'500'000'000LL}) {
    offer(stamp, .13, 15'002'500'000, t0 + 2500us);
    EXPECT_EQ(samples.raw_time, initial);
    EXPECT_EQ(samples.raw_arrival_ns, arrival);
    EXPECT_EQ(samples.raw->pose.pose.position.x, 0.);
    const auto input = evidence.raw_observation(t0 + 2500us, 15'002'500'000, .5);
    EXPECT_EQ(input.repeated_jump, stamp == 10'000'000'000LL);
    EXPECT_EQ(input.raw_valid, stamp == 10'000'000'000LL);
  }
  offer(10'002'500'000, .01, 15'010'000'000, t0 + 10ms);
  EXPECT_EQ(samples.raw->pose.pose.position.x, .01);
  EXPECT_EQ(samples.raw_arrival_ns, 15'010'000'000);
  // A late rollback at the exact deadline and a duplicate after it cannot restart a clock.
  offer(1'000'000'000, .02, 17'010'000'000, t0 + 2010ms);
  offer(10'002'500'000, .03, 17'011'000'000, t0 + 2011ms);
  EXPECT_EQ(samples.raw->pose.pose.position.x, .01);
  // A held reference cannot outlive its device clock and follow a different origin.
  offer(0, .13, 17'011'000'001, t0 + 2011ms + 1ns, true);
  offer(1'000'000'000, .26, 17'011'000'002, t0 + 2011ms + 2ns, true);
  EXPECT_EQ(samples.raw->pose.pose.position.x, .01);
  EXPECT_EQ(samples.raw_time, t0 + 10ms);
  offer(1'000'000'000, .04, 17'012'000'000, t0 + 2012ms);
  EXPECT_EQ(samples.raw->pose.pose.position.x, .04);
  // Retain the unstamped protocol outside the hold and on a purely unstamped feed.
  offer(0, .05, 17'013'000'000, t0 + 2013ms);
  offer(0, .06, 17'014'000'000, t0 + 2014ms, true);
  EXPECT_EQ(samples.raw->pose.pose.position.x, .06);
}

/** A malformed frame between callbacks cannot downgrade the last valid source clock. */
TEST(CalibrationEvidence, InvalidFrameCannotReplaceTheHeldClock)
{
  CalibrationEvidence evidence;
  const auto & samples = evidence.samples();
  const auto offer = [&](const char * frame, std::int64_t stamp, int elapsed_ms) {
      auto raw = std::make_shared<nav_msgs::msg::Odometry>();
      raw->header.frame_id = frame;
      raw->child_frame_id = "fcu";
      raw->header.stamp = rclcpp::Time(stamp);
      raw->pose.pose.orientation.w = 1.;
      raw->pose.pose.position.x = elapsed_ms ? .13 : 0.;
      evidence.observe(raw, 10'000'000'000 + elapsed_ms * 1'000'000,
        t0 + std::chrono::milliseconds(elapsed_ms), true);
    };
  offer("odom", 10'000'000'000, 0);
  offer("other", 0, 1);
  EXPECT_FALSE(evidence.raw_observation(t0 + 1ms, 10'001'000'000, .5).raw_valid);
  for (const auto stamp : {0LL, 9'800'000'000LL}) {
    offer("odom", stamp, 2);
    EXPECT_EQ(samples.raw_time, t0);
    EXPECT_EQ(samples.raw_arrival_ns, 10'000'000'000);
    EXPECT_EQ(samples.raw->pose.pose.position.x, 0.);
  }
  offer("other", 130'000'000'000, 3);
  offer("odom", 10'004'000'000, 4);
  EXPECT_TRUE(evidence.raw_observation(t0 + 4ms, 10'004'000'000, .5).raw_valid);
  EXPECT_EQ(samples.raw_time, t0 + 4ms);
  EXPECT_EQ(samples.raw->pose.pose.position.x, .13);
}

TEST(CalibrationEvidence, RawClockAndBasisPreserveIndependentLimits)
{
  CalibrationEvidence evidence;
  CalibrationEvidence::Extnav extnav;
  extnav.interface_version = "2.0";
  extnav.service_available = extnav.odin_available = extnav.final_sample_available = true;
  extnav.odin_session_id = extnav.final_sample_odin_session_id = "session";
  extnav.final_sample_reference_mode = extnav.horizontal_reference_mode = "local_identity_origin";
  evidence.observe(extnav);
  auto raw = std::make_shared<nav_msgs::msg::Odometry>();
  raw->header.frame_id = "odom";
  raw->child_frame_id = "fcu";
  raw->header.stamp.sec = 1;
  evidence.observe(raw, 12'000'000'000);
  const auto & samples = evidence.samples();
  const auto in = evidence.raw_observation(samples.raw_time + 1s, 12'000'000'000, 1.);
  EXPECT_TRUE(in.raw_valid);
  EXPECT_TRUE(in.basis.known);
  EXPECT_EQ(in.raw_ns, 1'000'000'000);
  EXPECT_EQ(in.raw_arrival_ns, 12'000'000'000);
  EXPECT_FALSE(evidence.raw_observation(samples.raw_time + 1s + 1ns, 12'000'000'000, 1.).raw_valid);
  EXPECT_FALSE(evidence.raw_observation(samples.raw_time, 6'000'000'000, 1.).raw_valid);
  EXPECT_FALSE(evidence.raw_observation(samples.extnav_time + 3s + 1ns, 12'000'000'000, 1.).basis.known);
  // Ageing by a control tick cannot turn a stale host-clock sample into device uptime or vice versa.
  raw = std::make_shared<nav_msgs::msg::Odometry>(*raw);
  raw->header.stamp = rclcpp::Time(6'999'999'999);
  evidence.observe(raw, 12'000'000'000);
  EXPECT_TRUE(evidence.raw_observation(samples.raw_time + 10ms, 12'010'000'000, .5).raw_valid);
  raw = std::make_shared<nav_msgs::msg::Odometry>(*raw);
  raw->header.stamp.sec = 7;
  raw->header.stamp.nanosec = 0;
  evidence.observe(raw, 12'000'000'000);
  EXPECT_FALSE(evidence.raw_observation(samples.raw_time + 10ms, 12'010'000'000, .5).raw_valid);
  raw = std::make_shared<nav_msgs::msg::Odometry>(*raw);
  raw->header.stamp = rclcpp::Time(17'000'000'001);
  evidence.observe(raw, 12'000'000'000);
  EXPECT_TRUE(evidence.raw_observation(samples.raw_time + 10ms, 12'010'000'000, .5).raw_valid);
}

TEST(CalibrationHold, FrameChangesKeepTheAnchorAndOnlyRebaseOnTheFirstTransfer)
{
  CalibrationHold hold;
  CalibrationHold::Raw raw{{.5, -.25}, {.125, 0., .1}, Eigen::Quaterniond::Identity()};
  VehicleKinematics vehicle;
  vehicle.position.x() = .125;
  vehicle.velocity.z() = .5;
  ControlReference reference;
  const auto initial = hold.project(raw, vehicle, 0., reference, false, true);
  EXPECT_FALSE(initial.failure);
  EXPECT_FALSE(initial.target);
  EXPECT_FALSE(initial.transfer);
  vehicle.position = {1., 2., 3.};
  const double right_angle = std::acos(-1.) / 2.;
  const auto first = hold.project(raw, vehicle, right_angle, reference, true, true);
  ASSERT_TRUE(first.target);
  ASSERT_TRUE(first.transfer);
  EXPECT_TRUE(first.transfer->rebase);
  EXPECT_DOUBLE_EQ(first.transfer->rotation, right_angle);
  EXPECT_DOUBLE_EQ(first.target->position.x(), 1.);
  EXPECT_DOUBLE_EQ(first.target->position.y(), 1.875);
  EXPECT_DOUBLE_EQ(first.target->yaw, right_angle);
  EXPECT_NEAR(hold.state().control_velocity.x(), 0., 1.e-15);
  EXPECT_DOUBLE_EQ(hold.state().control_velocity.y(), .125);
  EXPECT_DOUBLE_EQ(hold.state().control_velocity.z(), .5);
  const auto cancel = hold.project(raw, vehicle, 0., reference, true, false);
  EXPECT_FALSE(cancel.target);
  ASSERT_TRUE(cancel.transfer);
  EXPECT_FALSE(cancel.transfer->rebase);
  EXPECT_DOUBLE_EQ(cancel.transfer->rotation, -right_angle);
  hold.reset();
  EXPECT_FALSE(hold.state().using_raw_velocity);
  reference.position = {2., 3., 4.};
  const auto next = hold.project(raw, vehicle, 0., reference, true, true);
  ASSERT_TRUE(next.target);
  ASSERT_TRUE(next.transfer);
  EXPECT_TRUE(next.transfer->rebase);
  EXPECT_EQ(next.target->position, reference.position.head<2>());
}

TEST(CalibrationHold, InvalidRawPreservesDiagnosticOrderWithoutActivatingVelocity)
{
  CalibrationHold hold;
  const double invalid = std::numeric_limits<double>::quiet_NaN();
  CalibrationHold::Raw raw{{invalid, 0.}, {0., invalid, 0.}, Eigen::Quaterniond(0., 0., 0., 0.)};
  const auto failure = [&] {return hold.project(raw, {}, 0., {}, true, true).failure;};
  EXPECT_STREQ(failure(), "calibration_raw_xy_nonfinite");
  raw.position.setZero();
  EXPECT_STREQ(failure(), "calibration_raw_velocity_nonfinite");
  raw.body_velocity.setZero();
  EXPECT_STREQ(failure(), "calibration_raw_quaternion_invalid");
  EXPECT_FALSE(hold.state().using_raw_velocity);
}
}  // namespace
}  // namespace onboard_control
