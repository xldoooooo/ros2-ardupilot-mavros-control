/** @file test_odin_health.cpp
 * @brief Exercise source progress, bridge identity and advisory-only checks with explicit clocks.
 */
#include <gtest/gtest.h>
#include "onboard_control/odin_health.hpp"
#include "onboard_control/reference_generator.hpp"

namespace onboard_control
{
namespace
{
using namespace std::chrono_literals;
const OdinHealth::Time t0{10s};  // Zero represents an absent observation.

geometry_msgs::msg::PoseStamped vision(int ms)
{
  geometry_msgs::msg::PoseStamped value;
  value.header.frame_id = "odom";
  value.header.stamp.sec = 1 + ms / 1000;
  value.header.stamp.nanosec = (ms % 1000) * 1000000;
  value.pose.orientation.w = 1.;
  return value;
}

TEST(OdinHealth, LossRequiresCorroborationAndAdmissionRequiresProgress)
{
  OdinHealth health;
  OdinHealth::Samples s;
  health.observe_vision(vision(0), t0, s, .5);
  EXPECT_NE(health.failure(t0, s, .5, true), nullptr);
  health.observe_vision(vision(25), t0 + 25ms, s, .5);
  EXPECT_EQ(health.failure(t0 + 525ms, s, .5, true), nullptr);
  auto now = t0 + 526ms;
  EXPECT_NE(health.failure(now, s, .5, false), nullptr);
  s.raw_time = now;
  EXPECT_EQ(health.failure(now, s, .5, false), nullptr);
  s.pose_entered = t0;
  EXPECT_NE(health.failure(now, s, .5, false), nullptr);
  s.pose_entered = now;
  EXPECT_EQ(health.failure(now, s, .5, false), nullptr);
  EXPECT_NE(health.failure(now, s, .5, true), nullptr);
  EXPECT_NE(health.warning(now, s, {}, false, .5, .3), nullptr);
  health.observe_vision(vision(530), now, s, .5);
  EXPECT_NE(health.failure(now, s, .5, true), nullptr);
  health.observe_vision(vision(555), now + 25ms, s, .5);
  EXPECT_EQ(health.failure(now + 25ms, s, .5, true), nullptr);
}

TEST(OdinHealth, HeightChangesDoNotHideFrozenHorizontalCoordinates)
{
  CalibrationEvidence evidence;
  OdinHealth health;
  for (int ms = 0; ms <= 550; ms += 25) {
    const auto now = t0 + std::chrono::milliseconds(ms);
    const auto frame = vision(ms);
    auto raw = std::make_shared<nav_msgs::msg::Odometry>();
    raw->header = frame.header;
    raw->child_frame_id = "fcu";
    raw->pose.pose.orientation.w = 1.;
    raw->pose.pose.position.z = .0001 * ms;
    evidence.observe(raw, 0, now, false);
    health.observe_vision(frame, now, evidence.samples(), .5);
  }
  GuidanceInput input{.01};
  health.motion_evidence(input, t0 + 600ms, evidence, {}, .5);
  ASSERT_TRUE(input.stationary_seconds);
  EXPECT_NEAR(*input.stationary_seconds, .525, 1.e-6);
  // A new output with the old raw stamp does not extend the time spent motionless.
  health.observe_vision(vision(650), t0 + 650ms, evidence.samples(), .5);
  health.motion_evidence(input, t0 + 650ms, evidence, {}, .5);
  ASSERT_TRUE(input.stationary_seconds);
  EXPECT_NEAR(*input.stationary_seconds, .525, 1.e-6);
  // A new, unanchored raw session may start with a lower source timestamp.
  CalibrationEvidence restarted;
  auto old = std::make_shared<nav_msgs::msg::Odometry>(*evidence.samples().raw);
  old->header = vision(200).header;
  restarted.observe(old, 0, t0 + 700ms, false);
  health.observe_vision(vision(700), t0 + 700ms, restarted.samples(), .5);
  health.motion_evidence(input, t0 + 700ms, restarted, {}, .5);
  EXPECT_FALSE(input.stationary_seconds);
  input.position_error = .01;
  input.external_velocity = Eigen::Vector2d::Zero();
  input.velocity_consistent = true;
  health.motion_evidence(input, t0 + 1100ms, evidence, {}, .5);
  EXPECT_FALSE(input.stationary_seconds);
  EXPECT_FALSE(input.position_error || input.external_velocity || input.velocity_consistent);
}

TEST(OdinHealth, UndiscoveredRawIsNotASecondFailureWhileAuxiliaryKeepsUpdating)
{
  OdinHealth health;
  OdinHealth::Samples s;
  health.observe_vision(vision(0), t0, s, .5);
  health.observe_vision(vision(25), t0 + 25ms, s, .5);
  s.velocity_entered = t0 + 690ms;
  EXPECT_EQ(health.failure(t0 + 700ms, s, .5, false), nullptr);
  EXPECT_NE(health.failure(t0 + 700ms, s, .5, true), nullptr);
  s.raw_time = t0 + 25ms;
  EXPECT_NE(health.failure(t0 + 700ms, s, .5, false), nullptr);
}

TEST(OdinHealth, BadPacketsDoNotEraseProgressFromInterleavedValidSamples)
{
  OdinHealth health;
  OdinHealth::Samples s;
  for (int ms = 0; ms <= 800; ms += 25) {
    auto pose = vision(ms);
    if (ms % 50) {pose.pose.orientation.w = 0.;}
    health.observe_vision(pose, t0 + std::chrono::milliseconds(ms), s, .5);
  }
  EXPECT_EQ(health.failure(t0 + 900ms, s, .5, true), nullptr);
}

TEST(OdinHealth, ReplayAndInvalidSamplesDoNotAdvanceOutput)
{
  OdinHealth health;
  OdinHealth::Samples s;
  health.observe_vision(vision(0), t0, s, .5);
  health.observe_vision(vision(25), t0 + 25ms, s, .5);
  health.observe_vision(vision(1), t0 + 200ms, s, .5);
  auto bad = vision(300);
  bad.pose.position.x = NAN;
  health.observe_vision(bad, t0 + 300ms, s, .5);
  health.observe_vision(vision(25), t0 + 400ms, s, .5);
  EXPECT_NE(health.failure(t0 + 526ms, s, .5, true), nullptr);
  s.raw_time = s.pose_entered = t0 + 526ms;
  EXPECT_EQ(health.failure(t0 + 526ms, s, .5, false), nullptr);
  health.observe_vision(vision(25), t0 + 710ms, s, .5);
  EXPECT_NE(health.failure(t0 + 710ms, s, .5, false), nullptr);
  health.observe_vision(vision(1), t0 + 1240ms, s, .5);
  EXPECT_NE(health.failure(t0 + 1240ms, s, .5, true), nullptr);
  health.observe_vision(vision(2), t0 + 1250ms, s, .5);
  EXPECT_EQ(health.failure(t0 + 1250ms, s, .5, true), nullptr);
}

TEST(OdinHealth, SingleOutlierOrLateDuplicateDoesNotTripOrPoisonClock)
{
  OdinHealth health;
  OdinHealth::Samples s;
  for (int ms : {0, 25, 50, 75, 100}) {
    health.observe_vision(vision(ms == 50 ? 900000 : ms), t0 + std::chrono::milliseconds(ms), s, .5);
  }
  EXPECT_EQ(health.failure(t0 + 590ms, s, .5, true), nullptr);
  health.observe_vision(vision(100), t0 + 595ms, s, .5);
  s.raw_time = s.pose_entered = t0 + 620ms;
  EXPECT_EQ(health.failure(t0 + 620ms, s, .5, false), nullptr);
  EXPECT_NE(health.failure(t0 + 620ms, s, .5, true), nullptr);
  health.observe_vision(vision(630), t0 + 630ms, s, .5);
  EXPECT_EQ(health.failure(t0 + 630ms, s, .5, true), nullptr);
}

TEST(OdinHealth, TagRevisionDoesNotEqualANewBridgeSession)
{
  OdinHealth health;
  OdinHealth::Samples s;
  health.observe_vision(vision(0), t0, s, .5);
  health.observe_vision(vision(25), t0 + 25ms, s, .5);
  CalibrationEvidence::Extnav e;
  e.odin_available = e.final_sample_available = true;
  e.odin_session_id = e.final_sample_odin_session_id = "bridge1";
  health.observe_session(e, false);
  e.correction_valid = true;
  e.revision = e.final_sample_revision = 1;
  health.observe_session(e, true);
  e.odin_session_id = "bridge2";
  e.correction_valid = false;
  health.observe_session(e, true);
  EXPECT_EQ(health.failure(t0 + 50ms, s, .5, false), nullptr);
  e.final_sample_odin_session_id = e.odin_session_id;
  health.observe_session(e, true);
  EXPECT_NE(health.failure(t0 + 50ms, s, .5, false), nullptr);
  health.disarm();
  EXPECT_EQ(health.failure(t0 + 50ms, s, .5, false), nullptr);
}

TEST(OdinHealth, StationaryHoverIsNormalAndSuspectMotionIsOnlyAdvisory)
{
  OdinHealth health;
  OdinHealth::Samples s;
  auto raw = std::make_shared<nav_msgs::msg::Odometry>();
  s.raw = raw;
  raw->pose.pose.orientation.w = 1.;
  for (int ms = 0; ms <= 650; ms += 25) {
    const auto pose = vision(ms);
    raw->header = pose.header;
    s.raw_time = t0 + std::chrono::milliseconds(ms);
    health.observe_vision(pose, s.raw_time, s, .5);
  }
  EXPECT_EQ(health.warning(s.raw_time, s, {}, false, .5, .3), nullptr);
  EXPECT_NE(health.warning(s.raw_time, s, {}, true, .5, .3), nullptr);
  EXPECT_EQ(health.failure(s.raw_time, s, .5, false), nullptr);
  raw->pose.pose.position.x = 1.;
  raw->header = vision(675).header;
  s.raw_time += 25ms;
  health.observe_vision(vision(675), s.raw_time, s, .5);
  EXPECT_NE(health.warning(s.raw_time, s, {}, false, .5, .3), nullptr);
  EXPECT_EQ(health.failure(s.raw_time, s, .5, false), nullptr);
}
}  // namespace
}  // namespace onboard_control
