/** @file test_local_measurements.cpp
 * @brief Check ingestion order and independent pose, velocity and Home timing without ROS.
 */
#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "onboard_control/local_measurements.hpp"

namespace onboard_control
{
namespace
{
using namespace std::chrono_literals;
struct Clock
{
  using time_point = std::chrono::steady_clock::time_point;
  inline static time_point time{};
  static time_point now() {return time;}
};
using Samples = LocalMeasurements<Clock>;
using Attitude = Samples::Attitude;
constexpr auto level = [] {return Attitude{};};
}  // namespace

TEST(LocalMeasurements, StampFollowsPositionAndAttitudeConversion)
{
  Clock::time = Clock::time_point{} + 1s;
  Samples samples;
  const Eigen::Vector3d point{1., -2., .5};
  samples.observe_pose(point, [&] {
      EXPECT_EQ(samples.motion().position, point);
      EXPECT_EQ(samples.pose().received, Clock::time_point{});
      Clock::time += 1ms;
      return Attitude{.2, -.3, .4};
    });
  EXPECT_EQ(samples.pose().received, Clock::time);
  EXPECT_TRUE(samples.pose().valid);
  EXPECT_FALSE(samples.velocity().valid);
  EXPECT_DOUBLE_EQ(samples.attitude().roll, .2);
  EXPECT_DOUBLE_EQ(samples.attitude().pitch, -.3);
  EXPECT_DOUBLE_EQ(samples.attitude().yaw, .4);
  const auto stamp = Clock::time;
  Clock::time += 1ms;
  const Eigen::Vector3d next{3., 4., 5.};
  const auto fail = []() -> Attitude {throw std::runtime_error("conversion failed");};
  EXPECT_THROW(samples.observe_pose(next, fail), std::runtime_error);
  EXPECT_EQ(samples.motion().position, next);
  EXPECT_EQ(samples.pose().received, stamp);
  EXPECT_DOUBLE_EQ(samples.attitude().yaw, .4);
}

/** Decoding must not move a queued callback past a calibration or erase a known source clock. */
TEST(LocalMeasurements, CallbackEntryAndSourceAreIndependentOfDecodeTime)
{
  const auto entered = Clock::time = Clock::time_point{} + 1s;
  Samples samples;
  Clock::time += 1ms;
  samples.observe_pose({0., 0., 1.}, level, entered, 101);
  samples.observe_velocity({0., 0., 0.}, entered);
  EXPECT_EQ(samples.pose().entered, entered);
  EXPECT_EQ(samples.pose().received, Clock::time);
  EXPECT_EQ(samples.pose().source_ns, 101);
  EXPECT_FALSE(samples.velocity().source_ns);
  for (auto stamp : {101, 100, 0, 100}) {
    samples.observe_pose({0., 0., 1.}, level, entered, stamp);
    EXPECT_FALSE(samples.pose().progressing);
    EXPECT_TRUE(samples.pose().valid);
  }
  samples.observe_pose({0., 0., 1.}, level, entered, 1000);
  samples.observe_pose({0., 0., 1.}, level, entered, 101);
  EXPECT_FALSE(samples.pose().progressing);
  samples.observe_pose({0., 0., 1.}, level, entered, 102);
  EXPECT_TRUE(samples.pose().progressing);
  samples.invalidate_after_boot();
  EXPECT_FALSE(samples.pose().source_ns);
}

TEST(LocalMeasurements, BothStreamsNeedIndependentEvidenceThroughTheExactDeadline)
{
  const auto start = Clock::time = Clock::time_point{} + 5s;
  Samples samples;
  samples.observe_pose({1., 2., 3.}, level);
  EXPECT_TRUE(samples.missing_or_stale(start, .5));
  Clock::time += 100ms;
  samples.observe_velocity({0., .2, 0.});
  EXPECT_TRUE(samples.fresh(start + 500ms, .5));
  EXPECT_FALSE(samples.missing_or_stale(start + 500ms, .5));
  EXPECT_FALSE(samples.fresh(start + 500ms + 1ns, .5));
  EXPECT_TRUE(samples.missing_or_stale(start + 500ms + 1ns, .5));
  Clock::time += 500ms;
  samples.observe_pose({1., 3., 4.}, level);
  EXPECT_TRUE(samples.fresh(start + 600ms, .5));
  EXPECT_TRUE(samples.missing_or_stale(start + 600ms + 1ns, .5));
  EXPECT_FALSE(samples.fresh(start + 600ms + 1ns, .5));
}

TEST(LocalMeasurements, InvalidMotionReplacesEvidenceButInvalidAltitudeIsIgnored)
{
  Clock::time = Clock::time_point{} + 2s;
  Samples samples;
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  samples.observe_home_altitude(.75);
  const auto altitude_time = Clock::time;
  Clock::time += 20ms;
  samples.observe_home_altitude(nan);
  EXPECT_EQ(samples.home_altitude().received, altitude_time);
  EXPECT_DOUBLE_EQ(samples.home_altitude().metres, .75);
  samples.observe_pose({0., 0., 1.}, [nan] {return Attitude{0., nan, 0.};});
  EXPECT_FALSE(samples.pose().valid);
  EXPECT_EQ(samples.pose().received, Clock::time);
  samples.observe_velocity({0., 0., nan});
  EXPECT_FALSE(samples.velocity().valid);
  EXPECT_EQ(samples.velocity().received, Clock::time);
  EXPECT_TRUE(std::isnan(samples.motion().velocity.z()));
}

TEST(LocalMeasurements, BootRevokesBothStreamsUntilEachHasAdvanced)
{
  const auto start = Clock::time = Clock::time_point{} + 5s;
  Samples samples;
  samples.observe_pose({1., 2., 3.}, level);
  samples.observe_velocity({-.2, .1, 0.});
  samples.observe_home_altitude(1.);
  samples.invalidate_after_boot();
  EXPECT_FALSE(samples.pose().valid);
  EXPECT_FALSE(samples.velocity().valid);
  EXPECT_EQ(samples.home_altitude().received, start);
  EXPECT_EQ(samples.pose().received, start);
  EXPECT_EQ(samples.velocity().received, start);
  EXPECT_DOUBLE_EQ(samples.motion().position.z(), 3.);
  Clock::time += 10ms;
  samples.observe_velocity({0., 0., 0.});
  EXPECT_FALSE(samples.fresh(Clock::time, .5));
  samples.observe_pose({4., 5., 6.}, level);
  EXPECT_TRUE(samples.fresh(Clock::time, .5));
}
}  // namespace onboard_control
