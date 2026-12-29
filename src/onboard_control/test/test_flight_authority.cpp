/** @file test_flight_authority.cpp
 * @brief Replay lease, sender-clock and flight admission events without ROS or sleeping.
 */
#include <gtest/gtest.h>

#include "onboard_control/flight_authority.hpp"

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

using Authority = FlightAuthority<Clock>;
const std::string pilot = "pilot", peer = "peer";
constexpr auto stamp = [] {return 1'000'000'000'000LL;};
constexpr auto no_jump = [](double) {ADD_FAILURE() << "Unexpected clock jump";};
}  // namespace

TEST(FlightAuthority, CommandBoundsAreInclusiveAndDeniedEnvelopesDoNotSpendSequence)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority(0.125);
  ASSERT_TRUE(authority.request({pilot, 100, 5000}, false, stamp, no_jump).granted);
  std::string reason;
  Clock::time += 50ms;
  EXPECT_TRUE(authority.authorize({pilot, 1, 50}, stamp, false, reason));
  Clock::time += 1ns;
  EXPECT_FALSE(authority.authorize({pilot, 2, 50}, stamp, false, reason));
  EXPECT_EQ(reason, "命令已过期");
  Clock::time += 50ms - 1ns;
  const auto future = [] {return stamp() + 225'000'001;};
  EXPECT_FALSE(authority.authorize({pilot, 2, 10000}, future, false, reason));
  EXPECT_EQ(reason, "命令发送时间快于当前地面站本地时间基准");
  const auto edge = [] {return stamp() + 225'000'000;};
  EXPECT_FALSE(authority.authorize({pilot, 2, 10001}, edge, false, reason));
  EXPECT_EQ(reason, "命令有效期超出允许范围");
  EXPECT_TRUE(authority.authorize({pilot, 2, 10000}, edge, false, reason));
  EXPECT_FALSE(authority.authorize({pilot, 2, 10000}, edge, false, reason));
  EXPECT_EQ(reason, "命令序号重复或乱序");
}

TEST(FlightAuthority, OnlyOrderedOwnerHeartbeatsChangeTheClockAndDeadline)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority;
  ASSERT_TRUE(authority.request({pilot, 10, 300}, false, stamp, no_jump).granted);
  const auto shifted = [] {return stamp() + 4'000'000'000;};
  Clock::time += 100ms;
  authority.heartbeat({peer, 11, 5000}, shifted, no_jump);
  authority.heartbeat({pilot, 10, 5000}, shifted, no_jump);
  authority.heartbeat({pilot, 11, 5001}, shifted, no_jump);
  EXPECT_EQ(authority.remaining_ms(), 200U);
  double jump = 0.;
  authority.heartbeat({pilot, 11, 5000}, shifted, [&](double seconds) {jump = seconds;});
  EXPECT_DOUBLE_EQ(jump, -3.9);
  EXPECT_EQ(authority.remaining_ms(), 5000U);
  std::string reason;
  EXPECT_TRUE(authority.authorize({pilot, 11, 10000}, shifted, false, reason));
  Clock::time += 5s - 1ns;
  EXPECT_TRUE(authority.controls(pilot));
  EXPECT_EQ(authority.remaining_ms(), 0U);
  Clock::time += 1ns;
  EXPECT_FALSE(authority.active());
  EXPECT_FALSE(authority.authorize({pilot, 12, 10000}, shifted, false, reason));
  EXPECT_EQ(reason, "控制权租约未建立或已过期");
  EXPECT_TRUE(authority.request({peer, 11, 300}, false, stamp, no_jump).granted);
}

/** Exercise both sides of the exact deadline, including same-source reacquisition. */
TEST(FlightAuthority, OnlyContinuousGrantsKeepDeferredActionsAuthorized)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority;
  ASSERT_TRUE(authority.request({pilot, 1, 300}, false, stamp, no_jump).granted);
  const auto first = authority.generation();
  Clock::time += 300ms - 1ns;
  authority.heartbeat({pilot, 2, 300}, stamp, no_jump);
  Clock::time += 1ns;
  ASSERT_TRUE(authority.request({pilot, 3, 300}, false, stamp, no_jump).granted);
  EXPECT_TRUE(authority.controls(pilot, first));
  EXPECT_FALSE(authority.request({peer, 1, 300}, false, stamp, no_jump).granted);
  EXPECT_TRUE(authority.controls(pilot, first));
  Clock::time += 300ms;
  EXPECT_FALSE(authority.controls(pilot, first));
  ASSERT_TRUE(authority.request({pilot, 4, 300}, false, stamp, no_jump).granted);
  EXPECT_FALSE(authority.controls(pilot, first));
  const auto second = authority.generation();
  ASSERT_TRUE(authority.request({pilot, 5, 300}, true, stamp, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 6, 300}, false, stamp, no_jump).granted);
  EXPECT_FALSE(authority.controls(pilot, second));
  EXPECT_TRUE(authority.controls(pilot, authority.generation()));
}

/** A packet beyond its TTL cannot renew or realign. A new, ordered heartbeat still recovers. */
TEST(FlightAuthority, ExpiredHeartbeatUsesItsPreviousSenderAnchor)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority;
  ASSERT_TRUE(authority.request({pilot, 100, 1500}, false, stamp, no_jump).granted);
  const auto old = authority.generation();
  Clock::time += 1500ms + 1ns;
  EXPECT_FALSE(authority.heartbeat({pilot, 101, 1500}, stamp, no_jump));
  EXPECT_FALSE(authority.active());
  EXPECT_EQ(authority.generation(), old);
  const auto early = [] {return stamp() + 3'500'000'002;};
  EXPECT_FALSE(authority.heartbeat({pilot, 102, 1500}, early, no_jump));
  const auto fresh = [] {return stamp() + 1'500'000'001;};
  ASSERT_TRUE(authority.heartbeat({pilot, 102, 1500}, fresh, no_jump));
  EXPECT_TRUE(authority.controls(pilot));
  EXPECT_FALSE(authority.controls(pilot, old));
  EXPECT_FALSE(authority.request({pilot, 1, 1500}, false, fresh, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 103, 1500}, true, fresh, no_jump).granted);
  EXPECT_FALSE(authority.heartbeat({pilot, 104, 1500}, fresh, no_jump));
  ASSERT_TRUE(authority.request({peer, 1, 1500}, false, fresh, no_jump).granted);
  EXPECT_FALSE(authority.heartbeat({pilot, 105, 1500}, fresh, no_jump));
}

TEST(FlightAuthority, RebootAndFieldGatesPrecedeTimestampConversion)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority;
  const auto unreadable = [] {ADD_FAILURE() << "Stamp read too early"; return 0;};
  EXPECT_FALSE(authority.request({pilot, 1, 299}, false, unreadable, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 1, 300}, false, stamp, no_jump).granted);
  std::string reason;
  EXPECT_FALSE(authority.authorize({"", 2, 0}, unreadable, true, reason));
  EXPECT_EQ(reason, "飞控重启/恢复进行中，禁止飞行和原点命令");
  EXPECT_FALSE(authority.authorize({"", 2, 0}, unreadable, false, reason));
  EXPECT_EQ(reason, "命令来源不能为空");
  EXPECT_FALSE(authority.authorize({pilot, 2, 49}, unreadable, false, reason));
  EXPECT_EQ(reason, "命令有效期超出允许范围");
  EXPECT_FALSE(authority.authorize({pilot, 2, 50}, [] {return 0;}, false, reason));
  EXPECT_EQ(reason, "命令时间戳无效");
  EXPECT_TRUE(authority.authorize({pilot, 2, 50}, stamp, false, reason));
  ASSERT_TRUE(authority.request({pilot, 2, 300}, true, stamp, no_jump).granted);
  EXPECT_FALSE(authority.authorize({pilot, 3, 50}, stamp, false, reason));
  EXPECT_EQ(reason, "地面站本地时间基准未建立，请重新申请控制权");
  ASSERT_TRUE(authority.request({pilot, 3, 300}, false, stamp, no_jump).granted);
  EXPECT_FALSE(authority.authorize({pilot, 2, 50}, stamp, false, reason));
  EXPECT_EQ(reason, "命令序号重复或乱序");
}
}  // namespace onboard_control
