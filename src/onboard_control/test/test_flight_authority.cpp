/** @file test_flight_authority.cpp
 * @brief Replay lease, sender-clock and flight admission events without ROS or sleeping.
 */
#include <gtest/gtest.h>

#include <algorithm>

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
  ASSERT_TRUE(authority.request({pilot, 100, 5000}, {false, 7}, stamp, no_jump).granted);
  std::string reason;
  Clock::time += 50ms;
  EXPECT_TRUE(authority.authorize({pilot, 1, 50, authority.generation()}, stamp, false, reason));
  Clock::time += 1ns;
  EXPECT_FALSE(authority.authorize({pilot, 2, 50, authority.generation()}, stamp, false, reason));
  EXPECT_EQ(reason, "命令已过期");
  Clock::time += 50ms - 1ns;
  const auto future = [] {return stamp() + 225'000'001;};
  EXPECT_FALSE(authority.authorize({pilot, 2, 10000, authority.generation()}, future, false, reason));
  EXPECT_EQ(reason, "命令发送时间快于当前地面站本地时间基准");
  const auto edge = [] {return stamp() + 225'000'000;};
  EXPECT_FALSE(authority.authorize({pilot, 2, 10001, authority.generation()}, edge, false, reason));
  EXPECT_EQ(reason, "命令有效期超出允许范围");
  EXPECT_TRUE(authority.authorize({pilot, 2, 10000, authority.generation()}, edge, false, reason));
  EXPECT_FALSE(authority.authorize({pilot, 2, 10000, authority.generation()}, edge, false, reason));
  EXPECT_EQ(reason, "命令序号重复或乱序");
}

TEST(FlightAuthority, OnlyOrderedOwnerHeartbeatsChangeTheClockAndDeadline)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority;
  ASSERT_TRUE(authority.request({pilot, 10, 300}, {false, 7}, stamp, no_jump).granted);
  const auto shifted = [] {return stamp() + 4'000'000'000;};
  Clock::time += 100ms;
  authority.heartbeat({peer, 11, 5000, authority.generation()}, shifted, no_jump);
  authority.heartbeat({pilot, 10, 5000, authority.generation()}, shifted, no_jump);
  authority.heartbeat({pilot, 11, 5001, authority.generation()}, shifted, no_jump);
  EXPECT_EQ(authority.remaining_ms(), 200U);
  double jump = 0.;
  authority.heartbeat({pilot, 11, 5000, authority.generation()}, shifted, [&](double seconds) {jump = seconds;});
  EXPECT_DOUBLE_EQ(jump, -3.9);
  EXPECT_EQ(authority.remaining_ms(), 5000U);
  std::string reason;
  EXPECT_TRUE(authority.authorize({pilot, 11, 10000, authority.generation()}, shifted, false, reason));
  Clock::time += 5s - 1ns;
  EXPECT_TRUE(authority.controls(pilot));
  EXPECT_EQ(authority.remaining_ms(), 0U);
  Clock::time += 1ns;
  EXPECT_FALSE(authority.active());
  EXPECT_FALSE(authority.authorize({pilot, 12, 10000, authority.generation()}, shifted, false, reason));
  EXPECT_EQ(reason, "控制权租约未建立或已过期");
  EXPECT_TRUE(authority.request({peer, 11, 300}, {false, 7}, stamp, no_jump).granted);
}

/** Exercise both sides of the exact deadline, including same-source reacquisition. */
TEST(FlightAuthority, OnlyContinuousGrantsKeepDeferredActionsAuthorized)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority;
  ASSERT_TRUE(authority.request({pilot, 1, 300}, {false, 7}, stamp, no_jump).granted);
  const auto first = authority.generation();
  Clock::time += 300ms - 1ns;
  authority.heartbeat({pilot, 2, 300, authority.generation()}, stamp, no_jump);
  Clock::time += 1ns;
  ASSERT_TRUE(authority.request({pilot, 3, 300, authority.generation()}, {false, 7}, stamp, no_jump).granted);
  EXPECT_TRUE(authority.controls(pilot, first));
  EXPECT_FALSE(authority.request({peer, 1, 300}, {false, 7}, stamp, no_jump).granted);
  EXPECT_TRUE(authority.controls(pilot, first));
  Clock::time += 300ms;
  EXPECT_FALSE(authority.controls(pilot, first));
  ASSERT_TRUE(authority.request({pilot, 4, 300}, {false, 7}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.controls(pilot, first));
  const auto second = authority.generation();
  ASSERT_TRUE(authority.request({pilot, 5, 300, authority.generation()}, {true, 7}, stamp, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 6, 300}, {false, 7}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.controls(pilot, second));
  EXPECT_TRUE(authority.controls(pilot, authority.generation()));
}

/** A packet beyond its TTL cannot renew or realign. A new, ordered heartbeat still recovers. */
TEST(FlightAuthority, ExpiredHeartbeatUsesItsPreviousSenderAnchor)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority;
  ASSERT_TRUE(authority.request({pilot, 100, 1500}, {false, 7}, stamp, no_jump).granted);
  const auto old = authority.generation();
  Clock::time += 1500ms + 1ns;
  EXPECT_FALSE(authority.heartbeat({pilot, 101, 1500, authority.generation()}, stamp, no_jump));
  EXPECT_FALSE(authority.active());
  EXPECT_EQ(authority.generation(), old);
  const auto early = [] {return stamp() + 3'500'000'002;};
  EXPECT_FALSE(authority.heartbeat({pilot, 102, 1500, authority.generation()}, early, no_jump));
  const auto fresh = [] {return stamp() + 1'500'000'001;};
  ASSERT_TRUE(authority.heartbeat({pilot, 102, 1500, authority.generation()}, fresh, no_jump));
  EXPECT_TRUE(authority.controls(pilot));
  EXPECT_FALSE(authority.controls(pilot, old));
  EXPECT_FALSE(authority.request({pilot, 1, 1500}, {false, 7}, fresh, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 103, 1500, authority.generation()}, {true, 7}, fresh, no_jump).granted);
  EXPECT_FALSE(authority.heartbeat({pilot, 104, 1500, authority.generation()}, fresh, no_jump));
  ASSERT_TRUE(authority.request({peer, 1, 1500}, {false, 7}, fresh, no_jump).granted);
  EXPECT_FALSE(authority.heartbeat({pilot, 105, 1500, authority.generation()}, fresh, no_jump));
}

TEST(FlightAuthority, RebootAndFieldGatesPrecedeTimestampConversion)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority;
  const auto unreadable = [] {ADD_FAILURE() << "Stamp read too early"; return 0;};
  EXPECT_FALSE(authority.request({pilot, 1, 299}, {false, 7}, unreadable, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 1, 300}, {false, 7}, stamp, no_jump).granted);
  std::string reason;
  EXPECT_FALSE(authority.authorize({"", 2, 0, authority.generation()}, unreadable, true, reason));
  EXPECT_EQ(reason, "飞控重启/恢复进行中，禁止飞行和原点命令");
  EXPECT_FALSE(authority.authorize({"", 2, 0, authority.generation()}, unreadable, false, reason));
  EXPECT_EQ(reason, "命令来源不能为空");
  EXPECT_FALSE(authority.authorize({pilot, 2, 49, authority.generation()}, unreadable, false, reason));
  EXPECT_EQ(reason, "命令有效期超出允许范围");
  EXPECT_FALSE(authority.authorize({pilot, 2, 50, authority.generation()}, [] {return 0;}, false, reason));
  EXPECT_EQ(reason, "命令时间戳无效");
  EXPECT_TRUE(authority.authorize({pilot, 2, 50, authority.generation()}, stamp, false, reason));
  ASSERT_TRUE(authority.request({pilot, 2, 300, authority.generation()}, {true, 7}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.authorize({pilot, 3, 50, authority.generation()}, stamp, false, reason));
  EXPECT_EQ(reason, "地面站本地时间基准未建立，请重新申请控制权");
  ASSERT_TRUE(authority.request({pilot, 3, 300}, {false, 7}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.authorize({pilot, 2, 50, authority.generation()}, stamp, false, reason));
  EXPECT_EQ(reason, "命令序号重复或乱序");
}

TEST(FlightAuthority, ANewGrantRejectsOldTrafficBeforeSpendingItsSequences)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority(2.0, 1000);
  ASSERT_TRUE(authority.request({pilot, 1, 300}, {false, 7}, stamp, no_jump).granted);
  const auto old = authority.generation();
  ASSERT_NE(old, 0U);
  Clock::time += 300ms;
  ASSERT_TRUE(authority.heartbeat({pilot, 2, 300, old}, stamp, no_jump));
  const auto current = authority.generation();
  ASSERT_NE(current, old);
  std::string reason;
  EXPECT_FALSE(authority.authorize({pilot, 100, 500, old}, stamp, false, reason));
  EXPECT_FALSE(authority.authorize({pilot, 100, 500, 0}, stamp, false, reason));
  EXPECT_TRUE(authority.authorize({pilot, 1, 500, current}, stamp, false, reason));
  EXPECT_FALSE(authority.heartbeat({pilot, 100, 5000, old}, stamp, no_jump));
  EXPECT_FALSE(authority.request({pilot, 100, 300, old}, {true, 7}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.request({pilot, 100, 300}, {true, 7, 1}, stamp, no_jump).granted);
  EXPECT_EQ(authority.remaining_ms(), 300U);
  EXPECT_TRUE(authority.heartbeat({pilot, 3, 500, current}, stamp, no_jump));
  EXPECT_EQ(authority.remaining_ms(), 500U);
}

TEST(FlightAuthority, CancellationFencesOnlyTheMatchingUnansweredApplication)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority;
  EXPECT_FALSE(authority.request({pilot, 1, 300}, {false, 0}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.request({pilot, 2, 300}, {true, 7, 1}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.request({pilot, 1, 300}, {false, 7}, stamp, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 3, 300}, {false, 7}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.request({pilot, 4, 300}, {true, 7}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.request({pilot, 4, 300}, {true, 7, 1}, stamp, no_jump).granted);
  EXPECT_TRUE(authority.request({pilot, 4, 300}, {true, 7, 3}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.active());
}

TEST(FlightAuthority, EarlyCancellationsFenceOnlyTheirApplicationsAcrossExpiry)
{
  for (const bool expired : {false, true}) {
    Clock::time = Clock::time_point{} + 10s;
    Authority authority;
    ASSERT_TRUE(authority.request({pilot, 1, 300}, {false, 7}, stamp, no_jump).granted);
    const auto original = authority.generation();
    if (expired) {Clock::time += 300ms;}
    // The second cancellation may reach the server first. Neither releases the old owner.
    for (const auto seq : {14U, 11U, 11U}) {
      EXPECT_FALSE(authority.request({pilot, seq, 300}, {true, 7, seq - 1}, stamp, no_jump).granted);
    }
    EXPECT_EQ(authority.active(), !expired);
    EXPECT_EQ(authority.generation(), original);
    if (!expired) {
      EXPECT_TRUE(authority.heartbeat({pilot, 2, 300, original}, stamp, no_jump));
      Clock::time += 300ms;
    }
    for (const auto seq : {10U, 13U, 10U}) {
      EXPECT_FALSE(authority.request({pilot, seq, 300}, {false, 7}, stamp, no_jump).granted);
    }
    EXPECT_FALSE(authority.active());
    EXPECT_EQ(authority.generation(), original);
    ASSERT_TRUE(authority.request({pilot, 12, 300}, {false, 7}, stamp, no_jump).granted);
    const auto current = authority.generation();
    Clock::time += 300ms;
    EXPECT_FALSE(authority.request({pilot, 13, 300}, {false, 7}, stamp, no_jump).granted);
    EXPECT_TRUE(authority.heartbeat({pilot, 14, 300, current}, stamp, no_jump));
    EXPECT_NE(authority.generation(), current);
  }
}

TEST(FlightAuthority, CancellationNeverReservesAnotherInstancesSequence)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority;
  EXPECT_FALSE(authority.request({pilot, 11, 300}, {true, 7, 10}, stamp, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 10, 300}, {false, 8}, stamp, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 11, 300, authority.generation()}, {true, 8}, stamp, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 9, 300}, {false, 7}, stamp, no_jump).granted);
  Clock::time += 300ms;
  EXPECT_FALSE(authority.request({pilot, 10, 300}, {false, 7}, stamp, no_jump).granted);
  EXPECT_TRUE(authority.request({pilot, 12, 300}, {false, 7}, stamp, no_jump).granted);
}

TEST(FlightAuthority, WithdrawalFencesUnansweredRetriesInEveryDeliveryOrder)
{
  Clock::time = Clock::time_point{} + 10s;
  int order[] = {1, 2, 3};
  do {
    Authority authority(2., 100);
    SCOPED_TRACE(::testing::Message() << order[0] << order[1] << order[2]);
    for (const std::uint64_t sequence : order) {
      // 1 applies, 2 retries the same unresolved application, 3 withdraws both.
      authority.request(
        {pilot, sequence, 1500}, {sequence == 3, 7, sequence == 1 ? 0U : 1U}, stamp, no_jump);
    }
    EXPECT_FALSE(authority.active());
    ASSERT_TRUE(authority.request({pilot, 4, 1500}, {false, 7}, stamp, no_jump).granted);
    const auto current = authority.generation();
    EXPECT_FALSE(authority.request({pilot, 6, 1500}, {true, 7, 1}, stamp, no_jump).granted);
    EXPECT_TRUE(authority.heartbeat({pilot, 5, 1500, current}, stamp, no_jump));
    EXPECT_TRUE(authority.controls(pilot, current));
  } while (std::next_permutation(order, order + 3));
}

TEST(FlightAuthority, RetryCanArriveFirstAndItsLateWithdrawalCannotRevokeHeartbeatRecovery)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority;
  EXPECT_FALSE(authority.request({pilot, 2, 300}, {false, 7, 2}, stamp, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 2, 300}, {false, 7, 1}, stamp, no_jump).granted);
  const auto first = authority.generation();
  EXPECT_FALSE(authority.request({pilot, 1, 300}, {false, 7}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.request({pilot, 3, 300, first}, {false, 7, 1}, stamp, no_jump).granted);
  Clock::time += 300ms;
  ASSERT_TRUE(authority.heartbeat({pilot, 3, 300, first}, stamp, no_jump));
  const auto current = authority.generation();
  EXPECT_NE(current, first);
  EXPECT_FALSE(authority.request({pilot, 5, 300}, {true, 7, 1}, stamp, no_jump).granted);
  EXPECT_TRUE(authority.heartbeat({pilot, 4, 300, current}, stamp, no_jump));
}

TEST(FlightAuthority, WithdrawalSurvivesAnInterveningHeartbeatAndARefusedFirstAttempt)
{
  for (const bool delivered : {false, true}) {
    Clock::time = Clock::time_point{} + 10s;
    Authority authority;
    ASSERT_TRUE(authority.request({pilot, 1, 300}, {false, 7}, stamp, no_jump).granted);
    const auto current = authority.generation();
    if (delivered) {
      EXPECT_FALSE(authority.request({pilot, 10, 300}, {false, 7}, stamp, no_jump).granted);
    }
    EXPECT_FALSE(authority.request({pilot, 14, 300}, {true, 7, 10}, stamp, no_jump).granted);
    EXPECT_TRUE(authority.heartbeat({pilot, 11, 300, current}, stamp, no_jump));
    Clock::time += 300ms;
    EXPECT_FALSE(authority.request({pilot, 13, 300}, {false, 7, 10}, stamp, no_jump).granted);
    EXPECT_FALSE(authority.active());
    EXPECT_TRUE(authority.request({pilot, 15, 300}, {false, 7}, stamp, no_jump).granted);
  }
}

TEST(FlightAuthority, WithdrawalMatchesTheKnownGrantOrAnUnansweredReplacement)
{
  for (const bool replace : {false, true}) {
    Clock::time = Clock::time_point{} + 10s;
    Authority authority(2., 40);
    ASSERT_TRUE(authority.request({pilot, 1, 1500}, {false, 7}, stamp, no_jump).granted);
    ASSERT_TRUE(authority.heartbeat({pilot, 2, 1500, 41}, stamp, no_jump));
    Clock::time += 1200ms;
    ASSERT_FALSE(authority.request({pilot, 3, 1500}, {false, 7}, stamp, no_jump).granted);
    if (replace) {
      Clock::time += 300ms;
      ASSERT_TRUE(authority.request({pilot, 4, 1500}, {false, 7, 3}, stamp, no_jump).granted);
    }
    EXPECT_EQ(authority.generation(), replace ? 42U : 41U);
    ASSERT_TRUE(authority.request({pilot, 5, 1500, 41}, {true, 7, 3}, stamp, no_jump).granted);
    EXPECT_TRUE(authority.owner().empty());
    EXPECT_FALSE(authority.request({pilot, 4, 1500}, {false, 7, 3}, stamp, no_jump).granted);
  }
}

TEST(FlightAuthority, WithdrawalWithTwoCandidatesDoesNotAffectAnUnrelatedGrant)
{
  for (const bool restarted : {false, true}) {
    Clock::time = Clock::time_point{} + 10s;
    Authority authority(2., 40);
    ASSERT_TRUE(authority.request({pilot, 1, 300}, {false, 7}, stamp, no_jump).granted);
    Clock::time += 300ms;
    ASSERT_TRUE(authority.request({pilot, 3, 300}, {false, restarted ? 8U : 7U}, stamp, no_jump).granted);
    const auto first = restarted ? 3U : 5U;
    EXPECT_FALSE(authority.request({pilot, 7, 300, 41}, {true, 7, first}, stamp, no_jump).granted);
    ASSERT_TRUE(authority.heartbeat({pilot, 4, 300, 42}, stamp, no_jump));
    Clock::time += 300ms;
    EXPECT_FALSE(authority.request({pilot, 6, 300}, {false, 7, first}, stamp, no_jump).granted);
    EXPECT_TRUE(authority.request({pilot, 8, 300}, {false, 7}, stamp, no_jump).granted);
  }
}

TEST(FlightAuthority, GrantSequenceNamesOnlyTheEventThatEstablishedTheCurrentTerm)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority(2., 40);
  EXPECT_EQ(authority.grant_sequence(), 0U);
  // Retry 2 of unanswered application 1 is the first to reach the server.
  ASSERT_TRUE(authority.request({pilot, 2, 300}, {false, 7, 1}, stamp, no_jump).granted);
  EXPECT_EQ(authority.grant_sequence(), 2U);
  EXPECT_FALSE(authority.request({pilot, 3, 300}, {false, 7}, stamp, no_jump).granted);
  ASSERT_TRUE(authority.request({pilot, 4, 300, 41}, {false, 7}, stamp, no_jump).granted);
  ASSERT_TRUE(authority.heartbeat({pilot, 5, 300, 41}, stamp, no_jump));
  EXPECT_EQ(authority.grant_sequence(), 2U);
  Clock::time += 300ms;
  ASSERT_TRUE(authority.heartbeat({pilot, 6, 300, 41}, stamp, no_jump));
  ASSERT_TRUE(authority.request({pilot, 7, 300, 42}, {false, 7}, stamp, no_jump).granted);
  EXPECT_EQ(authority.grant_sequence(), 6U);
  Clock::time += 300ms;
  ASSERT_TRUE(authority.request({pilot, 8, 300, 42}, {false, 7}, stamp, no_jump).granted);
  EXPECT_EQ(authority.grant_sequence(), 8U);
  ASSERT_TRUE(authority.request({pilot, 9, 300, 43}, {true, 7}, stamp, no_jump).granted);
  EXPECT_EQ(authority.grant_sequence(), 0U);
}

TEST(FlightAuthority, FixedNameRestartsUseAnIndependentInstanceAndANewGrant)
{
  Clock::time = Clock::time_point{} + 10s;
  Authority authority(2.0, 77);
  ASSERT_TRUE(authority.request({pilot, 90, 300}, {false, 7}, stamp, no_jump).granted);
  const auto old = authority.generation();
  std::string reason;
  ASSERT_TRUE(authority.authorize({pilot, 44, 300, old}, stamp, false, reason));
  EXPECT_FALSE(authority.request({pilot, 1, 300}, {false, 8}, stamp, no_jump).granted);
  Clock::time += 300ms;
  ASSERT_TRUE(authority.request({pilot, 2, 300}, {false, 8}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.request({pilot, 91, 300, old}, {true, 7}, stamp, no_jump).granted);
  EXPECT_FALSE(authority.authorize({pilot, 45, 300, old}, stamp, false, reason));
  EXPECT_TRUE(authority.authorize({pilot, 1, 300, authority.generation()}, stamp, false, reason));
  Authority restarted(2.0, 200);
  ASSERT_TRUE(restarted.request({pilot, 1, 300}, {false, 8}, stamp, no_jump).granted);
  EXPECT_FALSE(restarted.authorize({pilot, 2, 300, authority.generation()}, stamp, false, reason));
}
}  // namespace onboard_control
