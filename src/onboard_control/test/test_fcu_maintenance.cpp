/** @file test_fcu_maintenance.cpp
 * @brief Exercise FCU maintenance schedules and late replies without ROS or wall-clock sleeps.
 */
#include <gtest/gtest.h>

#include "onboard_control/message_intervals.hpp"

namespace onboard_control
{
namespace
{
using namespace std::chrono_literals;
using Admission = MessageIntervals::Admission;
using Action = MessageIntervals::Action;
constexpr auto yes = [] {return true;};
constexpr auto no = [] {return false;};
const auto start = MessageIntervals::Time{} + 10s;
const CommandIdentity rates{"pilot", 7, "set_rates"};
}  // namespace

TEST(MessageIntervals, ManualTicketJoinsOneRequiredChainAndOptionalFeedbackNeverBlocks)
{
  MessageIntervals intervals;
  ASSERT_TRUE(intervals.start_automatic(start, yes));
  EXPECT_EQ(intervals.request(rates), Admission::kJoin);
  EXPECT_EQ(MessageIntervals::first().id, 32U);
  EXPECT_EQ(MessageIntervals::first().hz, 100.0F);
  for (auto id : {31U, 105U, 1U, 33U, 245U}) {
    auto next = intervals.acknowledge(1, 1, yes);
    ASSERT_EQ(next.action, Action::kSend);
    EXPECT_EQ(next.stream.id, id);
    EXPECT_FALSE(next.ticket);
    EXPECT_FALSE(intervals.configured());
  }
  auto final = intervals.acknowledge(1, 1, yes);
  ASSERT_EQ(final.action, Action::kComplete);
  EXPECT_EQ(final.stream.id, 83U);
  EXPECT_EQ(final.stream.hz, 50.0F);
  ASSERT_TRUE(final.ticket);
  EXPECT_EQ(final.ticket->sequence, rates.sequence);
  EXPECT_TRUE(intervals.configured());
  EXPECT_EQ(intervals.request(rates), Admission::kConfigured);
  EXPECT_FALSE(intervals.start_automatic(start + 1h, yes));
}

TEST(MessageIntervals, OnlyRejectedAutomaticSetupNeedsRetryDelayAndResetDropsOldReplies)
{
  MessageIntervals intervals;
  ASSERT_FALSE(intervals.start_automatic(start, no));
  ASSERT_TRUE(intervals.start_automatic(start, yes));
  auto rejected = intervals.acknowledge(1, 1, no);
  EXPECT_EQ(rejected.action, Action::kRejected);
  EXPECT_FALSE(rejected.ticket);
  EXPECT_FALSE(intervals.start_automatic(start + 5s - 1ns, yes));
  EXPECT_TRUE(intervals.start_automatic(start + 5s, yes));
  EXPECT_FALSE(intervals.start_automatic(start + 1h, yes));
  intervals.reset();
  ASSERT_TRUE(intervals.start_automatic(start + 5s, yes));
  int reads = 0;
  auto read = [&reads] {++reads; return true;};
  EXPECT_EQ(intervals.acknowledge(1, 2, read).action, Action::kIgnore);
  EXPECT_EQ(reads, 0);
  EXPECT_EQ(intervals.acknowledge(2, 2, read).stream.id, 31U);
  EXPECT_EQ(reads, 1);
  EXPECT_EQ(intervals.request(rates), Admission::kJoin);
  rejected = intervals.acknowledge(2, 2, no);
  ASSERT_EQ(rejected.action, Action::kRejected);
  ASSERT_TRUE(rejected.ticket);
  EXPECT_EQ(rejected.stream.id, 31U);
  EXPECT_EQ(intervals.request(rates), Admission::kStart);
}
}  // namespace onboard_control
