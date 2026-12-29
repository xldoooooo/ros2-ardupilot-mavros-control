/** @file test_fcu_session.cpp
 * @brief Replay requested and external FCU boots, deferred replies and recovery evidence.
 */
#include <gtest/gtest.h>

#include "onboard_control/fcu_session.hpp"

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

using Session = FcuSession<int, Clock>;
using Action = Session::Action;
const CommandIdentity command{"pilot", 7, "reboot_fcu"};
constexpr auto matches = [](int a, int b) {return a > 0 && a == b;};
}  // namespace

TEST(FcuSession, RequestedBootFreezesOriginAndSeparatesLateAckFromSessionReplies)
{
  Clock::time = Clock::time_point{} + 10s;
  Session session;
  ASSERT_FALSE(session.observe_clock(100'000'000'000));
  session.observe_origin(1, matches);
  session.request_reboot(command, Clock::now());
  EXPECT_EQ(session.action(Clock::now(), false, true), Action::kWait);
  session.observe_origin(0, matches);
  EXPECT_EQ(session.action(Clock::now(), false, true), Action::kWait);
  session.observe_origin(2, matches);
  EXPECT_EQ(session.action(Clock::now(), false, true), Action::kSend);
  const auto ticket = session.mark_sent();
  EXPECT_TRUE(session.accepts_ack(ticket));
  EXPECT_EQ(session.action(Clock::now(), false, true), Action::kWait);
  session.observe_origin(3, matches);
  EXPECT_EQ(session.saved_origin(), 2);
  const auto generation = session.generation();
  session.invalidate_session();
  EXPECT_NE(session.generation(), generation);
  EXPECT_TRUE(session.accepts_ack(ticket));
  ASSERT_TRUE(session.observe_clock(1'000'000'000));
  EXPECT_FALSE(session.accepts_ack(ticket));
  ASSERT_TRUE(session.command());
  EXPECT_EQ(session.command()->sequence, command.sequence);
  session.observe_origin(4, matches);
  EXPECT_EQ(session.saved_origin(), 2);
  session.finish();
  EXPECT_FALSE(session.active());
  session.request_reboot(command, Clock::now());
  session.observe_origin(5, matches);
  const auto replacement = session.mark_sent();
  EXPECT_FALSE(session.accepts_ack(ticket));
  EXPECT_TRUE(session.accepts_ack(replacement));
}

TEST(FcuSession, PreparationFreshnessRetryAndTimeoutUseDistinctBoundaries)
{
  Clock::time = Clock::time_point{} + 10s;
  Session session;
  const auto start = Clock::now();
  EXPECT_FALSE(session.clock_fresh(start));
  session.observe_clock(100'000'000'000);
  session.request_reboot(command, start);
  session.record_query();
  EXPECT_EQ(session.action(start + 3s - 1ns, false, true), Action::kWait);
  EXPECT_EQ(session.action(start + 3s, false, true), Action::kSend);
  EXPECT_EQ(session.action(start + 3s, false, false), Action::kCancelSend);
  EXPECT_EQ(session.action(start + 3s + 1ns, false, true), Action::kCancelSend);
  session.mark_sent();
  EXPECT_EQ(session.action(start + 90s, false, true), Action::kWait);
  EXPECT_EQ(session.action(start + 90s + 1ns, false, true), Action::kTimeout);
  EXPECT_EQ(session.action(start + 91s, true, true), Action::kAbortArmed);
  EXPECT_FALSE(session.query_due(start + 2s));
  EXPECT_TRUE(session.query_due(start + 2s + 1ns));
  ASSERT_TRUE(session.observe_clock(1'000'000'000));
  EXPECT_TRUE(session.query_due(start));
  EXPECT_TRUE(session.restore_due(start));
  session.record_restore(start);
  EXPECT_FALSE(session.restore_due(start + 2s));
  EXPECT_TRUE(session.restore_due(start + 2s + 1ns));
}

/** An intervening unknown ground state must restart the entire two-second interval. */
TEST(FcuSession, RecoveryCountsOnlyContinuousGroundEvidence)
{
  const auto start = Clock::time = Clock::time_point{} + 10s;
  Session session;
  ASSERT_FALSE(session.observe_clock(100'000'000'000));
  ASSERT_TRUE(session.observe_clock(1'000'000'000));
  session.observe_parameter("GUID_OPTIONS");
  session.observe_parameter("MOT_THST_HOVER");
  const auto first = start + 10ms;
  Session::RecoveryEvidence samples{first, first, true, {true, first}, {true, first}, true, true, false};
  ASSERT_FALSE(session.stable(first, samples, 5.0));
  EXPECT_EQ(session.action(first + 1s, false, false), Action::kWait);
  const auto resumed = Clock::time = first + 1500ms;
  ASSERT_FALSE(session.observe_clock(2'500'000'000));
  ASSERT_EQ(session.action(resumed, false, true), Action::kCheckRecovery);
  EXPECT_FALSE(session.stable(resumed, samples, 5.0));
  EXPECT_FALSE(session.stable(resumed + 2s - 1ns, samples, 5.0));
  EXPECT_TRUE(session.stable(resumed + 2s, samples, 5.0));
  session.invalidate_session();
  EXPECT_FALSE(session.stable(resumed + 2s, samples, 5.0));
}

TEST(FcuSession, ExternalRollbackRequiresFreshEvidenceAfterDetection)
{
  Clock::time = Clock::time_point{} + 10s;
  Session session;
  session.observe_parameter("GUID_OPTIONS");
  EXPECT_FALSE(session.observe_clock(100'000'000'000));
  EXPECT_FALSE(session.observe_clock(30'000'000'001));
  EXPECT_FALSE(session.observe_clock(29'000'000'002));
  EXPECT_FALSE(session.observe_clock(31'000'000'000));
  EXPECT_FALSE(session.observe_clock(0));
  ASSERT_TRUE(session.observe_clock(30'000'000'000));
  EXPECT_FALSE(session.command());
  EXPECT_EQ(session.action(Clock::now(), false, true), Action::kCheckRecovery);
  const auto detected = session.detected();
  Clock::time += 1s;
  EXPECT_FALSE(session.observe_clock(1'000'000'000));
  EXPECT_EQ(session.detected(), detected);
  session.observe_parameter("MOT_THST_HOVER");
  EXPECT_FALSE(session.parameters_seen());
  session.observe_parameter("GUID_OPTIONS");
  EXPECT_TRUE(session.parameters_seen());
  const auto now = Clock::now();
  Session::RecoveryEvidence evidence{now, now, true, {true, now}, {true, detected}, true, true, false};
  EXPECT_FALSE(session.stable(now, evidence, 5.0));
  evidence.velocity.received = now;
  EXPECT_FALSE(session.stable(now + 1s, evidence, 5.0));
  EXPECT_FALSE(session.stable(now + 3s - 1ns, evidence, 5.0));
  EXPECT_TRUE(session.stable(now + 3s, evidence, 5.0));
  EXPECT_FALSE(session.stable(now + 3s + 1ns, evidence, 5.0));
}
}  // namespace onboard_control
