/** @file test_fcu_maintenance.cpp
 * @brief Exercise FCU maintenance schedules and late replies without ROS or wall-clock sleeps.
 */
#include <gtest/gtest.h>

#include <stdexcept>

#include "onboard_control/message_intervals.hpp"
#include "onboard_control/thrust_parameters.hpp"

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
struct Clock
{
  using time_point = std::chrono::steady_clock::time_point;
  inline static time_point time{};
  inline static int samples{0};
  static time_point now() {++samples; return time;}
};
using Parameters = ThrustParameters<Clock>;
using Update = Parameters::Update;
constexpr auto observe = [](std::string_view) {};
constexpr auto set_hover = [](double value) {return value > 0.0 && value < 1.0;};
constexpr auto decode = [](bool available) -> std::optional<Parameters::Values> {
    if (!available) {return std::nullopt;}
    return Parameters::Values{8, 0.25};
  };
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

TEST(ThrustParameters, StartupRequestsOnlyMissingNamesAndCountsOnlyDispatchedPulls)
{
  Parameters params;
  EXPECT_FALSE(params.priority(start, false, yes));
  params.connected(start);
  EXPECT_FALSE(params.priority(start, false, no));
  auto round = params.priority(start, false, yes);
  ASSERT_TRUE(round);
  EXPECT_EQ(round->number, 1U);
  EXPECT_STREQ(round->names[0], "GUID_OPTIONS");
  EXPECT_STREQ(round->names[1], "MOT_THST_HOVER");
  EXPECT_EQ(params.event("GUID_OPTIONS", std::int64_t{8}, observe, set_hover), Update::kNone);
  EXPECT_FALSE(params.priority(start + 1s - 1ns, false, yes));
  for (unsigned int i = 1; i <= 3; ++i) {
    round = params.priority(start + i * 1s, false, yes);
    ASSERT_TRUE(round);
    EXPECT_EQ(round->number, i + 1);
    EXPECT_EQ(round->names[0], nullptr);
    EXPECT_STREQ(round->names[1], "MOT_THST_HOVER");
  }
  EXPECT_FALSE(params.priority(start + 4s, false, yes));
  EXPECT_FALSE(params.pull(no));
  EXPECT_THROW(params.pull([]() -> bool {throw std::runtime_error("send");}), std::runtime_error);
  EXPECT_TRUE(params.pull(yes));
  EXPECT_FALSE(params.pull(yes));
  params.reset(start);
  EXPECT_TRUE(params.pull(yes));
  EXPECT_TRUE(params.priority(start + 10s, false, yes));
  params.reset(start);
  EXPECT_FALSE(params.priority(start + 10s + 1ns, false, yes));
}

TEST(ThrustParameters, EventTypeErrorsRevokeOneValueAndOnlyTypedEventsProvideRecoveryEvidence)
{
  Parameters params;
  int seen = 0;
  auto record = [&seen](std::string_view) {++seen;};
  auto event = [&](std::string_view name, Parameters::Value value) {
      return params.event(name, value, record, set_hover);
    };
  EXPECT_EQ(event("OTHER", 0.3), Update::kNone);
  EXPECT_EQ(event("GUID_OPTIONS", std::int64_t{8}), Update::kNone);
  EXPECT_EQ(event("MOT_THST_HOVER", 0.2), Update::kVerified);
  EXPECT_TRUE(params.verified());
  EXPECT_EQ(event("GUID_OPTIONS", 8.0), Update::kBadType);
  EXPECT_FALSE(params.verified());
  EXPECT_EQ(seen, 2);
  EXPECT_EQ(event("MOT_THST_HOVER", 0.3), Update::kNone);
  EXPECT_EQ(event("GUID_OPTIONS", std::int64_t{0}), Update::kBitDisabled);
  EXPECT_EQ(event("MOT_THST_HOVER", -1.0), Update::kBitDisabled);
  EXPECT_EQ(event("GUID_OPTIONS", std::int64_t{8}), Update::kInvalidHover);
  EXPECT_FALSE(params.verified());
  EXPECT_EQ(event("MOT_THST_HOVER", 0.2), Update::kVerified);
  EXPECT_EQ(event("MOT_THST_HOVER", 0.3), Update::kNone);
  EXPECT_TRUE(params.verified());
}

TEST(ThrustParameters, PendingReadsSurviveResetsButStaleValuesAreNeverDecoded)
{
  Parameters params;
  params.connected(start);
  Clock::samples = 0;
  Clock::time = start + 2s + 10ms;
  EXPECT_FALSE(params.start_check(start + 2s - 1ns, 2.0, yes));
  EXPECT_FALSE(params.start_check(start + 2s, 2.0, no));
  EXPECT_EQ(Clock::samples, 0);
  auto revision = params.start_check(start + 2s, 2.0, yes);
  ASSERT_TRUE(revision);
  EXPECT_EQ(Clock::samples, 1);
  int reads = 0, decodes = 0;
  auto read = [&reads] {++reads; return true;};
  auto parse = [&decodes](bool ok) {++decodes; return decode(ok);};
  params.event("GUID_OPTIONS", std::int64_t{0}, observe, set_hover);
  EXPECT_EQ(params.complete_check(*revision, true, read, parse, set_hover), Update::kNone);
  EXPECT_EQ(reads, 1);
  EXPECT_EQ(decodes, 0);
  EXPECT_FALSE(params.start_check(Clock::time + 1s - 1ns, 2.0, yes));
  Clock::time += 1s;
  revision = params.start_check(Clock::time, 2.0, yes);
  ASSERT_TRUE(revision);
  params.reset(Clock::time);
  EXPECT_FALSE(params.start_check(start + 1h, 2.0, yes));
  EXPECT_EQ(params.complete_check(*revision, true, read, parse, set_hover), Update::kNone);
  EXPECT_EQ(reads, 2);
  EXPECT_EQ(decodes, 0);
  Clock::time += 2s;
  revision = params.start_check(Clock::time, 2.0, yes);
  ASSERT_TRUE(revision);
  EXPECT_EQ(params.complete_check(*revision, true, read, parse, set_hover), Update::kVerified);
  EXPECT_EQ(decodes, 1);
  EXPECT_TRUE(params.verified());
  EXPECT_FALSE(params.start_check(Clock::time + 5s - 1ns, 2.0, yes));
  Clock::time += 5s;
  revision = params.start_check(Clock::time, 2.0, yes);
  ASSERT_TRUE(revision);
  Clock::samples = 0;
  EXPECT_EQ(params.complete_check(*revision, true, no, decode, set_hover), Update::kNone);
  EXPECT_EQ(Clock::samples, 0);
  EXPECT_TRUE(params.verified());
}

TEST(ThrustParameters, IncompleteReadUsesCompletionClockAndSyncGraceIsExclusive)
{
  Parameters params;
  params.connected(start);
  Clock::time = start + 2s;
  auto revision = params.start_check(Clock::time, 2.0, yes);
  ASSERT_TRUE(revision);
  Clock::time = start + 60s - 1ns;
  EXPECT_EQ(params.complete_check(*revision, true, no, decode, set_hover), Update::kWaiting);
  revision = params.start_check(Clock::time, 2.0, yes);
  ASSERT_TRUE(revision);
  Clock::time += 1ns;
  EXPECT_EQ(params.complete_check(*revision, true, no, decode, set_hover), Update::kTimeout);
  EXPECT_FALSE(params.verified());
}
}  // namespace onboard_control
