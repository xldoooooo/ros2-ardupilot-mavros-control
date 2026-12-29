/** @file test_fcu_maintenance.cpp
 * @brief Exercise FCU maintenance schedules and late replies without ROS or wall-clock sleeps.
 */
#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "onboard_control/fcu_session.hpp"
#include "onboard_control/message_intervals.hpp"
#include "onboard_control/origin_confirmation.hpp"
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
// Startup outside reboot recovery requires cache values only.
constexpr auto no_events = [](std::string_view) {return false;};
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
struct Point
{
  double latitude, longitude, altitude;
};
using Origin = OriginConfirmation<Point, Clock>;
using Outcome = Origin::Action;
constexpr Point point{0., 0., 10.};
const CommandIdentity origin_command{"pilot", 9, "set_gp_origin"};
const Origin::Height unguarded{true, false, {}, {}, 0., 0., 0.5, 0.};
const Origin::Height guarded{true, true, start, start, 0.25, 0.25, 0.5, 0.05};
// Only tickets from the original pilot are admitted in these samples.
constexpr auto controls = [](const CommandIdentity & command) {return command.source == "pilot";};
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
    EXPECT_TRUE(next.tickets.empty());
    EXPECT_FALSE(intervals.configured());
  }
  auto final = intervals.acknowledge(1, 1, yes);
  ASSERT_EQ(final.action, Action::kComplete);
  EXPECT_EQ(final.stream.id, 83U);
  EXPECT_EQ(final.stream.hz, 50.0F);
  ASSERT_EQ(final.tickets.size(), 1U);
  EXPECT_EQ(final.tickets.front().sequence, rates.sequence);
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
  EXPECT_TRUE(rejected.tickets.empty());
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
  ASSERT_EQ(rejected.tickets.size(), 1U);
  EXPECT_EQ(rejected.tickets.front().sequence, rates.sequence);
  EXPECT_EQ(rejected.stream.id, 31U);
  EXPECT_EQ(intervals.request(rates), Admission::kStart);
}

TEST(ThrustParameters, StartupRequestsOnlyMissingNamesAndCountsOnlyDispatchedPulls)
{
  Parameters params;
  EXPECT_FALSE(params.priority(start, no_events, yes));
  params.connected(start);
  EXPECT_FALSE(params.priority(start, no_events, no));
  auto round = params.priority(start, no_events, yes);
  ASSERT_TRUE(round);
  EXPECT_EQ(round->number, 1U);
  EXPECT_STREQ(round->names[0], "GUID_OPTIONS");
  EXPECT_STREQ(round->names[1], "MOT_THST_HOVER");
  EXPECT_EQ(params.event("GUID_OPTIONS", std::int64_t{8}, observe, set_hover), Update::kNone);
  EXPECT_FALSE(params.priority(start + 1s - 1ns, no_events, yes));
  for (unsigned int i = 1; i <= 3; ++i) {
    round = params.priority(start + i * 1s, no_events, yes);
    ASSERT_TRUE(round);
    EXPECT_EQ(round->number, i + 1);
    EXPECT_EQ(round->names[0], nullptr);
    EXPECT_STREQ(round->names[1], "MOT_THST_HOVER");
  }
  EXPECT_FALSE(params.priority(start + 4s, no_events, yes));
  EXPECT_FALSE(params.pull(no));
  EXPECT_THROW(params.pull([]() -> bool {throw std::runtime_error("send");}), std::runtime_error);
  EXPECT_TRUE(params.pull(yes));
  EXPECT_FALSE(params.pull(yes));
  params.reset(start);
  EXPECT_TRUE(params.pull(yes));
  EXPECT_TRUE(params.priority(start + 10s, no_events, yes));
  params.reset(start);
  EXPECT_FALSE(params.priority(start + 10s + 1ns, no_events, yes));
}

/** A cache read must not spend recovery rounds without asking for the missing ParamEvents. */
TEST(ThrustParameters, VerifiedCacheDoesNotReplaceBootEvents)
{
  Parameters params;
  params.reset(start);
  Clock::time = start + 2s;
  const auto revision = params.start_check(Clock::time, 2.0, yes);
  ASSERT_TRUE(revision);
  ASSERT_EQ(params.complete_check(*revision, true, yes, decode, set_hover), Update::kVerified);
  FcuSession<Point, Clock> session;
  session.observe_clock(100000000000ULL);
  ASSERT_TRUE(session.observe_clock(500000000ULL));
  const auto missing = [&session](std::string_view name) {return session.needs_event(name);};
  auto round = params.priority(Clock::time, missing, yes);
  ASSERT_TRUE(round);
  EXPECT_STREQ(round->names[0], "GUID_OPTIONS");
  EXPECT_STREQ(round->names[1], "MOT_THST_HOVER");
  session.observe_parameter("GUID_OPTIONS");
  round = params.priority(Clock::time + 1s, missing, yes);
  ASSERT_TRUE(round);
  EXPECT_EQ(round->names[0], nullptr);
  EXPECT_STREQ(round->names[1], "MOT_THST_HOVER");
  session.observe_parameter("MOT_THST_HOVER");
  EXPECT_FALSE(params.priority(Clock::time + 2s, missing, yes));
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

TEST(OriginConfirmation, StartupEchoIsIdempotentButDisconnectedEchoIsNeverTrusted)
{
  Origin origin;
  Clock::samples = 0;
  auto submit = [&](Point value) {return origin.request(origin_command, value, unguarded, false, no);};
  origin.observe(point, false, true);
  ASSERT_TRUE(origin.observed());
  EXPECT_EQ(submit({2e-7, -2e-7, 10.5}).action, Outcome::kSucceeded);
  EXPECT_EQ(submit({2.01e-7, 0., 10.}).action, Outcome::kReject);
  EXPECT_EQ(submit({0., 0., 10.501}).action, Outcome::kReject);
  EXPECT_EQ(submit({0., 0., std::numeric_limits<double>::quiet_NaN()}).message, "GPS 原点经纬高非法");
  EXPECT_EQ(submit({91., 0., 10.}).message, "GPS 原点经纬高非法");
  origin.observe(point, false, false);
  EXPECT_FALSE(origin.observed());
  EXPECT_EQ(submit(point).message, "MAVROS GPS 原点订阅尚未就绪");
  EXPECT_EQ(Clock::samples, 0);
}

TEST(OriginConfirmation, RealEchoWinsAfterDeadlineAndUnguardedRequestsSkipAuthoritySampling)
{
  Origin origin;
  Clock::time = start;
  int calls = 0;
  auto lease = [&calls](const CommandIdentity &) {++calls; return false;};
  auto tick = [&](Clock::time_point now) {
      return origin.tick(now, unguarded, true, true, lease, no);
    };
  auto admission = origin.request(origin_command, point, unguarded, false, yes);
  ASSERT_EQ(admission.action, Outcome::kWrite);
  ASSERT_TRUE(admission.write);
  EXPECT_EQ(admission.write->altitude, 10.);
  EXPECT_EQ(origin.request(origin_command, point, unguarded, false, yes).action, Outcome::kReject);
  EXPECT_EQ(tick(start + 8s).action, Outcome::kWait);
  EXPECT_EQ(tick(start + 8s + 1ns).action, Outcome::kFailed);
  EXPECT_FALSE(origin.active());
  ASSERT_EQ(origin.request(origin_command, point, unguarded, false, yes).action, Outcome::kWrite);
  origin.observe(point, true, false);
  auto done = tick(start + 8s + 1ns);
  EXPECT_EQ(done.action, Outcome::kSucceeded);
  EXPECT_EQ(done.command.sequence, origin_command.sequence);
  EXPECT_EQ(calls, 0);
}

TEST(OriginConfirmation, BothHeightsMustAdvanceAndOnlyADatumChangeRestartsAgreement)
{
  Origin origin;
  std::string reason;
  auto height = guarded;
  origin.observe(point, true, false);
  EXPECT_FALSE(origin.height_ready(start, height, reason));
  height.local_time += 500ms;
  EXPECT_FALSE(origin.height_ready(start + 500ms, height, reason));
  origin.observe(point, true, false);
  height.external_time = height.local_time;
  EXPECT_TRUE(origin.height_ready(start + 500ms, height, reason));
  origin.observe({0., 0., 12.}, true, false);
  EXPECT_FALSE(origin.height_ready(start + 500ms, height, reason));
  height.local_time = height.external_time = start + 1s;
  EXPECT_TRUE(origin.height_ready(start + 1s, height, reason));
  height.external_z = 0.;
  EXPECT_FALSE(origin.height_ready(start + 1s, height, reason));
  EXPECT_EQ(reason, "高度基准不一致，飞控 Z=0.25 m，Odin Z=0 m");
  height.external_z = 0.25;
  EXPECT_FALSE(origin.height_ready(start + 1s, height, reason));
  EXPECT_FALSE(origin.height_ready(start + 1500ms + 1ns, height, reason));
  EXPECT_EQ(reason, "等待 Odin 与飞控本地定位更新");
}

TEST(OriginConfirmation, GuardedWriteWaitsForGroundAndSendsOnceUntilDisconnect)
{
  Origin origin;
  auto height = guarded;
  Clock::time = start;
  Clock::samples = 0;
  std::string reason;
  ASSERT_EQ(origin.request(origin_command, point, height, false, yes).action, Outcome::kQueued);
  EXPECT_FALSE(origin.ground_ready(height, reason));
  EXPECT_EQ(Clock::samples, 1);
  EXPECT_EQ(origin.tick(start, height, false, false, controls, no).action, Outcome::kWait);
  EXPECT_EQ(origin.tick(start, height, false, false, controls, yes).action, Outcome::kWait);
  height.local_time = height.external_time = start + 500ms;
  auto effect = origin.tick(start + 500ms, height, false, false, controls, yes);
  ASSERT_EQ(effect.action, Outcome::kWrite);
  ASSERT_TRUE(effect.write);
  EXPECT_EQ(effect.command.sequence, origin_command.sequence);
  EXPECT_EQ(origin.tick(start + 600ms, height, false, false, controls, yes).action, Outcome::kWait);
  origin.invalidate();
  EXPECT_TRUE(origin.active());
  int failed = 0;
  auto lost = [&](const CommandIdentity & ticket) {
      EXPECT_TRUE(origin.active());
      EXPECT_EQ(ticket.sequence, origin_command.sequence);
      ++failed;
    };
  origin.disconnected(false, lost);
  EXPECT_TRUE(origin.active());
  origin.disconnected(true, lost);
  EXPECT_FALSE(origin.active());
  origin.disconnected(true, lost);
  EXPECT_EQ(failed, 1);
}

/** Reacquiring with the same source must not resurrect a pending origin write. */
TEST(OriginConfirmation, GuardedWriteCarriesItsAdmittingGrant)
{
  Origin origin;
  Clock::time = start;
  auto ticket = origin_command;
  ticket.lease_generation = 1;
  ASSERT_EQ(origin.request(ticket, point, guarded, false, yes).action, Outcome::kQueued);
  ASSERT_EQ(origin.tick(start, guarded, false, false, controls, yes).action, Outcome::kWait);
  auto height = guarded;
  height.local_time = height.external_time = start + 500ms;
  const auto new_grant = [](const CommandIdentity & command) {
      return controls(command) && command.lease_generation == 2;
    };
  const auto result = origin.tick(start + 500ms, height, false, false, new_grant, yes);
  EXPECT_EQ(result.action, Outcome::kFailed);
  EXPECT_FALSE(result.write);
  EXPECT_EQ(result.command.lease_generation, ticket.lease_generation);
  EXPECT_FALSE(origin.active());
}

TEST(OriginConfirmation, GuardCancellationPrecedesGroundTimeoutAndDoesNotRenewAuthority)
{
  Origin origin;
  Clock::time = start;
  int probes = 0;
  auto lease = [&](const CommandIdentity &) {++probes; return false;};
  auto ground = [&] {++probes; return false;};
  EXPECT_EQ(origin.tick(start, guarded, false, false, lease, ground).action, Outcome::kWait);
  EXPECT_EQ(probes, 0);
  ASSERT_EQ(origin.request(origin_command, point, guarded, false, yes).action, Outcome::kQueued);
  auto result = origin.tick(start + 9s, guarded, true, true, lease, ground);
  EXPECT_EQ(result.action, Outcome::kFailed);
  EXPECT_EQ(result.message, "原点确认取消，控制权或飞控状态已变化");
  EXPECT_EQ(probes, 1);
  ASSERT_EQ(origin.request(origin_command, point, guarded, false, yes).action, Outcome::kQueued);
  result = origin.tick(start + 9s, guarded, false, false, controls, ground);
  EXPECT_EQ(result.message, "原点确认超时，缺少未解锁落地状态");
  EXPECT_EQ(probes, 2);
}
}  // namespace onboard_control
