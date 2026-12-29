/** @file test_fcu_observations.cpp
 * @brief Pin State and ExtendedState transitions, independent freshness and battery evidence.
 */
#include <gtest/gtest.h>

#include <limits>

#include "onboard_control/fcu_observations.hpp"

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
using Fcu = FcuObservations<Clock>;
using Phase = LandedState;
using Event = LandingEvent;
constexpr auto unknown = static_cast<Phase>(0);
}  // namespace

TEST(FcuObservations, CombinedChangesAndUnchangedFramesUseTheLatestReceiptTime)
{
  Clock::time = Clock::time_point{} + 10s;
  Fcu fcu;
  auto edge = fcu.observe_state(true, true, "GUIDED");
  EXPECT_TRUE(edge.changed && edge.connected && edge.armed);
  EXPECT_FALSE(edge.disconnected || edge.disarmed);
  EXPECT_TRUE(fcu.state().armed_guided());
  Clock::time += 2s;
  edge = fcu.observe_state(true, true, "GUIDED");
  EXPECT_FALSE(edge.changed || edge.connected || edge.armed || edge.disconnected || edge.disarmed);
  EXPECT_EQ(fcu.state().received, Clock::time);
  edge = fcu.observe_state(true, true, "LOITER");
  EXPECT_TRUE(edge.changed);
  EXPECT_FALSE(edge.armed || edge.connected || fcu.state().armed_guided());
  edge = fcu.observe_state(false, false, "LOITER");
  EXPECT_TRUE(edge.changed && edge.disconnected && edge.disarmed);
  EXPECT_FALSE(edge.connected || edge.armed);
}

TEST(FcuObservations, LandingNotificationsPreserveInitialUnknownAndInFlightTransitions)
{
  Clock::time = Clock::time_point{} + 1s;
  Fcu first;
  EXPECT_EQ(first.observe_landing(Phase::kGround), Event::kInitialGround);
  EXPECT_EQ(first.observe_landing(Phase::kGround), Event::kNone);
  Fcu flying;
  EXPECT_EQ(flying.observe_landing(Phase::kLanding), Event::kInitialAir);
  EXPECT_EQ(flying.observe_landing(unknown), Event::kNone);
  EXPECT_TRUE(flying.landing().airborne);
  EXPECT_EQ(flying.observe_landing(Phase::kGround), Event::kLanded);
  Fcu fcu;
  EXPECT_EQ(fcu.observe_landing(unknown), Event::kNone);
  EXPECT_EQ(fcu.observe_landing(Phase::kGround), Event::kNone);
  EXPECT_EQ(fcu.observe_landing(Phase::kTakeoff), Event::kTakeoff);
  EXPECT_EQ(fcu.observe_landing(Phase::kAir), Event::kNone);
  EXPECT_EQ(fcu.observe_landing(Phase::kLanding), Event::kNone);
  fcu.clear_airborne_after_disarm();
  EXPECT_FALSE(fcu.landing().airborne || fcu.landing().on_ground);
  EXPECT_EQ(fcu.observe_landing(Phase::kGround), Event::kNone);
}

TEST(FcuObservations, GroundRequiresFreshDisarmedStateAndExtendedState)
{
  const auto start = Clock::time = Clock::time_point{} + 1s;
  Fcu fcu;
  fcu.observe_landing(Phase::kGround);
  fcu.observe_state(true, true, "GUIDED");
  EXPECT_FALSE(fcu.fresh_on_ground(start, 2., 3s));
  fcu.observe_state(true, false, "GUIDED");
  EXPECT_TRUE(fcu.fresh_on_ground(start + 2s, 2., 3s));
  EXPECT_FALSE(fcu.state().missing_or_stale(start + 2s, 2.));
  EXPECT_FALSE(fcu.fresh_on_ground(start + 2s + 1ns, 2., 3s));
  EXPECT_TRUE(fcu.state().missing_or_stale(start + 2s + 1ns, 2.));
  Clock::time += 2s;
  fcu.observe_state(true, false, "STABILIZE");
  EXPECT_TRUE(fcu.fresh_on_ground(start + 3s, 2., 3s));
  EXPECT_FALSE(fcu.fresh_on_ground(start + 3s + 1ns, 2., 3s));
}

TEST(FcuObservations, DisconnectAndBootRevokeGroundAtDifferentBoundaries)
{
  Clock::time = Clock::time_point{} + 1s;
  Fcu fcu;
  fcu.observe_state(true, false, "STABILIZE");
  fcu.observe_landing(Phase::kGround);
  fcu.revoke_ground_after_boot();
  EXPECT_FALSE(fcu.landing().on_ground);
  EXPECT_EQ(fcu.landing().received, Clock::time);
  EXPECT_EQ(fcu.observe_landing(Phase::kAir), Event::kTakeoff);
  fcu.observe_state(false, false, "STABILIZE");
  fcu.forget_landing_on_disconnect();
  EXPECT_EQ(fcu.landing().received, Clock::time_point{});
  EXPECT_TRUE(fcu.landing().airborne);
  EXPECT_EQ(fcu.observe_landing(Phase::kGround), Event::kLanded);
  EXPECT_FALSE(fcu.fresh_on_ground(Clock::time, 2., 3s));
}

TEST(FcuObservations, BatteryVoltageValidityDoesNotEraseRawValues)
{
  Clock::time = Clock::time_point{} + 5s;
  Fcu fcu;
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  fcu.observe_battery(true, 15., nan, nan);
  const auto & battery = fcu.battery();
  EXPECT_FALSE(battery.valid(Clock::time, false));
  EXPECT_TRUE(battery.valid(Clock::time + 5s, true));
  EXPECT_FALSE(battery.valid(Clock::time + 5s + 1ns, true));
  fcu.invalidate_battery();
  EXPECT_FALSE(battery.valid(Clock::time, true));
  EXPECT_DOUBLE_EQ(battery.voltage, 15.);
  EXPECT_TRUE(std::isnan(battery.current));
  EXPECT_TRUE(std::isnan(battery.percentage));
  for (const double voltage : {nan, -1., 0., std::numeric_limits<double>::infinity()}) {
    fcu.observe_battery(true, voltage, -2., .3);
    EXPECT_FALSE(battery.valid(Clock::time, true));
  }
}
}  // namespace onboard_control
