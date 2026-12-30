/** @file test_flight_mission.cpp
 * @brief Replay task ownership, FCU replies and handovers on a deterministic clock.
 */
#include <gtest/gtest.h>

#include "onboard_control/flight_mission.hpp"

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
using Flight = FlightMission<Clock>;
const CommandIdentity first{"pilot", 11, "waypoints"}, second{"pilot", 12, "waypoints"};
}  // namespace

TEST(FlightMission, PreparationAndFinalHoldKeepDistinctTaskAndOutputLifetimes)
{
  Flight flight;
  flight.start_waypoints(first);
  EXPECT_TRUE(flight.matches(first));
  EXPECT_FALSE(flight.matches({"other", first.sequence, first.name}));
  EXPECT_FALSE(flight.matches(second));
  EXPECT_FALSE(flight.engaged());
  flight.waypoints_prepared();
  EXPECT_TRUE(flight.engaged());
  EXPECT_FALSE(flight.uses_attitude_control());
  flight.hold_waypoint();
  EXPECT_TRUE(flight.uses_attitude_control());
  EXPECT_TRUE(flight.reports_cancellation());
  flight.track_waypoints();
  flight.retire();
  EXPECT_FALSE(flight.matches(first));
  EXPECT_EQ(flight.mode(), FlightMode::kWaypoint);
  flight.hold_waypoint();
  EXPECT_EQ(flight.mode(), FlightMode::kHover);
  EXPECT_TRUE(flight.engaged());
  EXPECT_EQ(flight.command().sequence, first.sequence);
  flight.start_waypoints(second);
  EXPECT_FALSE(flight.matches(first));
  EXPECT_TRUE(flight.matches(second));
}

TEST(FlightMission, AReusedTicketCannotAdmitThePreviousClientsLateClimbReply)
{
  Flight flight;
  const CommandIdentity old{"pilot", 1, "takeoff", 42};
  const CommandIdentity current{"pilot", 1, "takeoff", 43};
  flight.start_takeoff(old, 1.);
  flight.retire();
  flight.start_takeoff(current, 1.);
  EXPECT_FALSE(flight.matches(old));
  EXPECT_TRUE(flight.matches(current));
}

TEST(FlightMission, TakeoffWaitsForBothPostArmSamplesAndRenewsClockOnAcceptance)
{
  Flight flight;
  const auto start = Clock::time = Clock::time_point{} + 1s;
  flight.start_takeoff({"pilot", 3, "takeoff"}, 101.);
  EXPECT_TRUE(flight.blocks_motion());
  EXPECT_TRUE(flight.engaged());
  EXPECT_FALSE(flight.uses_attitude_control());
  Clock::time += 1s;
  flight.await_post_arm_height();
  EXPECT_FALSE(flight.consume_post_arm_height(false, start + 2s, start + 2s));
  EXPECT_FALSE(flight.consume_post_arm_height(true, start + 1s, start + 2s));
  EXPECT_FALSE(flight.consume_post_arm_height(true, start + 2s, start + 1s));
  EXPECT_TRUE(flight.consume_post_arm_height(true, start + 2s, start + 2s));
  EXPECT_FALSE(flight.consume_post_arm_height(true, start + 3s, start + 3s));
  EXPECT_DOUBLE_EQ(flight.requested_height(), 101.);
  EXPECT_DOUBLE_EQ(flight.resolve_climb(1., .75), .25);
  EXPECT_FALSE(flight.ready_for_hover(true, true, 1., .2));
  EXPECT_TRUE(flight.timed_out(ActiveTask::kTakeoff, start + 2s, 1.));
  Clock::time = start + 2s;
  flight.takeoff_accepted();
  EXPECT_FALSE(flight.timed_out(ActiveTask::kTakeoff, start + 3s, 1.));
  EXPECT_TRUE(flight.timed_out(ActiveTask::kTakeoff, start + 3s + 1ns, 1.));
  EXPECT_FALSE(flight.ready_for_hover(false, true, 1., .2));
  EXPECT_FALSE(flight.ready_for_hover(true, false, 1., .2));
  EXPECT_FALSE(flight.ready_for_hover(true, true, .94, .2));
  EXPECT_TRUE(flight.ready_for_hover(true, true, .95, .2));
}

TEST(FlightMission, TakeoffFeedbackSurvivesRetirementForHandoverButNotANewAttempt)
{
  Flight flight;
  const ControllerParameters parameters;
  flight.start_takeoff({"pilot", 10, "takeoff"}, 1.);
  flight.resolve_climb(1., 0.);
  EXPECT_FALSE(flight.collecting_feedback(true));
  flight.takeoff_accepted();
  for (int tick = 0; tick < 50; ++tick) {
    Clock::time += 20ms;
    flight.record_thrust(parameters.hover_throttle);
    flight.record_velocity(Clock::now(), 0.);
  }
  EXPECT_TRUE(flight.ready_for_hover(true, true, .9, .2));
  flight.retire();
  flight.hover(Hold::kNormal, true);
  EXPECT_FALSE(flight.collecting_feedback(true));
  const auto elapsed = flight.elapsed(Clock::now());
  EXPECT_TRUE(flight.handover_window().estimate(elapsed, parameters));
  EXPECT_DOUBLE_EQ(flight.target_local_z(), 1.);
  flight.start_takeoff({"pilot", 11, "takeoff"}, 2.);
  EXPECT_FALSE(flight.handover_window().estimate(elapsed, parameters));
}

TEST(FlightMission, LandConfirmationAndDisarmPreserveTheOriginalCommand)
{
  Flight flight;
  const CommandIdentity land{"pilot", 21, "land"};
  const auto start = Clock::time = Clock::time_point{} + 1s;
  flight.start_land(land);
  EXPECT_TRUE(flight.blocks_motion());
  EXPECT_FALSE(flight.engaged());
  EXPECT_FALSE(flight.uses_attitude_control());
  Clock::time += 1s;
  flight.land_delivered();
  EXPECT_FALSE(flight.timed_out(ActiveTask::kLand, start + 2s, 1.));
  EXPECT_TRUE(flight.timed_out(ActiveTask::kLand, start + 2s + 1ns, 1.));
  const auto disarm = flight.begin_disarm();
  flight.retire();
  flight.idle();
  EXPECT_FALSE(flight.matches(land));
  EXPECT_EQ(disarm.task, ActiveTask::kLand);
  EXPECT_EQ(disarm.command.sequence, land.sequence);
  EXPECT_EQ(flight.mode(), FlightMode::kIdle);
}

TEST(FlightMission, AirborneRestartWaitsForAnOnlineStateAndDoesNotInventTakeover)
{
  Flight flight;
  EXPECT_FALSE(flight.observe_control_mode(false, true, "GUIDED"));
  EXPECT_FALSE(flight.has_online_state());
  EXPECT_FALSE(flight.observe_control_mode(true, true, "GUIDED"));
  EXPECT_TRUE(flight.has_online_state());
  EXPECT_FALSE(flight.external_control());
  EXPECT_FALSE(flight.observe_control_mode(false, true, "GUIDED"));
  EXPECT_TRUE(flight.has_online_state());  // Normal in-flight disconnect protection stays active.
}

TEST(FlightMission, AwaitingLandReadbackDoesNotConfuseGuidedWithASecondSwitch)
{
  Flight flight;
  flight.start_land({"pilot", 22, "land"});
  EXPECT_FALSE(flight.observe_control_mode(true, true, "GUIDED"));
  EXPECT_FALSE(flight.observe_control_mode(true, true, "LAND"));
  flight.observe_land_mode();
  EXPECT_FALSE(flight.observe_control_mode(true, true, "LAND"));
  flight.retire();
  EXPECT_FALSE(flight.observe_control_mode(true, true, "LAND"));
  flight.start_land({"pilot", 23, "land"});
  EXPECT_FALSE(flight.land_observed());  // A second ticket must establish its own readback.
  EXPECT_FALSE(flight.observe_control_mode(false, true, "LOITER"));
  EXPECT_TRUE(flight.observe_control_mode(true, true, "GUIDED"));
  EXPECT_TRUE(flight.external_control());
  EXPECT_FALSE(flight.observe_control_mode(true, true, "ALT_HOLD"));
  EXPECT_EQ(flight.mode(), FlightMode::kIdle);
}

TEST(FlightMission, ManualAndExternalTakeoversRespectObserverSelectionOrder)
{
  Flight flight;
  flight.motion({"pilot", 1, "motion"});
  EXPECT_FALSE(flight.matches(flight.command()));
  EXPECT_EQ(flight.task(), ActiveTask::kNone);
  flight.manual_takeover({"pilot", 2, "hover"});
  EXPECT_EQ(flight.mode(), FlightMode::kMotion);
  EXPECT_TRUE(flight.uses_attitude_control());
  flight.hover(Hold::kNormal, true);
  flight.start_waypoints(first);
  flight.waypoints_prepared();
  flight.track_waypoints();
  ASSERT_TRUE(flight.observe_control_mode(true, true, "LOITER"));
  EXPECT_FALSE(flight.uses_attitude_control());
  EXPECT_FALSE(flight.engaged());
  flight.retire();
  EXPECT_TRUE(flight.external_control());
  EXPECT_FALSE(flight.observe_control_mode(false, false, ""));
  EXPECT_FALSE(flight.observe_control_mode(true, true, "GUIDED"));
  EXPECT_TRUE(flight.external_control());
  EXPECT_FALSE(flight.observe_control_mode(true, false, "GUIDED"));
  EXPECT_FALSE(flight.external_control());
  flight.hover(Hold::kFailsafe, true);
  EXPECT_TRUE(flight.uses_attitude_control());
  EXPECT_EQ(flight.mode(), FlightMode::kFailsafeHold);
}
}  // namespace onboard_control
