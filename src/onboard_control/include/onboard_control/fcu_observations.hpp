/** @file fcu_observations.hpp
 * @brief Own State, ExtendedState and battery observations and their independent lifetimes.
 * The node still orders session cleanup, flight side effects and video notifications.
 */
#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>

namespace onboard_control
{
// The node checks these wire values against mavros_msgs::msg::ExtendedState.
enum class LandedState : std::uint8_t {kGround = 1, kAir = 2, kTakeoff = 3, kLanding = 4};
enum class LandingEvent {kNone, kInitialGround, kInitialAir, kTakeoff, kLanded};

template<typename Clock = std::chrono::steady_clock>
class FcuObservations
{
public:
  using Time = typename Clock::time_point;
  struct State
  {
    bool connected{}, armed{};
    std::string mode;
    Time received{};

    bool armed_guided() const {return armed && mode == "GUIDED";}
    double age(Time now) const {return std::chrono::duration<double>(now - received).count();}
    bool fresh(Time now, double timeout) const
    {
      return connected && received != Time{} && age(now) <= timeout;
    }
    bool missing_or_stale(Time now, double timeout) const
    {
      return !connected || received == Time{} || age(now) > timeout;
    }
  };

  struct Transition
  {
    bool changed;
    bool connected, disconnected;
    bool armed, disarmed;
  };

  struct Landing
  {
    bool on_ground{}, airborne{};
    Time received{};
  };

  struct Battery
  {
    bool present{};
    double voltage{}, current{}, percentage{};
    Time received{};

    /** Only a positive, finite voltage is required. Other readings may be unavailable. */
    bool valid(Time now, bool connected) const
    {
      constexpr double maximum_age_seconds = 5.0;
      const bool fresh = received != Time{} &&
        std::chrono::duration<double>(now - received).count() <= maximum_age_seconds;
      return connected && present && fresh && std::isfinite(voltage) && voltage > 0.0;
    }
  };

  const State & state() const {return state_;}
  // MAVROS may emit an offline default State. Only a connected frame ends a sortie.
  bool last_online_armed() const {return last_online_armed_;}
  const Landing & landing() const {return landing_;}
  const Battery & battery() const {return battery_;}

  /** Preserve both edges of a combined disconnect/disarm sample. */
  Transition observe_state(bool connected, bool armed, const std::string & mode)
  {
    const bool was_connected = state_.connected;
    const bool was_armed = state_.armed;
    const std::string previous_mode = state_.mode;
    state_.connected = connected;
    state_.armed = armed;
    if (connected) {last_online_armed_ = armed;}
    state_.mode = mode;
    state_.received = Clock::now();
    return {
      was_connected != connected || was_armed != armed || previous_mode != mode,
      !was_connected && connected, was_connected && !connected,
      !was_armed && armed, was_armed && !armed};
  }

  /** Unknown landing states clear ground evidence but retain any airborne indication. */
  LandingEvent observe_landing(LandedState phase)
  {
    landing_.received = Clock::now();
    landing_.on_ground = phase == LandedState::kGround;
    const bool flying = phase == LandedState::kTakeoff ||
      phase == LandedState::kAir || phase == LandedState::kLanding;
    if (!extended_seen_) {
      extended_seen_ = true;
      landing_.airborne = flying;
      if (flying) {return LandingEvent::kInitialAir;}
      return landing_.on_ground ? LandingEvent::kInitialGround : LandingEvent::kNone;
    }
    if (!landing_.airborne && flying) {
      landing_.airborne = true;
      return LandingEvent::kTakeoff;
    }
    if (landing_.airborne && landing_.on_ground) {
      landing_.airborne = false;
      return LandingEvent::kLanded;
    }
    return LandingEvent::kNone;
  }

  /** Ground checks need both streams, with distinct freshness windows. */
  bool fresh_on_ground(Time now, double state_timeout, std::chrono::seconds ground_timeout) const
  {
    return state_.connected && !state_.armed && landing_.on_ground &&
           state_.received != Time{} && state_.age(now) <= state_timeout &&
           landing_.received != Time{} && now - landing_.received <= ground_timeout;
  }

  void observe_battery(bool present, double voltage, double current, double percentage)
  {
    battery_.present = present;
    battery_.voltage = voltage;
    battery_.current = current;
    battery_.percentage = percentage;
    battery_.received = Clock::now();
  }

  // Disconnect clears the ground timestamp. A boot rollback keeps it for recovery checks.
  void forget_landing_on_disconnect()
  {
    landing_.on_ground = false;
    landing_.received = Time{};
  }
  void revoke_ground_after_boot() {landing_.on_ground = false;}
  void invalidate_battery() {battery_.present = false;}
  void clear_airborne_after_disarm() {landing_.airborne = false;}

private:
  State state_;
  bool last_online_armed_{};
  Landing landing_;
  bool extended_seen_{};
  Battery battery_;
};
}  // namespace onboard_control
