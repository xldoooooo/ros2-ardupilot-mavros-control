/** @file message_intervals.hpp
 * @brief Own required FCU streams, automatic retries and explicit configuration tickets.
 */
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>

#include "onboard_control/command_identity.hpp"

namespace onboard_control
{
class MessageIntervals
{
public:
  using Time = std::chrono::steady_clock::time_point;
  struct Interval
  {
    std::uint32_t id;
    float hz;
  };
  enum class Admission {kStart, kJoin, kConfigured};
  enum class Action {kIgnore, kSend, kRejected, kComplete};
  struct Step
  {
    Action action;
    Interval stream;  // Next request, rejected request, or optional feedback on completion.
    std::optional<CommandIdentity> ticket;
  };

  bool configured() const {return phase_ == Phase::kConfigured;}
  static constexpr Interval first() {return kRequired.front();}

  /** All intervals are volatile across disconnects and short FCU reboots. */
  void reset()
  {
    phase_ = Phase::kIdle;
    ticket_.reset();
    index_ = 0;
    last_automatic_ = Time{};
  }

  /** Preserve the single current manual ticket even when joining an automatic chain. */
  Admission request(const CommandIdentity & command)
  {
    if (configured()) {return Admission::kConfigured;}
    ticket_ = command;
    if (phase_ == Phase::kRunning) {return Admission::kJoin;}
    begin();
    return Admission::kStart;
  }

  /** Probe readiness only while idle, in the same order as the status timer. */
  template<typename ServiceReady>
  bool start_automatic(Time now, ServiceReady ready)
  {
    if (phase_ != Phase::kIdle || !ready() ||
      (last_automatic_ != Time{} && now - last_automatic_ < kRetryPeriod))
    {
      return false;
    }
    last_automatic_ = now;
    ticket_.reset();
    begin();
    return true;
  }

  /** FcuSession owns the generation. Never even consume an obsolete future. */
  template<typename ReadReply>
  Step acknowledge(std::uint64_t sent, std::uint64_t current, ReadReply read)
  {
    if (phase_ != Phase::kRunning || sent != current) {
      return {Action::kIgnore, {}, std::nullopt};
    }
    if (!read()) {
      phase_ = Phase::kIdle;
      return {Action::kRejected, kRequired[index_], ticket_};
    }
    if (++index_ < kRequired.size()) {
      return {Action::kSend, kRequired[index_], std::nullopt};
    }
    phase_ = Phase::kConfigured;
    return {Action::kComplete, kFeedback, ticket_};
  }

private:
  enum class Phase {kIdle, kRunning, kConfigured};
  // Retry a rejected automatic setup; an unanswered RPC remains in flight.
  static constexpr auto kRetryPeriod = std::chrono::seconds(5);
  static constexpr std::array<Interval, 6> kRequired{{
    {32U, 100.0F},   // LOCAL_POSITION_NED
    {31U, 100.0F},   // ATTITUDE_QUATERNION
    {105U, 100.0F},  // HIGHRES_IMU
    {1U, 1.0F},      // SYS_STATUS (battery fallback used by MAVROS)
    {33U, 5.0F},     // GLOBAL_POSITION_INT (Home-relative altitude after arming)
    {245U, 2.0F},    // EXTENDED_SYS_STATE (non-GCS takeoff edges)
  }};
  // ATTITUDE_TARGET is optional and never gates readiness.
  static constexpr Interval kFeedback{83U, 50.0F};

  void begin()
  {
    phase_ = Phase::kRunning;
    index_ = 0;
  }

  Phase phase_{Phase::kIdle};
  std::optional<CommandIdentity> ticket_;
  std::size_t index_{0};
  Time last_automatic_{};
};
}  // namespace onboard_control
