/** @file fcu_session.hpp
 * @brief Track FCU boot evidence, reboot transactions and recovery without ROS effects.
 * Origin observations and parameter events arrive under the node's existing locks.
 */
#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string_view>

#include "onboard_control/command_identity.hpp"

namespace onboard_control
{
template<typename Origin, typename Clock = std::chrono::steady_clock>
class FcuSession
{
public:
  using Time = typename Clock::time_point;

  // The same freshness window applies to ExtendedState and the FCU boot clock.
  static constexpr auto kGroundFreshness = std::chrono::seconds(3);
  enum class Action {kWait, kAbortArmed, kTimeout, kCancelSend, kSend, kCheckRecovery};

  struct RecoveryEvidence
  {
    struct Sample
    {
      bool valid;
      Time received;
    };
    Time state, extended_state;
    bool origin_confirmed;
    Sample pose, velocity;
    bool rates_configured, thrust_mode_verified, setpoint_conflict;
  };

  bool active() const {return phase_ != Phase::kIdle;}
  bool recovering() const {return phase_ == Phase::kRecovering;}
  const std::optional<CommandIdentity> & command() const {return command_;}
  const std::optional<Origin> & saved_origin() const {return origin_;}
  Time detected() const {return detected_;}

  // Interval replies belong to an FCU session. A reboot ACK belongs to one request.
  std::uint64_t generation() const {return generation_;}
  /** Disconnection also breaks the continuous recovery window. */
  void invalidate_session() {++generation_; reset_stability();}

  bool clock_fresh(Time now) const
  {
    return boot_clock_ns_ != 0 && now - last_clock_ <= kGroundFreshness;
  }

  /** Retain the last known origin as fallback but wait for a new preparation reply. */
  void request_reboot(const CommandIdentity & command, Time now)
  {
    phase_ = Phase::kPreparing;
    command_ = command;
    started_ = now;
    ready_since_ = Time{};
    ++transaction_;
    origin_prepared_ = false;
    last_query_ = Time{};
  }

  std::uint64_t mark_sent()
  {
    phase_ = Phase::kAwaitingBoot;
    return transaction_;
  }

  bool accepts_ack(std::uint64_t transaction) const
  {
    return active() && transaction == transaction_ && !recovering();
  }

  /** Detect at least 1 s rollback into the first 30 s, including an unsolicited reboot. */
  bool observe_clock(std::uint64_t value)
  {
    if (value == 0) {return false;}
    const auto previous = boot_clock_ns_;
    boot_clock_ns_ = value;
    last_clock_ = Clock::now();
    if (previous <= value || previous - value < 1000000000ULL || value > 30000000000ULL ||
      recovering()) {return false;}
    if (!active()) {
      command_.reset();
      started_ = last_clock_;
      ++transaction_;
    }
    phase_ = Phase::kRecovering;
    detected_ = last_clock_;
    ready_since_ = Time{};
    last_send_ = Time{};
    last_query_ = Time{};
    guid_seen_ = false;
    hover_seen_ = false;
    return true;
  }

  /** Freeze the pre-boot origin once the command is sent or an external boot is detected. */
  template<typename Match>
  void observe_origin(const Origin & origin, Match matches)
  {
    if ((phase_ == Phase::kIdle || phase_ == Phase::kPreparing) && matches(origin, origin)) {
      origin_prepared_ = true;
      origin_ = origin;
    }
  }

  bool query_due(Time now) const {return due(last_query_, now);}
  void record_query() {last_query_ = Clock::now();}
  bool restore_due(Time now) const {return due(last_send_, now);}
  void record_restore(Time now) {last_send_ = now;}

  void observe_parameter(std::string_view name)
  {
    if (!recovering()) {return;}
    if (name == "GUID_OPTIONS") {guid_seen_ = true;}
    if (name == "MOT_THST_HOVER") {hover_seen_ = true;}
  }

  bool parameters_seen() const {return guid_seen_ && hover_seen_;}

  /** A cached value cannot stand in for an event from this FCU boot. */
  bool needs_event(std::string_view name) const
  {
    return recovering() && ((name == "GUID_OPTIONS" && !guid_seen_) ||
           (name == "MOT_THST_HOVER" && !hover_seen_));
  }

  /** A gap in ground evidence breaks stability even if all other inputs keep arriving. */
  Action action(Time now, bool armed, bool fresh_ground)
  {
    if (!active()) {return Action::kWait;}
    if (armed) {return Action::kAbortArmed;}
    if (now - started_ > kRecoveryTimeout) {return Action::kTimeout;}
    if (phase_ == Phase::kPreparing && (origin_prepared_ || now - started_ >= kPrepareTimeout)) {
      return fresh_ground && clock_fresh(now) ? Action::kSend : Action::kCancelSend;
    }
    if (recovering()) {
      if (fresh_ground) {return Action::kCheckRecovery;}
      reset_stability();
    }
    return Action::kWait;
  }

  void reset_stability() {ready_since_ = Time{};}

  /** Only evidence newer than the rollback can establish recovery of the control chain. */
  bool stable(Time now, const RecoveryEvidence & evidence, double pose_timeout)
  {
    const auto & pose = evidence.pose;
    const auto & velocity = evidence.velocity;
    const bool ready = evidence.state > detected_ && evidence.extended_state > detected_ &&
      evidence.origin_confirmed && pose.valid && velocity.valid &&
      pose.received > detected_ && velocity.received > detected_ &&
      std::chrono::duration<double>(now - pose.received).count() <= pose_timeout &&
      std::chrono::duration<double>(now - velocity.received).count() <= pose_timeout &&
      parameters_seen() && evidence.rates_configured && evidence.thrust_mode_verified &&
      !evidence.setpoint_conflict && now - last_clock_ <= kGroundFreshness;
    if (!ready) {
      reset_stability();
      return false;
    }
    if (ready_since_ == Time{}) {ready_since_ = now;}
    return now - ready_since_ >= kStableRecovery;
  }

  void finish() {phase_ = Phase::kIdle;}

private:
  enum class Phase {kIdle, kPreparing, kAwaitingBoot, kRecovering};
  // Preserve the original preparation, recovery and origin retry boundaries.
  static constexpr auto kPrepareTimeout = std::chrono::seconds(3);
  static constexpr auto kRecoveryTimeout = std::chrono::seconds(90);
  static constexpr auto kStableRecovery = std::chrono::seconds(2);
  static constexpr auto kOriginRetry = std::chrono::seconds(2);

  static bool due(Time previous, Time now)
  {
    return previous == Time{} || now - previous > kOriginRetry;
  }

  Phase phase_{Phase::kIdle};
  std::optional<CommandIdentity> command_;
  std::optional<Origin> origin_;
  bool origin_prepared_{false};
  bool guid_seen_{false}, hover_seen_{false};
  Time started_{}, detected_{}, ready_since_{}, last_clock_{}, last_send_{}, last_query_{};
  std::uint64_t boot_clock_ns_{0}, transaction_{0}, generation_{0};
};
}  // namespace onboard_control
