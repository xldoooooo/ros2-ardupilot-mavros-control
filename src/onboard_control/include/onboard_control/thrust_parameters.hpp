/** @file thrust_parameters.hpp
 * @brief Own thrust verification, parameter cache revisions and the bounded startup reads.
 */
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string_view>
#include <variant>

namespace onboard_control
{
template<typename Clock = std::chrono::steady_clock>
class ThrustParameters
{
public:
  using Time = typename Clock::time_point;
  using Value = std::variant<std::monostate, std::int64_t, double>;
  static constexpr const char * kOptions = "GUID_OPTIONS";
  static constexpr const char * kHover = "MOT_THST_HOVER";
  struct Values
  {
    std::int64_t options;
    double hover;
  };
  struct Round
  {
    unsigned int number;
    std::array<const char *, 2> names;  // Missing cache values or missing post-boot events.
  };
  enum class Update {kNone, kBadType, kWaiting, kTimeout, kVerified, kBitDisabled, kInvalidHover};

  bool verified() const {return verified_;}
  const auto & options() const {return options_;}
  const auto & hover() const {return hover_;}

  /** Called only after the transport request is removed. Retain any verified cache. */
  void cancel_check() {inflight_ = false;}

  /** A reconnect restarts the timing window. Invalidation is a separate event. */
  void connected(Time when)
  {
    sync_started_ = when;
    last_check_ = Time{};
  }

  /** Keep an outstanding transport read in flight but obsolete its reply. */
  void reset(Time sync_started = {})
  {
    ++revision_;
    verified_ = false;
    options_.reset();
    hover_.reset();
    pull_requested_ = false;
    connected(sync_started);
    rounds_ = 0;
    last_priority_ = Time{};
  }

  /** Only count a round with an available subscriber. Preserve the recovery evidence gate. */
  template<typename NeedsEvent, typename HasSubscriber>
  std::optional<Round> priority(Time now, NeedsEvent needs_event, HasSubscriber available)
  {
    const bool options_missing = !options_ || needs_event(kOptions);
    const bool hover_missing = !hover_ || needs_event(kHover);
    if (sync_started_ == Time{} || now - sync_started_ > kPriorityWindow ||
      rounds_ >= kMaxRounds || (!options_missing && !hover_missing) ||
      (last_priority_ != Time{} && now - last_priority_ < kPriorityPeriod) || !available())
    {
      return std::nullopt;
    }
    ++rounds_;
    last_priority_ = now;
    return Round{rounds_, {options_missing ? kOptions : nullptr, hover_missing ? kHover : nullptr}};
  }

  /** Reserve the one full-table request only after the service accepted the send. */
  template<typename Dispatch>
  bool pull(Dispatch send_if_ready)
  {
    if (pull_requested_ || !send_if_ready()) {return false;}
    pull_requested_ = true;
    return true;
  }

  /** Use the timer sample to decide and a fresh sample after service discovery to date the read. */
  template<typename ServiceReady>
  std::optional<std::uint64_t> start_check(Time now, double initial_delay, ServiceReady ready)
  {
    if (sync_started_ != Time{} && seconds(now - sync_started_) >= initial_delay && !inflight_ &&
      (last_check_ == Time{} || seconds(now - last_check_) >= (verified_ ? 5.0 : 1.0)) && ready())
    {
      inflight_ = true;
      last_check_ = Clock::now();
      return revision_;
    }
    return std::nullopt;
  }

  /** Consume even stale futures, but never interpret their payload or override newer events. */
  template<typename Read, typename Decode, typename SetHover>
  Update complete_check(
    std::uint64_t revision, bool online, Read read, Decode decode, SetHover set_hover)
  {
    inflight_ = false;
    const auto reply = read();
    if (!online || revision != revision_) {return Update::kNone;}
    const auto values = decode(reply);
    if (!values) {
      // A transient missing cache read cannot revoke a verified in-flight controller.
      if (verified_) {return Update::kNone;}
      const auto now = Clock::now();
      if (sync_started_ == Time{}) {sync_started_ = now;}
      return now - sync_started_ < kSyncGrace ? Update::kWaiting : Update::kTimeout;
    }
    options_ = values->options;
    hover_ = values->hover;
    return apply(set_hover);
  }

  /** A malformed event invalidates its own half of the pair and revokes verification. */
  template<typename Observe, typename SetHover>
  Update event(std::string_view name, Value value, Observe observed, SetHover set_hover)
  {
    if (name != kOptions && name != kHover) {return Update::kNone;}
    ++revision_;
    if (name == kOptions) {
      if (!std::holds_alternative<std::int64_t>(value)) {
        options_.reset();
        verified_ = false;
        return Update::kBadType;
      }
      observed(name);
      options_ = std::get<std::int64_t>(value);
    } else {
      if (!std::holds_alternative<double>(value)) {
        hover_.reset();
        verified_ = false;
        return Update::kBadType;
      }
      observed(name);
      hover_ = std::get<double>(value);
    }
    return options_ && hover_ ? apply(set_hover) : Update::kNone;
  }

private:
  // Four one-second rounds during startup; full-table sync can take much longer.
  static constexpr unsigned int kMaxRounds = 4;
  static constexpr auto kPriorityWindow = std::chrono::seconds(10);
  static constexpr auto kPriorityPeriod = std::chrono::seconds(1);
  static constexpr auto kSyncGrace = std::chrono::seconds(60);

  static double seconds(typename Clock::time_point::duration elapsed)
  {
    return std::chrono::duration<double>(elapsed).count();
  }

  template<typename SetHover>
  Update apply(SetHover set_hover)
  {
    const bool was_verified = verified_;
    const bool hover_valid = set_hover(*hover_);
    verified_ = (*options_ & 8) != 0 && hover_valid;
    if (verified_ && !was_verified) {return Update::kVerified;}
    if ((*options_ & 8) == 0) {return Update::kBitDisabled;}
    if (!hover_valid) {return Update::kInvalidHover;}
    return Update::kNone;
  }

  std::optional<std::int64_t> options_;
  std::optional<double> hover_;
  std::uint64_t revision_{0};
  bool verified_{false};
  bool inflight_{false};
  bool pull_requested_{false};
  unsigned int rounds_{0};
  Time sync_started_{}, last_check_{}, last_priority_{};
};
}  // namespace onboard_control
