/** @file flight_authority.hpp
 * @brief Own control leases, sender clock alignment and admission of all flight commands.
 * The caller serializes events and supplies wire timestamp conversion and clock jump logging.
 */
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>

namespace onboard_control
{
template<typename Clock = std::chrono::steady_clock>
class FlightAuthority
{
public:
  using Time = typename Clock::time_point;

  // Borrowed only for the duration of the event. Lease duration doubles as its TTL.
  struct Envelope
  {
    const std::string & source;
    std::uint64_t sequence;
    std::uint32_t ttl_ms;
  };

  struct LeaseDecision
  {
    bool granted;
    const char * message;
  };

  explicit FlightAuthority(double max_clock_skew_seconds = 2.0)
  : max_clock_skew_seconds_(max_clock_skew_seconds) {}

  const std::string & owner() const {return owner_;}
  /** A renewal can extend one continuous grant but cannot revive work from a previous grant. */
  std::uint64_t generation() const {return generation_;}
  bool active() const {return !owner_.empty() && Clock::now() < deadline_;}
  bool controls(const std::string & source) const {return active() && owner_ == source;}

  /** Check a deferred operation against the grant that admitted it. */
  bool controls(const std::string & source, std::uint64_t generation) const
  {
    return generation == generation_ && controls(source);
  }

  std::uint32_t remaining_ms() const
  {
    if (!active()) {return 0;}
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline_ - Clock::now()).count();
    return static_cast<std::uint32_t>(std::max<std::int64_t>(0, remaining));
  }

  /** Requests spend their sequence before ownership arbitration. Release keeps both histories. */
  template<typename Stamp, typename Warn>
  LeaseDecision request(const Envelope & event, bool release, Stamp stamp_ns, Warn warn)
  {
    if (!valid_duration(event.ttl_ms)) {return {false, "租约时长超出允许范围"};}
    if (const auto error = field_error(event, stamp_ns)) {return {false, error};}
    if (!advance(lease_sequences_[event.source], event.sequence)) {
      return {false, "租约请求序号重复或乱序"};
    }
    if (release) {
      if (owner_ != event.source) {return {false, "当前客户端不是控制权持有者"};}
      owner_.clear();
      deadline_ = Time{};
      anchor_ = {};
      return {true, "控制权已主动释放"};
    }
    const auto received = Clock::now();
    if (owner_.empty() || received >= deadline_) {
      ++generation_;
    } else if (owner_ != event.source) {
      return {false, "控制权正由另一客户端持有"};
    }
    owner_ = event.source;
    deadline_ = received + std::chrono::milliseconds(event.ttl_ms);
    align(event.source, stamp_ns, warn);
    return {true, "控制权已授予"};
  }

  /** A fresh heartbeat can recover an expired owner, never a released owner or an old task. */
  template<typename Stamp, typename Warn>
  bool heartbeat(const Envelope & event, Stamp stamp_ns, Warn warn)
  {
    if (!valid_duration(event.ttl_ms) || owner_ != event.source || field_error(event, stamp_ns)) {
      return false;
    }
    const auto received = Clock::now();
    const bool expired = received >= deadline_;
    if (expired) {
      // Compare elapsed times before realigning. An old packet must not set its own time base.
      if (!anchor_.matches(event.source)) {return false;}
      const auto age = anchor_.receiver_elapsed(received) - anchor_.sender_elapsed(stamp_ns());
      if (age < -max_clock_skew_seconds_ || age * 1000.0 > event.ttl_ms) {return false;}
    }
    if (!advance(lease_sequences_[event.source], event.sequence)) {return false;}
    if (expired) {++generation_;}
    align(event.source, stamp_ns, warn);
    deadline_ = received + std::chrono::milliseconds(event.ttl_ms);
    return true;
  }

  /** All flight inputs share one per-source sequence, independent of lease traffic. */
  template<typename Stamp>
  bool authorize(const Envelope & event, Stamp stamp_ns, bool rebooting, std::string & reason)
  {
    if (rebooting) {
      reason = "飞控重启/恢复进行中，禁止飞行和原点命令";
      return false;
    }
    if (const auto error = field_error(event, stamp_ns)) {
      reason = error;
      return false;
    }
    if (!anchor_.matches(event.source)) {
      reason = "地面站本地时间基准未建立，请重新申请控制权";
      return false;
    }

    // Compare only elapsed time on each side. Absolute wall clocks may differ by days.
    const double sent = anchor_.sender_elapsed(stamp_ns());
    const double age = anchor_.receiver_elapsed(Clock::now()) - sent;
    if (age < -max_clock_skew_seconds_) {
      reason = "命令发送时间快于当前地面站本地时间基准";
      return false;
    }
    if (age * 1000.0 > static_cast<double>(event.ttl_ms)) {
      reason = "命令已过期";
      return false;
    }
    if (!controls(event.source)) {
      reason = active() ? "当前客户端没有控制权" : "控制权租约未建立或已过期";
      return false;
    }
    if (!advance(flight_sequences_[event.source], event.sequence)) {
      reason = "命令序号重复或乱序";
      return false;
    }
    return true;
  }

private:
  // Existing wire protocol bounds, inclusive at both ends.
  static constexpr std::uint32_t kMinimumTtlMs = 50;
  static constexpr std::uint32_t kMaximumTtlMs = 10000;
  static constexpr std::uint32_t kMinimumLeaseMs = 300;
  static constexpr std::uint32_t kMaximumLeaseMs = 5000;

  struct SenderClock
  {
    std::string source;
    std::int64_t stamp_ns{};
    Time received{};

    bool matches(const std::string & candidate) const
    {
      return source == candidate && received != Time{};
    }

    double sender_elapsed(std::int64_t sent) const
    {
      return static_cast<double>(sent - stamp_ns) / 1.0e9;
    }

    double receiver_elapsed(Time now) const
    {
      return std::chrono::duration<double>(now - received).count();
    }
  };

  static bool valid_duration(std::uint32_t ms)
  {
    return ms >= kMinimumLeaseMs && ms <= kMaximumLeaseMs;
  }

  // Read the wire stamp only after field checks. Conversion itself can reject malformed time.
  template<typename Stamp>
  static const char * field_error(const Envelope & event, Stamp stamp_ns)
  {
    if (event.source.empty()) {return "命令来源不能为空";}
    if (event.ttl_ms < kMinimumTtlMs || event.ttl_ms > kMaximumTtlMs) {
      return "命令有效期超出允许范围";
    }
    if (stamp_ns() <= 0) {return "命令时间戳无效";}
    return nullptr;
  }

  static bool advance(std::uint64_t & last, std::uint64_t sequence)
  {
    if (sequence <= last) {return false;}
    last = sequence;
    return true;
  }

  template<typename Stamp, typename Warn>
  void align(const std::string & source, Stamp stamp_ns, Warn warn)
  {
    const auto received = Clock::now();
    const auto sent = stamp_ns();
    if (anchor_.matches(source)) {
      const double jump = anchor_.receiver_elapsed(received) - anchor_.sender_elapsed(sent);
      if (std::abs(jump) > max_clock_skew_seconds_) {warn(jump);}
    }
    anchor_.source = source;
    anchor_.stamp_ns = sent;
    anchor_.received = received;
  }

  double max_clock_skew_seconds_;
  std::string owner_;
  std::uint64_t generation_{};  // Local only. Wire sequences remain monotonic per source.
  Time deadline_{};
  SenderClock anchor_;
  std::unordered_map<std::string, std::uint64_t> lease_sequences_;
  std::unordered_map<std::string, std::uint64_t> flight_sequences_;
};
}  // namespace onboard_control
