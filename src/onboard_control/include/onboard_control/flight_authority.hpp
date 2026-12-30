/** @file flight_authority.hpp
 * @brief Own control leases, sender clock alignment and admission of all flight commands.
 * The caller serializes events and supplies wire timestamp conversion and clock jump logging.
 */
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <utility>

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
    std::uint64_t generation{};
  };

  struct Lease
  {
    bool release;
    std::uint64_t client_instance;
    std::uint64_t cancel_acquire_sequence{};
  };

  struct LeaseDecision
  {
    bool granted;
    const char * message;
  };

  explicit FlightAuthority(double max_clock_skew_seconds = 2.0, std::uint64_t seed = 0)
  : max_clock_skew_seconds_(max_clock_skew_seconds), generation_(seed) {}

  const std::string & owner() const {return owner_.first;}
  std::uint64_t client_instance() const {return owner_.second;}
  /** A renewal can extend one continuous grant but cannot revive work from a previous grant. */
  std::uint64_t generation() const {return generation_;}
  std::uint64_t grant_sequence() const {return owner().empty() ? 0 : grant_sequence_;}
  bool active() const {return !owner().empty() && Clock::now() < deadline_;}
  bool controls(const std::string & source) const {return active() && owner() == source;}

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

  /** Keep lease and command sequences separate and scoped to one client lifetime. */
  template<typename Stamp, typename Warn>
  LeaseDecision request(const Envelope & event, Lease lease, Stamp stamp_ns, Warn warn)
  {
    if (!valid_duration(event.ttl_ms)) {return {false, "租约时长超出允许范围"};}
    if (const auto error = field_error(event, stamp_ns)) {return {false, error};}
    if (!lease.client_instance) {return {false, "缺少客户端实例号，请升级飞行接口"};}
    const Client client{event.source, lease.client_instance};
    auto & history = sequences_[client];
    if (event.sequence <= history.lease) {return {false, "租约请求序号重复或乱序"};}
    const auto first = lease.cancel_acquire_sequence;
    if (first && (first >= event.sequence || (!lease.release && event.generation))) {
      return {false, "未确认申请的首笔序号或持权代次无效"};
    }
    if (lease.release) {
      // If a status went stale, either the last confirmed term or its unconfirmed
      // replacement may still own the lease. Neither identifies any other client or term.
      const bool known = owner_ == client && event.generation && event.generation == generation_;
      const bool pending = owner_ == client && first && first == acquire_sequence_;
      if (first && !known && !pending) {
        // A refused first request can still have retries in transit. Only fence this round,
        // leaving the shared sequence cursor available for unrelated heartbeats.
        auto & through = history.cancelled[first];
        through = std::max(through, event.sequence - 1);
        return {false, "已撤销该轮申请，未释放现有控制权"};
      }
      if (owner_ != client) {return {false, "当前客户端不是控制权持有者"};}
      if (!known && !pending) {
        return {false, "释放请求与当前持权代次不符"};
      }
      history.record_lease(event.sequence);
      owner_ = {};
      deadline_ = Time{};
      anchor_ = {};
      return {true, known ? "控制权已主动释放" : "已撤销该轮申请并释放对应控制权"};
    }

    const auto application = first ? first : event.sequence;
    if (history.cancelled.count(application)) {return {false, "该租约申请已撤销"};}
    const auto received = Clock::now();
    if (event.generation && (client != owner_ || event.generation != generation_)) {
      return {false, "续租请求与当前持权代次不符"};
    }
    // As before, an application refused during arbitration cannot be replayed later.
    history.record_lease(event.sequence);
    if (owner().empty() || received >= deadline_) {
      new_grant(event.sequence, event.generation ? 0 : application);
    } else if (owner_ != client) {
      return {false, "控制权正由另一客户端持有"};
    } else if (!event.generation) {
      return {false, "续租须提供当前持权代次"};
    }
    owner_ = client;
    deadline_ = received + std::chrono::milliseconds(event.ttl_ms);
    align(event.source, stamp_ns, warn);
    return {true, "控制权已授予"};
  }

  /** A fresh heartbeat can recover an expired owner, never a released owner or an old task. */
  template<typename Stamp, typename Warn>
  bool heartbeat(const Envelope & event, Stamp stamp_ns, Warn warn)
  {
    if (!valid_duration(event.ttl_ms) || owner() != event.source ||
      event.generation != generation_ || field_error(event, stamp_ns))
    {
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
    auto & history = sequences_.at(owner_);
    if (event.sequence <= history.lease) {return false;}
    history.record_lease(event.sequence);
    if (expired) {new_grant(event.sequence, 0);}
    align(event.source, stamp_ns, warn);
    deadline_ = received + std::chrono::milliseconds(event.ttl_ms);
    return true;
  }

  /** Validate the original term before spending the shared flight command sequence. */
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
    if (!event.generation || event.generation != generation_) {
      reason = "命令与当前持权代次不符";
      return false;
    }
    if (!advance(sequences_.at(owner_).flight, event.sequence)) {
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

  /** Seed once per node boot and reserve zero for unbound packets. */
  void new_grant(std::uint64_t sequence, std::uint64_t application)
  {
    if (++generation_ == 0) {++generation_;}
    grant_sequence_ = sequence;         // Actual event, including recovery after expiry.
    acquire_sequence_ = application;    // Only the first request in a cancellable round.
  }

  using Client = std::pair<std::string, std::uint64_t>;
  struct Sequences
  {
    std::uint64_t lease{}, flight{};
    // First application -> last possible retry, one entry regardless of retry count.
    std::map<std::uint64_t, std::uint64_t> cancelled;

    /** Once the shared cursor covers every possible retry, it alone fences the round. */
    void record_lease(std::uint64_t next)
    {
      lease = next;
      for (auto it = cancelled.begin(); it != cancelled.end(); ) {
        if (it->second <= next) {
          it = cancelled.erase(it);
        } else {
          ++it;
        }
      }
    }
  };

  double max_clock_skew_seconds_;
  Client owner_;
  std::uint64_t generation_{}, grant_sequence_{}, acquire_sequence_{};
  Time deadline_{};
  SenderClock anchor_;
  std::map<Client, Sequences> sequences_;
};
}  // namespace onboard_control
