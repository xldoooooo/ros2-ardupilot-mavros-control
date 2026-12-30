/** @file origin_confirmation.hpp
 * @brief Own current-session origin evidence, height agreement and one pending write.
 * FcuSession separately preserves the pre-reboot origin for recovery.
 */
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <sstream>
#include <string>
#include <utility>

#include "onboard_control/command_identity.hpp"

namespace onboard_control
{
template<typename Origin, typename Clock = std::chrono::steady_clock>
class OriginConfirmation
{
public:
  using Time = typename Clock::time_point;
  struct Height
  {
    bool connected, pose_valid;
    Time local_time, external_time;
    double local_z, external_z, timeout_seconds, tolerance_m;
    bool guarded() const {return tolerance_m > 0.0;}
    bool available(Time now) const
    {
      const auto oldest = std::min(local_time, external_time);
      return connected && pose_valid && oldest != Time{} && std::isfinite(external_z) &&
             std::chrono::duration<double>(now - oldest).count() <= timeout_seconds;
    }
  };
  enum class Action {kWait, kReject, kQueued, kWrite, kSucceeded, kFailed};
  struct Decision
  {
    Action action{Action::kWait};
    CommandIdentity command;
    std::string message;
    std::optional<Origin> write;
  };

  bool active() const {return pending_.has_value();}
  bool observed() const {return observed_.has_value();}
  bool confirms(const Origin & expected) const {return observed_ && matches(expected, *observed_);}
  bool confirmed() const {return !pending_ && expected_ && confirms(*expected_);}

  /** Publishing diagnostics must not start or advance the agreement timer. */
  bool height_agreed(Time now, const Height & height) const
  {
    if (!height.guarded()) {return true;}
    const auto oldest = std::min(height.local_time, height.external_time);
    return height.available(now) && std::abs(height.local_z - height.external_z) <= height.tolerance_m &&
           agreement_since_ != Time{} &&
           std::chrono::duration<double>(oldest - agreement_since_).count() >= height.timeout_seconds;
  }

  static bool matches(const Origin & expected, const Origin & observed)
  {
    return std::isfinite(observed.latitude) && std::isfinite(observed.longitude) &&
           std::isfinite(observed.altitude) &&
           std::abs(expected.latitude - observed.latitude) <= kHorizontalToleranceDegrees &&
           std::abs(expected.longitude - observed.longitude) <= kHorizontalToleranceDegrees &&
           std::abs(expected.altitude - observed.altitude) <= kAltitudeToleranceMeters;
  }

  /** A transient origin may precede the first State, but never trust known-disconnected data. */
  void observe(const Origin & origin, bool connected, bool awaiting_first_state)
  {
    if (!observed_ || !matches(*observed_, origin)) {agreement_since_ = Time{};}
    if (connected || awaiting_first_state) {
      observed_ = origin;
    } else {
      observed_.reset();
    }
  }

  /** Clock rollback invalidates observations without directly cancelling the ticket. */
  void invalidate()
  {
    observed_.reset();
    agreement_since_ = Time{};
  }

  template<typename Notify>
  void disconnected(bool was_connected, Notify notify)
  {
    invalidate();
    if (was_connected && pending_) {
      notify(pending_->command);
      pending_.reset();
    }
  }

  /** A cached pair cannot qualify until both streams advance through a full freshness window. */
  bool height_ready(Time now, const Height & height, std::string & reason)
  {
    if (!height.guarded()) {return true;}
    if (!height.available(now)) {
      agreement_since_ = Time{};
      reason = "等待 Odin 与飞控本地定位更新";
      return false;
    }
    if (std::abs(height.local_z - height.external_z) > height.tolerance_m) {
      agreement_since_ = Time{};
      std::ostringstream stream;
      stream << "高度基准不一致，飞控 Z=" << height.local_z << " m，Odin Z=" << height.external_z << " m";
      reason = stream.str();
      return false;
    }
    if (agreement_since_ == Time{}) {agreement_since_ = now;}
    if (!height_agreed(now, height)) {
      reason = "等待飞控与 Odin 高度持续一致";
      return false;
    }
    return true;
  }

  bool ground_ready(const Height & height, std::string & reason)
  {
    if (!height.guarded()) {return true;}
    if (!observed_ || pending_ || (expected_ && !confirms(*expected_))) {
      reason = "等待飞控原点回读和高度确认";
      return false;
    }
    return height_ready(Clock::now(), height, reason);
  }

  /** Match the applied FCU origin before requiring a subscriber or starting a new timer. */
  template<typename HasSubscriber>
  Decision request(
    const CommandIdentity & command, const Origin & origin, const Height & height, bool armed,
    HasSubscriber subscribed)
  {
    if (!std::isfinite(origin.latitude) || !std::isfinite(origin.longitude) ||
      !std::isfinite(origin.altitude) || origin.latitude < -90.0 || origin.latitude > 90.0 ||
      origin.longitude < -180.0 || origin.longitude > 180.0)
    {
      return {Action::kReject, {}, "GPS 原点经纬高非法", {}};
    }
    if (pending_) {
      return {Action::kReject, {}, "已有 GPS 原点请求正在等待飞控回读确认", {}};
    }
    std::string reason;
    if (height.connected && confirms(origin) &&
      (armed || !height.guarded() || height_ready(Clock::now(), height, reason)))
    {
      expected_ = origin;
      std::ostringstream text;
      text << "GPS 原点已由飞控回读确认，当前值已匹配，无需重复写入 (lat="
           << observed_->latitude << ", lon=" << observed_->longitude
           << ", alt=" << observed_->altitude << ")";
      return {Action::kSucceeded, command, text.str(), {}};
    }
    if (!subscribed()) {
      return {Action::kReject, {}, "MAVROS GPS 原点订阅尚未就绪", {}};
    }
    expected_ = origin;
    pending_ = Pending{command, origin};
    pending_->started = Clock::now();
    if (!height.guarded()) {return write();}
    return {Action::kQueued, command, "等待落地、Odin 与飞控本地高度稳定后设置原点", {}};
  }

  /** Preserve the guard order and the precedence of an actual readback over timeout. */
  template<typename Controls, typename OnGround>
  Decision tick(
    Time now, const Height & height, bool armed, bool rebooting,
    Controls controls, OnGround on_ground)
  {
    std::string reason;
    const bool guarded = height.guarded();
    if (!pending_) {
      if (guarded && !armed) {height_ready(now, height, reason);}
      return {};
    }
    const bool expired = std::chrono::duration<double>(now - pending_->started).count() >
      kConfirmationTimeoutSeconds;
    const bool matched = confirms(pending_->origin);
    if (guarded && (!controls(pending_->command) || armed || rebooting)) {
      reason = "原点确认取消，控制权或飞控状态已变化";
    } else if (guarded && !on_ground()) {
      if (!expired) {return {};}
      reason = "原点确认超时，缺少未解锁落地状态";
    } else if (!height_ready(now, height, reason)) {
      if (!expired) {return {};}
      reason = "原点确认超时，" + reason;
    } else if (matched) {
      return finish(Action::kSucceeded, guarded ? "GPS 原点已由飞控回读确认，定位高度检查通过" :
        "GPS 原点已由飞控回读确认");
    } else if (!expired) {
      return pending_->sent ? Decision{} : write();
    } else {
      reason = "GPS 原点等待飞控回读确认超时";
    }
    return finish(Action::kFailed, std::move(reason));
  }

private:
  // Preserve the FCU echo precision and strict timeout boundary.
  static constexpr double kHorizontalToleranceDegrees = 2.0e-7;
  static constexpr double kAltitudeToleranceMeters = 0.5;
  static constexpr double kConfirmationTimeoutSeconds = 8.0;
  struct Pending
  {
    CommandIdentity command;
    Origin origin;
    Time started{};
    bool sent{false};
  };

  Decision write()
  {
    pending_->sent = true;
    return {Action::kWrite, pending_->command, {}, pending_->origin};
  }

  Decision finish(Action action, std::string message)
  {
    auto command = std::move(pending_->command);
    pending_.reset();
    return {action, std::move(command), std::move(message), {}};
  }

  std::optional<Origin> observed_;
  std::optional<Origin> expected_;  // A different FCU echo cannot satisfy the last accepted request.
  Time agreement_since_{};
  std::optional<Pending> pending_;
};
}  // namespace onboard_control
