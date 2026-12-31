/** @file odin_health.cpp
 * @brief Check the actual vision output against raw Odin and the bridge's auxiliary outputs.
 */
#include "onboard_control/odin_health.hpp"

#include <algorithm>
#include <cmath>

namespace onboard_control
{
namespace
{
using Time = OdinHealth::Time;
bool stale(Time now, Time last, double timeout)
{
  return last == Time{} || std::chrono::duration<double>(now - last).count() > timeout;
}

std::int64_t stamp(const builtin_interfaces::msg::Time & value)
{
  return static_cast<std::int64_t>(value.sec) * 1'000'000'000 + value.nanosec;
}

/** Require a continuous interval, never accumulate isolated discrepancies. */
bool sustained(Time now, Time & since, bool suspect, double timeout)
{
  if (!suspect) {since = {}; return false;}
  if (since == Time{}) {since = now;}
  return stale(now, since, timeout);
}
}  // namespace

/** Require two advancing, finite vision samples to establish the source clock.
 * A late duplicate cannot refresh availability. A restarted source may requalify after a gap.
 */
void OdinHealth::observe_vision(const geometry_msgs::msg::PoseStamped & pose, Time entered,
  const Samples & samples, double timeout)
{
  if (stale(entered, vision_received_, timeout)) {invalid_since_ = {};}
  vision_received_ = entered;
  const auto ns = stamp(pose.header.stamp);
  const auto & p = pose.pose.position;
  const auto & q = pose.pose.orientation;
  const Eigen::Quaterniond attitude(q.w, q.x, q.y, q.z);
  const bool valid = pose.header.frame_id == "odom" && ns > 0 &&
    pose.header.stamp.nanosec < 1'000'000'000 && Eigen::Vector3d(p.x, p.y, p.z).allFinite() &&
    attitude.coeffs().allFinite() && std::abs(attitude.norm() - 1.) <= 1.e-3;
  // Confirm only the earlier stamp of each advancing pair. One future outlier cannot
  // poison all later packets, and a repeated pair cannot certify further progress.
  if (stale(entered, candidate_time_, timeout)) {
    candidate_stamp_ = confirmed_stamp_ = last_advance_stamp_ = 0;
  }
  // A late frame followed by the same upper stamp is still a duplicate.
  const bool advancing = valid && ns > candidate_stamp_ && candidate_stamp_ > confirmed_stamp_ &&
    ns != last_advance_stamp_;
  if (valid) {
    if (advancing) {
      confirmed_stamp_ = candidate_stamp_;
      last_advance_stamp_ = ns;
    }
    candidate_stamp_ = ns;
    candidate_time_ = entered;
  }
  if (!advancing) {
    if (invalid_since_ == Time{}) {invalid_since_ = entered;}
    return;
  }
  invalid_since_ = {};
  if (first_vision_ == Time{}) {first_vision_ = entered;}
  vision_ = entered;

  // Sample at the vision rate instead of doing extra work on every 400 Hz raw callback.
  if (!samples.raw || stale(entered, samples.raw_time, timeout)) {return;}
  const auto & raw = *samples.raw;
  const auto & point = raw.pose.pose.position;
  const auto & rotation = raw.pose.pose.orientation;
  const auto & v = raw.twist.twist.linear;
  RawObservation next;
  next.raw_ns = stamp(raw.header.stamp);
  next.raw = {point.x, point.y, point.z};
  next.attitude = {rotation.w, rotation.x, rotation.y, rotation.z};
  const Eigen::Vector3d body_velocity(v.x, v.y, v.z);
  if (next.raw_ns <= 0 || raw.header.stamp.nanosec >= 1'000'000'000 ||
    !next.raw.allFinite() || !body_velocity.allFinite() ||
    !next.attitude.coeffs().allFinite() || std::abs(next.attitude.norm() - 1.) > 1.e-3)
  {
    invalid_raw_ = entered;
    return;
  }
  if (next.raw_ns == last_.raw_ns) {return;}
  const double dt = (next.raw_ns - last_.raw_ns) * 1.e-9;
  const bool gap = !last_.raw_ns || dt <= 0. || dt > timeout;
  if (!gap && next.jumped_from(last_.raw, last_.attitude, dt)) {jump_ = entered;}
  if (gap || next.raw != last_.raw) {stationary_since_ = entered;}
  // Each velocity is in the body axes of its own sample.
  const Eigen::Vector3d velocity = next.attitude * body_velocity;
  if (!gap) {integrated_ += .5 * (last_velocity_ + velocity) * dt;}
  last_velocity_ = velocity;
  if (gap || (next.raw_ns - start_ns_) * 1.e-9 >= timeout) {
    // Use the same position noise allowance as the existing raw discontinuity check.
    if (!gap && (next.raw - start_ - integrated_).norm() > RawObservation::kPositionSlack) {
      inconsistent_ = entered;
    }
    start_ = next.raw;
    start_ns_ = next.raw_ns;
    integrated_.setZero();
  }
  last_ = next;
}

/** The bridge creates its own session, independent of the driver's connection.
 * A normal correction revision within one session preserves the mission's coordinate basis.
 */
void OdinHealth::observe_session(const CalibrationEvidence::Extnav & status, bool armed)
{
  if (!status.odin_available || status.odin_session_id.empty() || !status.final_sample_available ||
    status.final_sample_odin_session_id != status.odin_session_id ||
    status.final_sample_revision != status.revision) {return;}
  if (armed && !session_.empty() && session_ != status.odin_session_id) {
    bridge_changed_ = true;
    if (corrected_ || status.correction_valid) {lost_basis_ = true;}
  }
  session_ = status.odin_session_id;
  corrected_ = status.correction_valid;
}

/** SYS_STATUS describes subsystem health, not proof of EKF fusion or absolute position. */
void OdinHealth::observe_fcu(Time entered, bool vision_fault, bool ahrs_fault)
{
  fcu_health_time_ = entered;
  fcu_warning_ = vision_fault ? "飞控报告视觉定位异常" :
    (ahrs_fault ? "飞控报告姿态航向参考系统异常" : nullptr);
}

void OdinHealth::disarm()
{
  lost_basis_ = bridge_changed_ = false;
  session_.clear();
}

/** Missing both bridge streams or the input and the vision output corroborates loss.
 * Replayed or invalid vision packets cannot keep a dead output alive.
 */
const char * OdinHealth::failure(Time now, const Samples & s, double timeout, bool admission) const
{
  if (lost_basis_) {return "extnav 会话更换，原 Tag 坐标基准已失效";}
  if (!stale(now, vision_, timeout)) {return nullptr;}
  if (admission) {return "等待 Odin 外部定位连续有效输出";}
  // DDS discovers each writer independently. A topic that has never been seen
  // cannot corroborate a vision gap while another localization stream is live.
  const auto aux = std::max(s.pose_entered, s.velocity_entered);
  const bool raw_missing = stale(now, s.raw_time, timeout);
  const bool aux_missing = stale(now, aux, timeout);
  if (raw_missing && (s.raw_time != Time{} || aux_missing)) {
    return "Odin 原始定位与 vision 输出均已中断";
  }
  if (aux_missing && aux != Time{}) {
    return "extnav 的 vision 和辅助输出均已中断";
  }
  if (invalid_since_ != Time{} && stale(vision_received_, invalid_since_, timeout) &&
    !stale(now, vision_received_, timeout))
  {
    return "vision 定位持续无效或源时间未推进";
  }
  return nullptr;
}

bool OdinHealth::raw_stationary(Time now, const Samples & samples, double timeout) const
{
  return stationary_since_ != Time{} && !stale(now, samples.raw_time, timeout) &&
    !stale(now, vision_, timeout) && stale(now, stationary_since_, timeout);
}

bool OdinHealth::position_conflict(Time now, const Samples & s, const LocalMeasurements<> & local,
  double timeout, double tolerance) const
{
  const auto & p = s.pose.pose.position;
  const auto & position = local.motion().position;
  return !stale(now, s.pose_entered, timeout) && local.fresh(now, timeout) &&
    std::hypot(p.x - position.x(), p.y - position.y()) > tolerance;
}

/** Keep comparisons involving shared estimator inputs advisory. */
const char * OdinHealth::warning(Time now, const Samples & s, const LocalMeasurements<> & local,
  bool moving, double timeout, double tolerance)
{
  const bool disagree = position_conflict(now, s, local, timeout, tolerance);
  const bool diverged = sustained(now, disagreement_since_, disagree, timeout);
  const bool stalled = sustained(now, fcu_stalled_since_, local.fresh(now, timeout) &&
    (!local.pose().progressing || !local.velocity().progressing), timeout);
  if (stale(now, vision_, timeout)) {return "未观察到有效的 vision 更新";}
  if (fcu_warning_ && !stale(now, fcu_health_time_, CalibrationEvidence::kStatusTimeout)) {
    return fcu_warning_;
  }
  if (stale(now, first_vision_, timeout) && stale(now, s.raw_time, timeout)) {
    return "机载未收到新鲜的 Odin 原始定位";
  }
  if (!stale(now, invalid_raw_, timeout)) {return "Odin 原始数据时间、位姿或速度无效";}
  if (!stale(now, jump_, timeout)) {return "Odin 原始位姿跳变";}
  if (moving && stationary_since_ != Time{} && stale(now, stationary_since_, timeout)) {
    return "运动期间 Odin 原始坐标持续不变";
  }
  if (!stale(now, inconsistent_, timeout)) {return "Odin 位移与速度积分不符";}
  if (diverged) {return "飞控与外部定位水平偏差持续超出航点容差";}
  if (stalled) {return "飞控本地遥测源时间未持续推进";}
  if (s.pose_entered != Time{} && stale(now, s.pose_entered, timeout)) {return "extnav 辅助位姿中断";}
  if (s.velocity_entered != Time{} && stale(now, s.velocity_entered, timeout)) {
    return "extnav 辅助速度中断";
  }
  if (bridge_changed_) {return "extnav 会话已更换，请核对局部原点";}
  if (s.extnav && (!s.extnav->odin_available ||
    stale(now, s.extnav_time, CalibrationEvidence::kStatusTimeout)))
  {
    return "extnav 状态异常或超时，仍在监测实际定位输出";
  }
  return nullptr;
}
}  // namespace onboard_control
