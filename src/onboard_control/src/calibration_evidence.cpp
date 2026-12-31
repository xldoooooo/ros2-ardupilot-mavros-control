/** @file calibration_evidence.cpp
 * @brief Match service results, bridge samples and measured FCU outputs on their original clocks.
 */
#include "onboard_control/calibration_evidence.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "onboard_control/reference_generator.hpp"

namespace onboard_control
{
namespace
{
using Clock = std::chrono::steady_clock;
// A yaw mismatch above five degrees cannot certify that FCU fusion has settled.
constexpr double kFusionYawTolerance = 5.0 * 3.14159265358979323846 / 180.0;
// A restarted device clock can rejoin after the bridge's default accepted-sample gap.
constexpr auto kOdinSessionGap = std::chrono::seconds(2);

/** Keep signed source times without throwing on a negative ROS header. */
std::int64_t stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1'000'000'000LL + stamp.nanosec;
}

/** A mapped line must still see a discontinuous origin on a rejected duplicate. */
bool conflicting_repeat(const geometry_msgs::msg::Pose & current, const geometry_msgs::msg::Pose & previous)
{
  const auto & p = current.position;
  const auto & q = current.orientation;
  const auto & last = previous.position;
  const auto & rotation = previous.orientation;
  RawObservation observation;
  observation.raw = {p.x, p.y, p.z};
  observation.attitude = {q.w, q.x, q.y, q.z};
  return !observation.raw.allFinite() || !observation.attitude.coeffs().allFinite() ||
    std::abs(observation.attitude.norm() - 1.) >= 1.e-3 ||
    observation.jumped_from({last.x, last.y, last.z},
    {rotation.w, rotation.x, rotation.y, rotation.z}, 0.);
}
}  // namespace

// Keep receipt time after the copy, distinct from acquisition and ROS callback entry time.
void CalibrationEvidence::observe(const Status & message)
{
  samples_.status = message;
  samples_.status_time = Clock::now();
}

void CalibrationEvidence::observe(const Extnav & message)
{
  samples_.extnav = message;
  samples_.extnav_time = Clock::now();
}

/** Compare adjacent stamps so a single future outlier cannot poison subsequent jobs. */
bool CalibrationEvidence::observe(const geometry_msgs::msg::PoseStamped & message, Time entered)
{
  samples_.pose_entered = entered;
  samples_.pose = message;
  samples_.pose_time = Clock::now();
  const auto previous = std::exchange(samples_.pose_stamp, stamp_ns(message.header.stamp));
  if (samples_.pose_stamp > previous) {samples_.pose_advanced = entered;}
  return samples_.pose_stamp > previous;
}

/** Velocity has its own publisher and may stall independently of pose. */
bool CalibrationEvidence::observe(const geometry_msgs::msg::TwistStamped & message, Time entered)
{
  samples_.velocity_entered = entered;
  const auto & v = message.twist.linear;
  samples_.velocity = {v.x, v.y, v.z};
  samples_.velocity_time = Clock::now();
  const auto previous = std::exchange(samples_.velocity_stamp, stamp_ns(message.header.stamp));
  if (samples_.velocity_stamp > previous) {samples_.velocity_advanced = entered;}
  return samples_.velocity_stamp > previous;
}

/** Order positive source stamps like extnav. Replays must not move or refresh a hover anchor. */
void CalibrationEvidence::observe(nav_msgs::msg::Odometry::ConstSharedPtr message,
  std::int64_t arrival_ns, Time received, bool anchored)
{
  raw_reversed_ = repeated_jump_ = false;
  if (message->header.frame_id != "odom" || message->child_frame_id != "fcu") {
    samples_.rejected_frame = std::move(message);
    samples_.rejected_frame_time = received;
    return;
  }
  if (samples_.raw) {
    const auto stamp = stamp_ns(message->header.stamp);
    const auto previous = stamp_ns(samples_.raw->header.stamp);
    // A held origin cannot switch from an established clock to an unstamped or restarted one.
    if (previous > 0 && (stamp > 0 || anchored)) {
      if (stamp == previous) {
        repeated_jump_ = conflicting_repeat(message->pose.pose, samples_.raw->pose.pose);
        return;
      }
      if (stamp < previous && (anchored || received - samples_.raw_time <= kOdinSessionGap)) {
        raw_reversed_ = true;
        return;
      }
    }
  }
  // Only a newly admitted odom/fcu sample clears a frame fault.
  samples_.rejected_frame.reset();
  samples_.raw = std::move(message);
  samples_.raw_arrival_ns = arrival_ns;
  samples_.raw_time = received;
}

bool CalibrationEvidence::available(Time now) const
{
  return samples_.status && samples_.status->service_available &&
    std::chrono::duration<double>(now - samples_.status_time).count() <= kStatusTimeout;
}

bool CalibrationEvidence::current(Time now) const
{
  return samples_.status && samples_.extnav &&
    std::chrono::duration<double>(now - samples_.status_time).count() <= kStatusTimeout &&
    std::chrono::duration<double>(now - samples_.extnav_time).count() <= kStatusTimeout;
}

/** Arrival also requires a live, idle service and a usable Odin session. */
bool CalibrationEvidence::can_claim(Time now, bool searching, unsigned protocol) const
{
  if (!current(now)) {return false;}
  const auto & status = *samples_.status;
  const auto & extnav = *samples_.extnav;
  return status.service_available && !status.active &&
    status.application_state != status.APPLICATION_UNKNOWN &&
    (!searching || status.tag_search_protocol == protocol) &&
    extnav.service_available && extnav.odin_available && !extnav.odin_session_id.empty();
}

bool CalibrationEvidence::same_session(const Run & run) const
{
  return samples_.status && samples_.status->service_available &&
    samples_.status->service_instance_id == run.instance && samples_.extnav &&
    samples_.extnav->service_available && samples_.extnav->odin_available &&
    samples_.extnav->odin_session_id == run.session;
}

/** A fresh heartbeat after the dwell must release the exact job before line corrections resume. */
bool CalibrationEvidence::released(const Run & run, Time since) const
{
  if (!samples_.status || samples_.status_time <= since) {return false;}
  const auto & job = *samples_.status;
  return job.service_instance_id == run.instance && job.job_id == run.job &&
    job.resources_released && !job.active && !job.automatic_owner_releasing && job.automatic_owner.empty();
}

bool CalibrationEvidence::velocity_ready(Time now, double timeout) const
{
  if (samples_.velocity_time == Time{} ||
    std::chrono::duration<double>(now - samples_.velocity_time).count() > timeout) {return false;}
  return samples_.velocity.allFinite();
}

/** Reconcile the terminal result with the frozen sample of this exact application. */
bool CalibrationEvidence::applied(const Run & run) const
{
  if (!samples_.status || !samples_.extnav) {return false;}
  const auto & status = *samples_.status;
  const auto & extnav = *samples_.extnav;
  // Older status publishers omit the per-job and window session. An explicit mismatch is binding.
  const auto compatible = [&run](const std::string & session) {
      return session.empty() || session == run.session;
    };
  return status.job_id == run.job && status.state == Status::STATE_SUCCEEDED && status.resources_released &&
    compatible(status.odin_session_id) && compatible(status.window_odin_session_id) &&
    compatible(status.service_odin_session_id) &&
    (status.job_source_id.empty() || status.job_source_id == run.source) &&
    (run.stage != CalibrationStage::kFusion ||
    (extnav.revision == run.applied_revision && status.window_revision == run.window_revision)) &&
    status.window_saved && status.extnav_applied &&
    (status.application_state == Status::APPLICATION_APPLIED_ACK ||
    status.application_state == Status::APPLICATION_APPLIED_STATUS) &&
    extnav.correction_valid && extnav.applied_job_id == run.job &&
    extnav.revision == status.extnav_revision && extnav.revision > run.base_revision &&
    extnav.final_sample_available && extnav.final_sample_correction_valid &&
    extnav.final_sample_revision == extnav.revision &&
    extnav.final_sample_odin_session_id == run.session;
}

/** Retain the callback entry time paired with each source stamp for the full dwell. */
std::optional<CalibrationRun::Fusion> CalibrationEvidence::fusion(Time now,
  std::int64_t ros_now_ns, const Run & run, const Fcu & fcu, double pose_timeout,
  double distance_tolerance, double speed_tolerance) const
{
  // Callback entry fences queued work. A leading source stamp cannot certify a later callback.
  const std::array entered{fcu.pose.entered, fcu.velocity.entered,
    samples_.pose_entered, samples_.velocity_entered};
  if (*std::min_element(entered.begin(), entered.end()) <= run.application_time) {return std::nullopt;}
  const auto current_source = [&](std::int64_t stamp) {
      return stamp > run.application_stamp && std::abs(ros_now_ns - stamp) * 1.e-9 <= pose_timeout;
    };
  const auto follows = [&](const LocalMeasurements<>::Evidence & sample) {
      return sample.valid && sample.progressing &&
        (!sample.source_ns || current_source(*sample.source_ns));
    };
  if (!follows(fcu.pose) || !follows(fcu.velocity) ||
    !current_source(samples_.pose_stamp) || !current_source(samples_.velocity_stamp))
  {
    return std::nullopt;
  }
  const auto & pose = samples_.pose.pose;
  tf2::Quaternion attitude;
  tf2::fromMsg(pose.orientation, attitude);
  double roll, pitch, yaw;
  tf2::Matrix3x3(attitude).getRPY(roll, pitch, yaw);
  const double distance = std::hypot(fcu.vehicle.position.x() - pose.position.x,
    fcu.vehicle.position.y() - pose.position.y);
  const bool settled = std::chrono::duration<double>(now - samples_.pose_time).count() < pose_timeout &&
    std::isfinite(distance) &&
    distance <= distance_tolerance && std::abs(normalize_angle(fcu.yaw - yaw)) <= kFusionYawTolerance &&
    fcu.vehicle.velocity.norm() <= speed_tolerance &&
    samples_.velocity.head<2>().norm() <= speed_tolerance &&
    (fcu.vehicle.velocity - samples_.velocity).head<2>().norm() <= speed_tolerance;
  if (!settled) {return std::nullopt;}
  return CalibrationRun::Fusion{entered, {fcu.pose.source_ns.value_or(0), fcu.velocity.source_ns.value_or(0),
    samples_.pose_stamp, samples_.velocity_stamp}};
}

/** Snapshot the exact extnav sample convention. Missing status is never an identity transform. */
RawObservation CalibrationEvidence::raw_observation(Time now, std::int64_t stamp, double timeout) const
{
  RawObservation input;
  input.now_ns = stamp;
  if (samples_.extnav) {
    const auto & e = *samples_.extnav;
    auto & b = input.basis;
    b.session = e.odin_session_id;
    b.revision = e.revision;
    b.corrected = e.correction_valid;
    b.origin = {e.lever_arm_x_m, e.lever_arm_y_m, e.lever_arm_z_m};
    b.translation = {e.correction_x_m, e.correction_y_m};
    b.yaw = e.correction_yaw_deg * std::acos(-1.) / 180.;
    const auto mode = b.corrected ? "tag_world_xy_local_z" : "local_identity_origin";
    b.known = e.interface_version == "2.0" && e.service_available && e.odin_available &&
      !b.session.empty() && e.final_sample_available && e.final_sample_odin_session_id == b.session &&
      e.final_sample_revision == b.revision && e.final_sample_correction_valid == b.corrected &&
      e.final_sample_reference_mode == mode && e.horizontal_reference_mode == mode &&
      std::chrono::duration<double>(now - samples_.extnav_time).count() <= kStatusTimeout;
  }
  if (samples_.raw) {
    const auto & odom = *samples_.raw;
    const auto & p = odom.pose.pose.position;
    const auto & q = odom.pose.pose.orientation;
    input.raw_ns = stamp_ns(odom.header.stamp);
    input.repeated_jump = repeated_jump_;
    input.raw_arrival_ns = samples_.raw_arrival_ns;
    input.raw = {p.x, p.y, p.z};
    input.attitude = {q.w, q.x, q.y, q.z};
    // The refresh Odin header uses device uptime. Preserve it to detect resets, but match
    // such samples by callback arrival, exactly as the independent correction synchronizer does.
    const auto sample = RawObservation::separate_clocks(input.raw_ns, input.raw_arrival_ns) ?
      input.raw_arrival_ns : input.raw_ns;
    input.raw_valid = !raw_reversed_ && !samples_.rejected_frame &&
      std::chrono::duration<double>(now - samples_.raw_time).count() <= timeout &&
      input.raw_ns > 0 && input.raw_arrival_ns > 0 &&
      std::abs(input.now_ns - sample) * 1.e-9 <= timeout;
  }
  return input;
}
}  // namespace onboard_control
