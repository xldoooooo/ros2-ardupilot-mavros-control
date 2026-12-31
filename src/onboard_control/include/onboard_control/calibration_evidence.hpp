/** @file calibration_evidence.hpp
 * @brief One latest sample per calibration input, shared read-only under the caller's lock.
 */
#pragma once

#include <optional>

#include <correction_interfaces/msg/correction_status.hpp>
#include <correction_interfaces/msg/extnav_correction_status.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "onboard_control/calibration_run.hpp"
#include "onboard_control/dob_controller.hpp"
#include "onboard_control/local_measurements.hpp"
#include "onboard_control/raw_observation.hpp"

namespace onboard_control
{
class CalibrationEvidence
{
public:
  using Status = correction_interfaces::msg::CorrectionStatus;
  using Extnav = correction_interfaces::msg::ExtnavCorrectionStatus;
  using Time = CalibrationRun::Time;
  using Run = CalibrationRun::State;
  // Service and bridge freshness limit. The same interval bounds initial raw-anchor capture.
  static constexpr double kStatusTimeout = 3.0;
  struct Samples
  {
    std::optional<Status> status;
    std::optional<Extnav> extnav;
    nav_msgs::msg::Odometry::ConstSharedPtr raw;
    // Preserve the offending payload for diagnostics without advancing the accepted Odin clock.
    nav_msgs::msg::Odometry::ConstSharedPtr rejected_frame;
    Time rejected_frame_time{};
    geometry_msgs::msg::PoseStamped pose;
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    Time status_time{}, extnav_time{}, raw_time{}, pose_time{}, velocity_time{};
    Time pose_entered{}, velocity_entered{};  // Before the control lock, unlike the timeout clocks.
    Time pose_advanced{}, velocity_advanced{};  // Repeated source stamps cannot certify recovery.
    std::int64_t raw_arrival_ns{}, pose_stamp{}, velocity_stamp{};
  };
  struct Fcu
  {
    const VehicleKinematics & vehicle;
    double yaw;
    LocalMeasurements<>::Evidence pose, velocity;
  };

  const Samples & samples() const {return samples_;}
  void observe(const Status & message);
  void observe(const Extnav & message);
  // Report even a transient clock interruption to the owner of the fusion dwell.
  bool observe(const geometry_msgs::msg::PoseStamped & message, Time entered = std::chrono::steady_clock::now());
  bool observe(const geometry_msgs::msg::TwistStamped & message, Time entered = std::chrono::steady_clock::now());
  void observe(nav_msgs::msg::Odometry::ConstSharedPtr message, std::int64_t arrival_ns,
    Time received = std::chrono::steady_clock::now(), bool anchored = false);

  bool available(Time now) const;
  bool can_claim(Time now, bool searching, unsigned protocol) const;
  bool current(Time now) const;
  bool same_session(const Run & run) const;
  bool released(const Run & run, Time since) const;
  bool velocity_ready(Time now, double timeout) const;
  bool applied(const Run & run) const;
  std::optional<CalibrationRun::Fusion> fusion(Time now, std::int64_t ros_now_ns, const Run & run,
    const Fcu & fcu, double pose_timeout, double distance_tolerance, double speed_tolerance) const;
  RawObservation raw_observation(Time now, std::int64_t stamp, double timeout) const;

private:
  Samples samples_;
  // Keep continuity faults visible to consumers without replacing the last usable raw sample.
  bool raw_reversed_{}, repeated_jump_{};
};
}  // namespace onboard_control
