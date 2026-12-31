/** @file odin_health.hpp
 * @brief Separate loss of external navigation from advisory motion discrepancies.
 * All freshness decisions use callback entry on the onboard steady clock.
 */
#pragma once

#include "onboard_control/calibration_evidence.hpp"

namespace onboard_control
{
class OdinHealth
{
public:
  using Time = CalibrationEvidence::Time;
  using Samples = CalibrationEvidence::Samples;

  void observe_vision(const geometry_msgs::msg::PoseStamped & pose, Time entered,
    const Samples & samples, double timeout);
  void observe_session(const CalibrationEvidence::Extnav & status, bool armed);
  void observe_fcu(Time entered, bool vision_fault, bool ahrs_fault);
  void disarm();

  /** Only fresh, repeating coordinates count. A missing auxiliary topic is not a freeze. */
  bool raw_stationary(Time now, const Samples & samples, double timeout) const;
  /** Compare the corrected external pose and FCU in the same local frame. */
  bool position_conflict(Time now, const Samples & samples, const LocalMeasurements<> & local,
    double timeout, double tolerance) const;

  /** A single observer missing data is insufficient to initiate an airborne LAND. */
  const char * failure(Time now, const Samples & samples, double timeout, bool admission) const;
  /** Motion checks only issue warnings, even when a commanded translation is not observed. */
  const char * warning(Time now, const Samples & samples, const LocalMeasurements<> & local,
    bool moving, double timeout, double tolerance);

private:
  std::int64_t candidate_stamp_{}, confirmed_stamp_{}, last_advance_stamp_{};
  Time vision_{}, first_vision_{}, vision_received_{}, candidate_time_{}, invalid_since_{};
  std::string session_;
  bool corrected_{}, lost_basis_{}, bridge_changed_{};
  Time fcu_health_time_{};
  const char * fcu_warning_{};

  // Raw coordinates never include a Tag rebase. Compare only across contiguous source times.
  RawObservation last_;
  Eigen::Vector3d start_{Eigen::Vector3d::Zero()}, integrated_{Eigen::Vector3d::Zero()};
  std::int64_t start_ns_{};
  Eigen::Vector3d last_velocity_{Eigen::Vector3d::Zero()};
  Time invalid_raw_{}, jump_{}, inconsistent_{}, stationary_since_{}, disagreement_since_{}, fcu_stalled_since_{};
};
}  // namespace onboard_control
