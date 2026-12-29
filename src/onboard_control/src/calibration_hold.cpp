/** @file calibration_hold.cpp
 * @brief Keep the same physical error as the FCU frame moves during Tag application.
 */
#include "onboard_control/calibration_hold.hpp"

#include <cmath>

#include "onboard_control/reference_generator.hpp"

namespace onboard_control
{
/** A cancellation still rotates controller history, without replacing the new hover reference. */
CalibrationHold::Update CalibrationHold::project(const Raw & raw, const VehicleKinematics & vehicle,
  double yaw, const ControlReference & reference, bool follow_fusion, bool update_reference)
{
  if (!raw.position.allFinite()) {return {"calibration_raw_xy_nonfinite", {}, {}};}
  if (!raw.body_velocity.allFinite()) {return {"calibration_raw_velocity_nonfinite", {}, {}};}
  auto attitude = raw.attitude;
  if (!attitude.coeffs().allFinite() || !std::isfinite(attitude.squaredNorm()) ||
    attitude.squaredNorm() <= 0.0)
  {
    return {"calibration_raw_quaternion_invalid", {}, {}};
  }
  attitude.normalize();
  const auto raw_rotation = attitude.toRotationMatrix();
  const double raw_yaw = std::atan2(raw_rotation(1, 0), raw_rotation(0, 0));
  const double frame_yaw = normalize_angle(yaw - raw_yaw);
  const Eigen::Rotation2Dd raw_to_fcu(frame_yaw);
  if (!anchor_) {
    // Preserve the existing hover error, not the vehicle's slightly displaced current position.
    anchor_ = Target{raw.position + raw_to_fcu.inverse() * (reference.position - vehicle.position).head<2>(),
      normalize_angle(raw_yaw + reference.yaw - yaw)};
    state_.frame_yaw = frame_yaw;
  }
  Update result;
  if (follow_fusion) {
    if (update_reference) {
      result.target = Target{vehicle.position.head<2>() + raw_to_fcu * (anchor_->position - raw.position),
        normalize_angle(yaw + anchor_->yaw - raw_yaw)};
    }
    const Eigen::Vector3d raw_velocity = raw_rotation * raw.body_velocity;
    state_.control_velocity = vehicle.velocity;
    state_.control_velocity.head<2>() = raw_to_fcu * raw_velocity.head<2>();
    result.transfer = Transfer{normalize_angle(frame_yaw - state_.frame_yaw), !state_.using_raw_velocity};
    state_.using_raw_velocity = true;
  }
  state_.frame_yaw = frame_yaw;
  return result;
}
}  // namespace onboard_control
