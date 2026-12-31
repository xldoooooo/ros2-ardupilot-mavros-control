/** @file reference_state.hpp
 * @brief Own the FCU-local control target and yaw rate across task and mode changes.
 * Algorithms produce samples. Only these transitions commit a new target to the controller.
 */
#pragma once

#include <algorithm>
#include "onboard_control/reference_generator.hpp"

namespace onboard_control
{
class ReferenceState
{
public:
  const ControlReference & current() const {return target_;}
  double yaw_rate() const {return yaw_rate_;}

  /** A search stop freezes translation while keeping the heading command. */
  void stop_translation()
  {
    target_.along_track = {};
    target_.velocity.setZero();
    target_.acceleration.setZero();
  }

  /** Landing, handover, calibration and final hold also retire commanded turn rate. */
  void hold_target()
  {
    stop_translation();
    yaw_rate_ = 0.;
  }

  /** A planner wait can anchor at the measured position without changing generated yaw. */
  void hold_translation_at(const Eigen::Vector3d & position)
  {
    target_.position = position;
    stop_translation();
  }

  void hover_at(const Eigen::Vector3d & position, double yaw)
  {
    hold_translation_at(position);
    target_.yaw = yaw;
    yaw_rate_ = 0.;
  }

  /** The takeoff handover uses commanded local height but measured XY and yaw. */
  void retain_takeoff_height(double height) {target_.position.z() = height;}

  /** Rotate/translate an existing physical hold without changing the vertical datum. */
  void follow_calibration(const Eigen::Vector2d & position, double yaw)
  {
    target_.position.head<2>() = position;
    target_.yaw = yaw;
    hold_target();
  }

  /** Successive motion commands accumulate before the horizontal, vertical and turn limits. */
  void add_motion(
    const Eigen::Vector3d & delta, double yaw_delta, double max_xy, double max_z, double max_yaw_rate)
  {
    target_.velocity += delta;
    target_.acceleration.setZero();
    const double speed = target_.velocity.head<2>().norm();
    if (speed > max_xy) {target_.velocity.head<2>() *= max_xy / speed;}
    target_.velocity.z() = std::clamp(target_.velocity.z(), -max_z, max_z);
    yaw_rate_ = std::clamp(yaw_rate_ + yaw_delta, -max_yaw_rate, max_yaw_rate);
  }

  /** Bound the integrated virtual target relative to the measured FCU position. */
  void integrate_motion(
    const Eigen::Vector3d & position, double dt, double max_error_xy, double max_error_z)
  {
    target_.acceleration.setZero();
    target_.position += target_.velocity * dt;
    target_.yaw = normalize_angle(target_.yaw + yaw_rate_ * dt);
    Eigen::Vector2d error = target_.position.head<2>() - position.head<2>();
    if (error.norm() > max_error_xy) {
      error *= max_error_xy / error.norm();
      target_.position.x() = position.x() + error.x();
      target_.position.y() = position.y() + error.y();
    }
    target_.position.z() = std::clamp(
      target_.position.z(), position.z() - max_error_z, position.z() + max_error_z);
    target_.position.z() = std::max(target_.position.z(), 0.1);
  }

  /** A normal generator or map join supplies both the control target and its turn rate. */
  void sample(const GeneratedReference & generated)
  {
    target_ = generated.control;
    yaw_rate_ = generated.yaw_rate;
  }

  /** Straight Tag sweeps retain the existing yaw rate, unlike normal generator samples. */
  void follow_search(const GeneratedReference & generated) {target_ = generated.control;}

  /** Vision may adjust only horizontal position and its two derivatives. */
  void apply_line_correction(const ControlReference & adjusted)
  {
    target_.position.head<2>() = adjusted.position.head<2>();
    target_.velocity.head<2>() = adjusted.velocity.head<2>();
    target_.acceleration.head<2>() = adjusted.acceleration.head<2>();
  }

  /** A new planning wait can publish its initial deceleration in this same tick. */
  void begin_braking(const ControlReference & start, const Eigen::Vector3d & acceleration)
  {
    target_ = start;
    target_.acceleration = acceleration;
    yaw_rate_ = 0.;
  }

  /** The braking profile owns P/V/A and heading. It does not install a new turn rate. */
  void follow_brake(const ControlReference & braking) {target_ = braking;}

  /** Native polynomial samples have no commanded heading. Turn toward the current waypoint. */
  bool follow_planner(const ControlReference & sample, double yaw, double dt, double max_yaw_rate)
  {
    const double previous = target_.yaw;
    target_ = sample;
    const auto limited = limit_yaw_reference(previous, yaw, dt, max_yaw_rate);
    yaw_rate_ = limited.yaw_rate;
    target_.yaw = limited.yaw;
    return limited.finished;
  }

  /** Limit the combined generator and map join before evaluating arrival. */
  bool limit_waypoint_yaw(double previous, double dt, double max_yaw_rate)
  {
    const auto limited = limit_yaw_reference(previous, target_.yaw, dt, max_yaw_rate);
    target_.yaw = limited.yaw;
    yaw_rate_ = limited.yaw_rate;
    return limited.finished;
  }

private:
  ControlReference target_;
  double yaw_rate_{};
};
}  // namespace onboard_control
