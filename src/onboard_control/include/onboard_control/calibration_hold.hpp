/** @file calibration_hold.hpp
 * @brief Raw-Odin hover anchor and control-frame history, independent of the active controller.
 */
#pragma once

#include <optional>

#include "onboard_control/dob_controller.hpp"

namespace onboard_control
{
class CalibrationHold
{
public:
  struct Raw
  {
    Eigen::Vector2d position;
    Eigen::Vector3d body_velocity;
    Eigen::Quaterniond attitude;
  };
  struct Target
  {
    Eigen::Vector2d position;
    double yaw;
  };
  struct Transfer
  {
    double rotation;
    bool rebase;
  };
  struct Update
  {
    const char * failure{};
    std::optional<Target> target;
    std::optional<Transfer> transfer;
  };
  struct State
  {
    Eigen::Vector3d control_velocity{Eigen::Vector3d::Zero()};
    double frame_yaw{};
    bool using_raw_velocity{};
  };

  const State & state() const {return state_;}
  /** The acquisition clock is part of the origin until the physical hold is released. */
  bool anchored() const {return anchor_.has_value();}
  Update project(const Raw & raw, const VehicleKinematics & vehicle, double yaw,
    const ControlReference & reference, bool follow_fusion, bool update_reference);
  // Preserve the last projection for diagnostics until the next sample.
  void reset() {anchor_.reset(); state_.using_raw_velocity = false;}

private:
  State state_;
  std::optional<Target> anchor_;
};
}  // namespace onboard_control
