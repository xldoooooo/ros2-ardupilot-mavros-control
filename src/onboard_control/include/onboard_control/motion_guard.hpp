/** @file motion_guard.hpp
 * @brief Monitor a horizontal leg in FCU-local axes. No ROS, camera or actuator dependencies.
 * Off and monitor preserve the path follower's own bounded-speed stop.
 */
#pragma once

#include "onboard_control/reference_generator.hpp"

namespace onboard_control
{
enum class MotionGuardState : std::uint8_t
{
  kIdle = 0, kNormal = 1, kSuspect = 2, kBraking = 3, kRecovering = 4
};

class MotionGuard
{
public:
  static constexpr double kConfirmation = .5;  // s of consistent evidence, independent of DDS freshness.
  struct Decision
  {
    bool brake{};        // Enforced stop or the path follower's original stop.
    bool restart{};      // Rebase a timed profile once, after the recovery dwell.
    bool hold_clock{};   // Do not let the trajectory run further ahead.
    bool limit_speed{};  // Suppress excess forward acceleration after DOB.
  };

  /** Start each leg with no suspicion, pending stop or recovery inherited from the last one. */
  void begin(MotionGuardMode mode, ReferenceGeneratorType method,
    const Eigen::Vector3d & start, const Eigen::Vector3d & goal,
    const ReferenceGeneratorParameters & limits);
  /** Adjust the leg geometry without releasing a confirmed stop. */
  void retarget(const Eigen::Vector3d & goal);
  /** Assess the previous nominal command against this tick's measurements, before advancing time. */
  Decision update(const GuidanceInput & input, const ControlReference & reference);
  /** Shape only the horizontal component along the leg, keeping steering and vertical trim. */
  GeneratedReference constrain(const GuidanceInput & input, const GeneratedReference & nominal,
    const Decision & decision);

  MotionGuardState state() const {return state_;}
  MotionGuardMode mode() const {return mode_;}
  const char * detail() const {return detail_;}

private:
  void start_window(double station);
  bool stalled(const GuidanceInput & input, double requested, bool verified_reverse);
  void damp_residual_motion(const GuidanceInput & input, ControlReference & control);
  void report(MotionGuardState state, const char * detail);

  MotionGuardMode mode_{MotionGuardMode::kOff};
  MotionGuardState state_{MotionGuardState::kIdle};
  const char * detail_{""};
  bool path_{}, step_{};
  Eigen::Vector2d axis_{Eigen::Vector2d::Zero()}, start_{Eigen::Vector2d::Zero()};
  Eigen::Vector2d goal_{Eigen::Vector2d::Zero()};
  double cruise_{}, acceleration_{}, deceleration_{};
  double step_speed_{};  // Attainable m/s for the stall check only. A position step has no profile.
  double origin_{}, resolution_{}, stalled_time_{}, direction_{};
  double external_travel_{};  // Signed speed integral over this window, in the requested direction.
  bool reverse_in_window_{};  // A corroborated velocity reversal can precede the position turn.
  double conflict_time_{}, clear_time_{}, speed_time_{};
  double expected_station_{};  // m along the leg, integrated only during requalification.
  bool stopped_{}, need_raw_{}, need_aux_{}, need_velocity_{}, holding_clock_{};
  bool wait_for_progress_{}, settling_{};  // Cancel residual retreat before starting a timed leg.
  double brake_speed_{}, brake_sign_{}, brake_height_{}, damping_budget_{}, live_time_{};
};
}  // namespace onboard_control
