/** @file waypoint_segment.hpp
 * @brief Own the selected waypoint profile, its phase and the local segment's map correction.
 * The task owns the route. The controller's target is committed separately after sampling.
 */
#pragma once

#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>

#include "onboard_control/navigation_frame.hpp"
#include "onboard_control/motion_guard.hpp"
#include "onboard_control/reference_generator.hpp"

namespace onboard_control
{
class WaypointSegment
{
public:
  using Time = std::chrono::steady_clock::time_point;
  struct Goal
  {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    double yaw{};
    Eigen::Vector2d line_start{Eigen::Vector2d::Zero()};  // Projected with this exact endpoint.
  };
  struct RetargetLimits
  {
    double distance, yaw, interval;
  };

  ReferenceGeneratorType method() const {return method_;}
  ReferencePhase phase() const {return phase_;}
  bool has_profile() const {return generator_ != nullptr;}
  bool initialized() const {return index_.has_value();}
  bool needs_start(std::size_t index) const {return index_ != index;}
  bool step() const {return method_ == ReferenceGeneratorType::kStepPosition;}
  /** Use one accepted map projection for both the profile and the optional line adjustment. */
  const Goal & accepted_goal() const {return latest_;}
  /** A large correction waiting for its join must not finish the old line segment. */
  bool retarget_pending() const {return retarget_pending_;}

  /** The node selects both profiles before attempting to construct the generator. */
  void select(ReferenceGeneratorType method) {method_ = method;}
  void prepare(const ReferenceGeneratorParameters & parameters,
    MotionGuardMode mode = MotionGuardMode::kMonitor)
  {
    replace_profile(parameters);
    guard_mode_ = mode;
    limits_ = parameters;
    index_.reset();
  }

  /** A capability change during a wait replaces the profile but retains the segment identity. */
  void replace_profile(const ReferenceGeneratorParameters & parameters)
  {
    generator_ = make_waypoint_guidance(method_, parameters);
  }

  /** Capture the map baseline before optional search and line preparation. */
  void anchor(const Goal & goal)
  {
    base_ = goal;
    latest_ = goal;
    retarget_pending_ = false;
    join_.clear();
  }

  GeneratedReference initial_sample(const Eigen::Vector3d & start, double yaw)
  {
    guard_.begin(guard_mode_, method_, start, base_.position, limits_);
    generator_->reset(start, yaw, base_.position, normalize_angle(base_.yaw));
    nominal_ = generator_->sample();
    return nominal_;
  }

  /** Commit the index only after the initial reference has reached the controller. */
  void started(std::size_t index, const GeneratedReference & sample)
  {
    phase_ = sample.phase;
    index_ = index;
  }

  /** Evaluate once per ordinary waypoint tick. The planner, calibration and manual modes bypass it. */
  GeneratedReference advance(GuidanceInput input)
  {
    const auto decision = guard_.update(input, nominal_.control);
    if (decision.restart) {
      // Resume at the measured station, never replay the missed time or chase a stale point.
      Eigen::Vector3d position = input.measured.position;
      position.z() = nominal_.control.position.z();
      resume_line(position, nominal_.control.yaw, latest_);
      guard_.begin(guard_mode_, method_, position, latest_.position, limits_);
    }
    input.pause = decision.brake;
    if (method_ == ReferenceGeneratorType::kPathFollow || (!decision.brake && !decision.hold_clock)) {
      nominal_ = generator_->advance(input, join_);
    }
    return guard_.constrain(input, nominal_, decision);
  }
  const MotionGuard & guard() const {return guard_;}
  void suspend_guard() {guard_ = {};}
  // The obstacle-checked profile owns its braking policy and has no regular-leg measurements.
  GeneratedReference advance(double dt) {return generator_->advance(GuidanceInput{dt}, join_);}

  /** Record movement relative to the last accepted target, before restarting arrival checks. */
  bool accept_retarget(Time now, const Goal & goal, RetargetLimits limits)
  {
    const bool moved = (goal.position - latest_.position).norm() > limits.distance ||
      std::abs(normalize_angle(goal.yaw - latest_.yaw)) > limits.yaw;
    const bool due = std::chrono::duration<double>(now - last_retarget_).count() >= limits.interval;
    retarget_pending_ = moved && !due;
    if (moved && due) {
      last_retarget_ = now;
      latest_ = goal;
      return true;
    }
    return false;
  }

  /** Corrections are absolute offsets from the original profile, including after a second join. */
  void join_target(const Goal & goal, double duration)
  {
    guard_.retarget(goal.position);
    join_.retarget(goal.position - base_.position, normalize_angle(goal.yaw - base_.yaw), duration);
  }

  // An in-flight CHECK_LINE preserves the current profile until the new endpoint is cleared.
  void await_line_check() {pending_line_ = true;}
  void revoke_line_check() {pending_line_ = false;}
  bool line_check_pending() const {return pending_line_;}

  void line_cleared(const Goal & goal, double duration)
  {
    join_target(goal, duration);
    pending_line_ = false;
  }

  /** A stop/restart resets the profile at the measured position, unlike a moving line correction. */
  void resume_line(const Eigen::Vector3d & position, double yaw, const Goal & goal)
  {
    generator_->reset(position, yaw, goal.position, normalize_angle(goal.yaw));
    resume_anchor(goal);
  }

  // Search resumes its own motion generator before refreshing this shared map baseline.
  void resume_anchor(const Goal & goal)
  {
    anchor(goal);
    pending_line_ = false;
  }

  /** Ordinary and Tag references report the generator's own phase before any line guard. */
  bool sampled(const GeneratedReference & sample)
  {
    phase_ = sample.phase;
    return sample.finished;
  }

  /** The obstacle-checked line can keep joining after the profile has finished. */
  void sampled_checked_line(const GeneratedReference & sample)
  {
    phase_ = !sample.finished && sample.phase == ReferencePhase::kComplete ?
      ReferencePhase::kCruising : sample.phase;
  }

  void sampled_planner(bool at_goal, bool yaw_finished)
  {
    phase_ = at_goal && yaw_finished ? ReferencePhase::kComplete : ReferencePhase::kCruising;
  }

  /** A remaining line correction or heading turn postpones arrival even at a complete profile. */
  bool finish_tick(bool position_finished, bool yaw_finished)
  {
    const bool finished = position_finished && yaw_finished;
    if (!finished && phase_ == ReferencePhase::kComplete) {phase_ = ReferencePhase::kCruising;}
    return finished;
  }

  void wait_for_plan() {phase_ = ReferencePhase::kIdle;}
  void hold_final_point() {phase_ = ReferencePhase::kComplete; guard_ = {};}
  void next_point() {index_.reset(); guard_ = {};}
  void calibration_finished()
  {
    join_ = NavigationReferenceJoin{};
    index_.reset();
  }

  // Clear the join before cancelling native goals, release the profile afterwards, then retire
  // the reported method only after the waypoint task has cleared its retry state.
  void clear_join() {join_.clear();}
  void release_profile() {generator_.reset(); index_.reset(); guard_ = {};}
  void retire()
  {
    method_ = ReferenceGeneratorType::kStepPosition;
    phase_ = ReferencePhase::kIdle;
  }

private:
  ReferenceGeneratorType method_{ReferenceGeneratorType::kStepPosition};
  ReferencePhase phase_{ReferencePhase::kIdle};
  std::unique_ptr<WaypointGuidance> generator_;
  MotionGuardMode guard_mode_{MotionGuardMode::kMonitor};
  ReferenceGeneratorParameters limits_;
  MotionGuard guard_;
  GeneratedReference nominal_;  // Keep line corrections out of progress and restart geometry.
  std::optional<std::size_t> index_;
  NavigationReferenceJoin join_;
  Goal base_, latest_;
  Time last_retarget_{};  // The retarget interval spans point, task and calibration boundaries.
  bool retarget_pending_{};  // Larger than the existing threshold, but still inside the cooldown.
  bool pending_line_{};
};
}  // namespace onboard_control
