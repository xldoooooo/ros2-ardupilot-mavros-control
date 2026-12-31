/** @file motion_guard.cpp
 * @brief One evidence window for both waypoint methods. Keep observation separate from actuation.
 */
#include "onboard_control/motion_guard.hpp"

#include <algorithm>
#include <cmath>

namespace onboard_control
{
namespace
{
constexpr double kMismatch = .30;  // m, external and FCU positions in the same local frame.
constexpr double kVelocityTolerance = .24;  // m/s, 12 cm raw position slack over a half-second window.
constexpr double kReleaseRatio = .8;  // Hysteresis on position mismatch and reference lead.
constexpr double kProgressRatio = .10;  // Detect a stall below 10% of commanded travel per window.
constexpr double kLead = .80;  // m of acceptable forward lead for a timed, moving reference.
constexpr double kSpeedMargin = .15;  // m/s, allow normal speed regulation around cruise.
constexpr double kDebounce = .10;  // s, reject isolated discrepancies before issuing a caution.
constexpr double kDampingTime = 1.;  // s, remove confirmed residual speed without a reverse step.

/** One delayed callback cannot confirm an anomaly or clear it. Match the controller's 20 Hz floor. */
double observation_time(double dt) {return std::clamp(dt, 0., .05);}
}  // namespace

void MotionGuard::begin(MotionGuardMode mode, ReferenceGeneratorType method,
  const Eigen::Vector3d & start, const Eigen::Vector3d & goal,
  const ReferenceGeneratorParameters & limits)
{
  *this = {};
  start_ = start.head<2>();
  mode_ = mode;
  path_ = method == ReferenceGeneratorType::kPathFollow;
  step_ = method == ReferenceGeneratorType::kStepPosition;
  retarget(goal);
  // Each generator can override the shared straight/line defaults independently.
  if (method == ReferenceGeneratorType::kTrapezoidalProfile) {
    cruise_ = limits.trapezoidal.max_velocity_xy;
    acceleration_ = limits.trapezoidal.max_acceleration_xy;
    deceleration_ = limits.trapezoidal.max_deceleration_xy;
  } else if (method == ReferenceGeneratorType::kSecondOrderFilter) {
    cruise_ = limits.second_order.max_velocity_xy;
    acceleration_ = deceleration_ = limits.second_order.max_acceleration_xy;
  } else {
    cruise_ = limits.s_curve.max_velocity_xy;
    acceleration_ = limits.s_curve.max_acceleration_xy;
    deceleration_ = limits.s_curve.max_deceleration_xy;
  }
}

void MotionGuard::retarget(const Eigen::Vector3d & goal)
{
  goal_ = goal.head<2>();
  if (stopped_) {return;}  // A map change alone cannot release or reverse an active brake.
  const Eigen::Vector2d delta = goal_ - start_;
  if (delta.norm() <= kCaptureDistance) {
    axis_.setZero();
    settling_ = false;
    report(MotionGuardState::kIdle, "");
  } else {
    axis_ = delta.normalized();
    if (state_ == MotionGuardState::kIdle) {report(MotionGuardState::kNormal, "");}
  }
  // Re-anchor progress on the next tick. Keep discrepancy timers across map joins.
  direction_ = 0.;
}

void MotionGuard::report(MotionGuardState state, const char * detail)
{
  if (mode_ == MotionGuardMode::kOff) {return;}
  state_ = state;
  detail_ = detail;
}

void MotionGuard::start_window(double station)
{
  origin_ = station;
  stalled_time_ = resolution_ = external_travel_ = 0.;
  reverse_in_window_ = false;
}

/** Measure signed travel without accumulating path length from a back-and-forth wobble. */
bool MotionGuard::stalled(const GuidanceInput & input, double requested, bool verified_reverse)
{
  const double position = axis_.dot(input.measured.position.head<2>());
  const double remaining = axis_.dot(goal_) - position;
  const bool waiting = stalled_time_ >= kConfirmation;
  if (!waiting && (requested * remaining <= 0. || direction_ * requested <= 0.)) {
    direction_ = std::copysign(1., requested);
    start_window(position);
    return false;
  }
  const bool sources_live = !waiting && input.local_progressing &&
    input.external_velocity && input.stationary_seconds && *input.stationary_seconds < kDebounce &&
    input.position_error && *input.position_error < kReleaseRatio * kMismatch;
  if (!waiting) {
    // Compare travel over the same interval. The latest speed overstates an accelerating start.
    const double dt = observation_time(input.dt);
    stalled_time_ += dt;
    resolution_ += kProgressRatio * std::abs(requested) * dt;
    external_travel_ = sources_live ?
      external_travel_ + direction_ * axis_.dot(*input.external_velocity) * dt : 0.;
  }
  const double progress = direction_ * (position - origin_);
  // Re-anchor a real retreat before the aircraft starts moving forward again. Keep
  // the full-window threshold for reverse motion so jitter cannot move both anchors.
  const double retreat = std::max(resolution_, kProgressRatio * std::abs(requested) * kConfirmation);
  // At a slow turn the FCU speed can change sign before the measured position.
  // Accept retreat only with signed external travel and a full retreat in position.
  const bool corroborated = sources_live && input.velocity_consistent;
  const bool slow_retreat = corroborated && external_travel_ <= -resolution_ &&
    std::abs(axis_.dot(input.measured.velocity.head<2>())) <= kCaptureSpeed &&
    input.velocity_error().value_or(0.) <= kVelocityTolerance;
  const bool retreating = settling_ || verified_reverse || slow_retreat ||
    (corroborated && reverse_in_window_);
  if (progress >= resolution_ || (retreating && progress <= -retreat) ||
    std::abs(remaining) <= kCaptureDistance)
  {
    start_window(position);
  } else if (waiting && progress <= -resolution_) {
    origin_ = position;
  }
  reverse_in_window_ = corroborated && (reverse_in_window_ || verified_reverse);
  return stalled_time_ >= kConfirmation;
}

MotionGuard::Decision MotionGuard::update(const GuidanceInput & input, const ControlReference & ref)
{
  Decision action;
  if (axis_.isZero(0.) || (mode_ == MotionGuardMode::kOff && !path_)) {return action;}
  const bool enforce = mode_ == MotionGuardMode::kEnforce;
  const double dt = observation_time(input.dt);
  const double velocity = axis_.dot(input.measured.velocity.head<2>());
  const double lead = axis_.dot((ref.position - input.measured.position).head<2>());
  // A step encodes its entire leg in position. It has neither a time lead nor a speed profile.
  const double nominal_speed = axis_.dot(ref.velocity.head<2>());
  const bool position_only = !path_ && std::abs(lead) > kMismatch && (step_ || nominal_speed == 0.);
  double requested = position_only ? std::copysign(cruise_, lead) : nominal_speed;
  if (step_ && position_only && !stopped_) {
    // Use the same ramp as the forward limit. Expecting the full cruise speed
    // from rest would reject a healthy step during its first observation window.
    if (direction_ * requested <= 0.) {step_speed_ = 0.;}
    step_speed_ = std::min(cruise_, step_speed_ + acceleration_ * dt);
    requested = std::copysign(step_speed_, requested);
  }
  if (settling_) {requested = std::max(0., -velocity);}
  const bool moving = std::abs(requested) > 0.;
  const bool conflict = input.position_error && *input.position_error > kMismatch;
  const bool aligned = input.position_error && *input.position_error < kReleaseRatio * kMismatch;
  const bool velocity_ok = input.velocity_error().value_or(0.) <= kVelocityTolerance;
  const bool repeated = input.stationary_seconds && *input.stationary_seconds >= kDebounce;
  const bool raw_live = input.stationary_seconds && !repeated;
  const bool preview = repeated && moving && std::abs(velocity) > kSpeedMargin;
  const bool too_fast = std::abs(velocity) > cruise_ + kSpeedMargin;
  speed_time_ = too_fast ? speed_time_ + dt : 0.;
  conflict_time_ = conflict ? conflict_time_ + dt : 0.;
  // During a real retreat the FCU speed can lag the turn-around. Require the same
  // direction and either close speeds or raw displacement confirming the velocity.
  const bool verified_reverse = raw_live && aligned && input.local_progressing &&
    (velocity_ok || input.velocity_consistent) && velocity * direction_ < 0. &&
    (!input.external_velocity || axis_.dot(*input.external_velocity) * direction_ < 0.);
  // Once genuine movement clears a stall, a paused profile must not demand further
  // progress during the recovery dwell. Replayed FCU samples cannot clear it.
  const bool no_progress = (!stopped_ || wait_for_progress_) &&
    ((stopped_ && !input.local_progressing) || stalled(input, requested, verified_reverse));
  if (stopped_ && !no_progress) {wait_for_progress_ = false;}
  const bool frozen = input.stationary_seconds && *input.stationary_seconds >= kConfirmation &&
    (moving || stopped_) && (conflict || no_progress || std::abs(velocity) > kSpeedMargin);
  const bool mismatch = conflict_time_ >= kConfirmation;
  const bool fault = frozen || mismatch || no_progress;
  if (fault && !stopped_) {
    stopped_ = true;
    wait_for_progress_ = no_progress && !repeated && !mismatch;
    // A position step has no nominal speed. Do not invent a reverse impulse at rest.
    const double speed = position_only ? (velocity * requested > 0. ? velocity : 0.) : requested;
    brake_speed_ = settling_ ? 0. : std::clamp(speed, -cruise_, cruise_);
    settling_ = false;
    brake_sign_ = std::copysign(1., brake_speed_);
    brake_height_ = ref.position.z();
    damping_budget_ = std::abs(brake_speed_);
    live_time_ = 0.;
    holding_clock_ = false;
  }
  if (stopped_) {
    // A new source must contribute its own full window before release.
    if ((!need_raw_ && input.stationary_seconds) || (!need_aux_ && input.position_error) ||
      (!need_velocity_ && input.external_velocity))
    {
      clear_time_ = 0.;
    }
    need_raw_ |= input.stationary_seconds.has_value();
    need_aux_ |= input.position_error.has_value();
    need_velocity_ |= input.external_velocity.has_value();
    // A missing source cannot clear a previous disagreement. Wait for a continuous clean window.
    const bool aligned_now = !fault && input.local_progressing && (!need_raw_ || raw_live) &&
      (!need_aux_ || aligned) && (!need_velocity_ || (input.external_velocity && velocity_ok));
    // While the estimator corrects a position, two instantaneous velocities can agree
    // long before their implied travel matches the FCU displacement. Check both.
    bool travel_ok = true;
    if (aligned_now && input.external_velocity) {
      const double station = axis_.dot(input.measured.position.head<2>());
      if (clear_time_ == 0.) {expected_station_ = station;}
      else {expected_station_ += axis_.dot(*input.external_velocity) * dt;}
      travel_ok = std::abs(station - expected_station_) <= kVelocityTolerance * kConfirmation;
    }
    const bool consistent = aligned_now && travel_ok;
    clear_time_ = consistent ? clear_time_ + dt : 0.;
    const char * reason = frozen ? "运动期间原始定位冻结" :
      conflict ? "外部定位与飞控位置不一致" :
      no_progress ? "沿程位置持续没有进展" :
      !travel_ok ? "飞控位移与外部速度积分不一致" :
      !velocity_ok ? "外部定位与飞控速度不一致" : "等待定位数据恢复并稳定";
    report(consistent ? MotionGuardState::kRecovering : MotionGuardState::kBraking, reason);
    // Path speed control already brakes on a stall in all modes. A fresh external source
    // permits a stable exit even at rest. FCU-only operation requires measured progress.
    const bool verified = consistent && (clear_time_ - input.evidence_age >= kConfirmation ||
      (!need_raw_ && !need_aux_ && !need_velocity_));
    action.brake = (path_ || enforce) && !verified;
    if (!verified) {return action;}
    stopped_ = need_aux_ = need_raw_ = need_velocity_ = wait_for_progress_ = false;
    clear_time_ = 0.;
    start_window(axis_.dot(input.measured.position.head<2>()));
    action.restart = enforce && !path_;
    if (path_) {retarget({goal_.x(), goal_.y(), 0.});}
    report(MotionGuardState::kNormal, "");
    return action;
  }

  if (settling_) {
    // A second freeze must still pass through the normal fault checks above.
    action.limit_speed = repeated || conflict || (!velocity_ok && !verified_reverse) ||
      !input.local_progressing;
    action.restart = !action.limit_speed && velocity >= -kCaptureSpeed;
    action.hold_clock = !action.restart;
    report(action.limit_speed ? MotionGuardState::kSuspect : MotionGuardState::kNormal,
      action.limit_speed ? "消除反向余速时定位未稳定" : "");
    return action;
  }

  // Leave room for the next sample before advancing the timed reference.
  holding_clock_ = !step_ && !path_ &&
    (holding_clock_ ? lead > kReleaseRatio * kLead : lead + cruise_ * input.dt > kLead);
  const bool overspeed = speed_time_ >= kDebounce;
  const bool suspect = conflict_time_ >= kDebounce || overspeed || holding_clock_ || preview;
  report(suspect ? MotionGuardState::kSuspect : MotionGuardState::kNormal,
    holding_clock_ ? "沿程参考超前" : overspeed ? "沿程速度超过巡航余量" :
    preview ? "运动期间原始坐标暂未变化" : suspect ? "外部定位与飞控位置偏差" : "");
  action.hold_clock = enforce && (holding_clock_ || (preview && !path_ && !step_));
  action.limit_speed = enforce && (overspeed || preview);
  return action;
}

/** Use a live external speed only to ease a brake near rest or damp confirmed residual motion.
 * The extra impulse is finite even if the external velocity later becomes stuck.
 */
void MotionGuard::damp_residual_motion(const GuidanceInput & input, ControlReference & control)
{
  auto & along = control.along_track;
  const bool live = input.stationary_seconds && *input.stationary_seconds < kDebounce &&
    input.external_velocity && input.position_error && input.evidence_age < kDebounce;
  live_time_ = live ? live_time_ + observation_time(input.dt) : 0.;
  if (live_time_ < kConfirmation || input.dt <= 0. || !along.braking) {return;}
  const double speed = std::max(0., along.tangent.dot(*input.external_velocity) - kCaptureSpeed);
  const double original = std::max(0., -*along.braking);
  // Ease the original stop in proportion to remaining speed. No additional impulse
  // until the nominal profile is near rest and raw displacement confirms motion.
  double brake = std::min(original, deceleration_ * speed / cruise_);
  if (input.velocity_consistent && control.velocity.head<2>().norm() < kCaptureSpeed) {
    const double demand = std::min(speed / kDampingTime, deceleration_);
    brake = std::min(demand, original + damping_budget_ / input.dt);
    const double extra = std::max(0., brake - original);
    damping_budget_ = std::max(0., damping_budget_ - extra * input.dt);
  }
  along.braking = -brake;
  control.acceleration.head<2>() = -brake * along.tangent;
}

GeneratedReference MotionGuard::constrain(const GuidanceInput & input,
  const GeneratedReference & nominal, const Decision & decision)
{
  auto result = nominal;
  auto & control = result.control;
  if (decision.restart) {
    // The newly rebased leg can point the other way after crossing the endpoint.
    settling_ = axis_.dot(input.measured.velocity.head<2>()) < -kCaptureSpeed;
  }
  if (!path_ && (decision.brake || settling_)) {
    control.position.head<2>() += axis_ * axis_.dot((input.measured.position - control.position).head<2>());
    result.yaw_rate = 0.;
    result.phase = ReferencePhase::kDecelerating;
    result.finished = false;
    if (settling_) {
      // A clean position does not imply zero velocity. Cancel retreat with bounded
      // velocity feedback before restarting the profile at the measured station.
      control.velocity.setZero();
      control.acceleration.setZero();
      control.along_track = {axis_, decision.limit_speed ? 0. : acceleration_};
      return result;
    }
    // Use finite open-loop braking only until the commanded speed reaches zero. A corrupt
    // velocity feedback or observer must not accelerate the vehicle in either direction.
    const double change = std::clamp(-brake_speed_, -deceleration_ * input.dt, deceleration_ * input.dt);
    brake_speed_ += change;
    const double braking = input.dt > 0. ? change / input.dt : 0.;
    control.velocity << axis_ * brake_speed_, 0.;
    control.acceleration << axis_ * braking, 0.;
    control.along_track = {brake_sign_ * axis_, 0., brake_sign_ * braking};
  }
  if (decision.brake) {
    // On a slope, an extrapolating XY station must not drive the height reference.
    control.position.z() = brake_height_;
    control.velocity.z() = control.acceleration.z() = 0.;
    if (mode_ == MotionGuardMode::kEnforce) {damp_residual_motion(input, control);}
  } else if (decision.hold_clock || decision.limit_speed) {
    const double velocity = axis_.dot(input.measured.velocity.head<2>());
    // A frozen estimate can move backwards even as the aircraft accelerates forwards.
    const bool frozen = input.stationary_seconds && *input.stationary_seconds >= kDebounce;
    const bool reverse = frozen ? axis_.dot(control.velocity.head<2>()) < 0. : velocity < 0.;
    const Eigen::Vector2d forward = decision.limit_speed && reverse ? -axis_ : axis_;
    if (decision.hold_clock) {
      const double lead = axis_.dot((control.position - input.measured.position).head<2>());
      control.position.head<2>() -= axis_ * std::max(0., lead - kLead);
      control.acceleration.setZero();
      control.velocity.z() = 0.;
      result.yaw_rate = 0.;
      result.finished = false;
    }
    // Retain bounded forward authority into a headwind. For a path travelling against
    // its command, a reverse speed cap must not remove its normal forward limit.
    auto & along = control.along_track;
    if (!along.active()) {
      along = {forward, decision.limit_speed ? 0. : acceleration_, {}, path_};
    } else if (forward.dot(along.tangent) > 0.) {
      // The path follower's instantaneous tangent can be rotating during a map join.
      along.forward_limit = 0.;
    }
  } else if (step_ && mode_ == MotionGuardMode::kEnforce && !axis_.isZero(0.)) {
    // A position step has no speed ramp. Waiting for overspeed would alternate
    // full PD thrust and coasting every time the speed drops below the threshold.
    const double velocity = axis_.dot(input.measured.velocity.head<2>());
    const double scale = std::clamp((cruise_ - velocity) / kSpeedMargin, 0., 1.);
    control.along_track = {axis_, acceleration_ * scale, {}, false};
  }
  return result;
}
}  // namespace onboard_control
