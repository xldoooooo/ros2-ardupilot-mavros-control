/** @file line_reference.cpp
 * @brief Shape a mapped waypoint reference and the remaining local tape error.
 */
#include "onboard_control/line_reference.hpp"

#include <algorithm>
#include <cmath>

namespace onboard_control::line
{
namespace
{
// A short visible strip cannot constrain the direction at the far end of a route.
constexpr double kMinimumSpan = 0.45;
constexpr double kMinimumLeg = .02;  // Minimum horizontal length for a direction, in metres.
constexpr double kMinimumPositionQuality = 0.5;
constexpr double kMaxCaptureDistance = .55;  // Plausible motion between exposure and receipt in metres.
constexpr double kMaxAngle = 25. * 3.141592653589793 / 180.;
// Leave margin for the axis servo to brake. These limits apply to the addition, not the generator.
constexpr double kMaxShift = 0.22;  // Unconfirmed correction around the last verified station.
constexpr double kMaxTotal = 1.30;  // Validated envelope of the commanded lateral displacement in metres.
constexpr double kMaxSpeed = 0.13;  // Target, below the 0.15 m/s envelope even during slew.
constexpr double kProfileAcceleration = 0.12;  // Leave headroom during longitudinal acceleration.
constexpr double kStepAcceleration = 0.18;  // A static step goal has no feedforward acceleration.
constexpr double kShortAcceleration = 0.025;  // Gentle entry while direction is unobservable.
constexpr double kTaperLength = 0.85;  // Fade out before arrival and back in on a collinear return.
constexpr double kMaxJerk = 0.8;

double smoothstep(double x)
{
  x = std::clamp(x, 0., 1.);
  return x * x * (3. - 2. * x);
}

Vec2 left(const Vec2 & direction) {return {-direction.y(), direction.x()};}

bool plausible(const Geometry & g, const Input & in, const Vec2 & axis)
{
  if (!g.point.allFinite() || !g.direction.allFinite() || !g.observed_at.allFinite() ||
    !(std::abs(g.direction.norm() - 1.) < 1.e-3) ||
    !(g.tape_width_m > 0. && std::isfinite(g.tape_width_m)) ||
    !(g.position_quality >= kMinimumPositionQuality && g.position_quality <= 1.) ||
    !(g.direction_quality >= 0. && g.direction_quality <= 1.) ||
    !(g.span >= 0. && std::isfinite(g.span)) || !(g.sigma_rad >= 0. && g.sigma_rad <= 1.57) ||
    !(std::abs(in.basis.direction(g.direction).dot(axis)) >= std::cos(kMaxAngle)))
  {
    return false;
  }
  if (g.anchor) {
    const auto & a = *g.anchor;
    if (!a.point.allFinite() || !a.direction.allFinite() ||
      !(std::abs(a.direction.norm() - 1.) < 1.e-3) ||
      !(std::abs((g.point - a.point).dot(left(a.direction))) <= .45))
    {
      return false;
    }
  }
  // Reject impossible camera locations or an unrelated, remote parallel stripe.
  return (g.observed_at - in.raw.head<2>()).norm() <= kMaxCaptureDistance &&
         std::abs((g.point - g.observed_at).dot(left(g.direction))) < 0.60;
}
}  // namespace

void Reference::invalidate()
{
  lost_frame_ = lost_frame_ || frame_.active();
  frame_.reset(start_);
  history_.reset();
  travel_ = 0.;
  frame_ns_ = 0;
  known_ = false;
  ++generation_;
}

/** Fence pending images and conflict votes without discarding a confirmed raw line. */
void Reference::begin_interval(std::int64_t now_ns)
{
  ++generation_;
  first_ns_ = now_ns;
  frame_ns_ = 0;
  frame_.challenge(0, {});
  reason_ = "等待新帧";
}

/** A bridge revision alone never breaks raw continuity. Unknown or reset odometry does. */
void Reference::observe_raw(const RawObservation & in)
{
  // A host rewind can reuse an old exposure stamp while the sensor clock still advances.
  if (in.now_ns < last_tick_ns_ || (in.raw_arrival_ns > 0 && in.raw_arrival_ns < last_receipt_ns_)) {
    begin_interval(in.now_ns);
  }
  last_tick_ns_ = in.now_ns;
  if (in.raw_arrival_ns > 0) {last_receipt_ns_ = in.raw_arrival_ns;}
  if (in.raw_ns != raw_ns_) {last_progress_ns_ = in.now_ns;}
  const bool valid = in.raw_valid && in.raw_ns > 0 && in.raw.allFinite() &&
    in.now_ns - last_progress_ns_ <= 500'000'000 &&
    in.attitude.coeffs().allFinite() && std::abs(in.attitude.norm() - 1.) < 1.e-3 &&
    !in.basis.session.empty();
  if (!valid) {
    if (valid_raw_) {invalidate();}
    valid_raw_ = false;
    return;
  }
  const double seconds = (in.raw_ns - raw_ns_) * 1.e-9;
  // Allow normal translation, yaw and timestamp quantization; reject a discontinuous raw origin.
  if (valid_raw_ && (session_ != in.basis.session || seconds < 0. || seconds > .50 ||
    in.repeated_jump || in.jumped_from(last_raw_, last_attitude_, seconds)))
  {
    invalidate();
  }
  session_ = in.basis.session;
  valid_raw_ = true;
  if (history_) {
    // Count path length separately from extrapolation distance. Ignore hover jitter.
    const double step = (in.raw.head<2>() - travel_from_).norm();
    if (step >= .01) {travel_ += step; travel_from_ = in.raw.head<2>();}
  }
  raw_ns_ = in.raw_ns;
  last_raw_ = in.raw;
  last_attitude_ = in.attitude;
}

/** Preserve raw evidence across collinear joins, but never a signed command or a pending frame. */
void Reference::prepare(Input & in)
{
  observe_raw(in);
  const Vec2 delta = in.goal - in.start;
  const double length = delta.norm();
  const Vec2 axis = std::isfinite(length) && length > kMinimumLeg ? Vec2(delta / length) : Vec2::Zero();
  const bool changed = task_ != in.task || segment_ != in.segment;
  // A new origin or direction invalidates old station coordinates even on the same leg.
  const bool turned = !axis_.isApprox(axis);
  const bool retargeted = !changed && (start_ != in.start || turned);
  if (changed) {
    if (task_ != in.task || in.segment != segment_ + 1 ||
      std::abs(axis_.dot(axis)) < .99939 || std::abs(left(axis_).dot(in.start - start_)) > .025)
    {
      invalidate();
      frame_.reset(in.start);
      lost_frame_ = false;
    }
    reversing_ = history_.has_value() && axis_.dot(axis) < 0.;
    task_ = in.task;
    segment_ = in.segment;
    along_ = lateral_ = {};
    ending_ = false;
  } else if (turned) {
    // Keep the physical correction continuous across accepted same-leg turns.
    // A zero axis has no signed components and cannot carry them through a degenerate leg.
    const auto reproject = [&](double & along, double & lateral) {
        const Vec2 world = axis_ * along + left(axis_) * lateral;
        along = axis.dot(world);
        lateral = left(axis).dot(world);
      };
    reproject(along_.position, lateral_.position);
    reproject(along_.speed, lateral_.speed);
    reproject(along_.acceleration, lateral_.acceleration);
  }
  start_ = in.start;
  axis_ = axis;
  const bool known = valid_raw_ && in.basis.known && in.basis.origin.allFinite() &&
    (!in.basis.corrected || (std::isfinite(in.basis.yaw) && in.basis.translation.allFinite())) &&
    in.start.allFinite() && in.goal.allFinite() && axis_.squaredNorm() > .99 && std::isfinite(in.ground_z);
  if (changed || retargeted || known != known_ || revision_ != in.basis.revision) {
    begin_interval(in.now_ns);
  }
  known_ = known;
  revision_ = in.basis.revision;
  in.generation = generation_;
  in.basis.known = known;
  if (changed && known) {
    const auto mapping = frame_.project(in, start_, axis_);
    along_.position = mapping.origin.x();
    lateral_.position = mapping.origin.y();
  }
}

Vec2 Reference::generator_start(Input input, const Vec2 & physical)
{
  prepare(input);
  return physical - offset();
}

Vec2 Reference::offset() const
{
  return axis_ * along_.position + left(axis_) * lateral_.position;
}

/** Limit p/v/a and slew acceleration, including reacquisition, reversals and fallback. */
void Reference::Servo::shape(
  double desired, double feedforward, double dt, double maximum, bool weak)
{
  dt = std::clamp(dt, 0., .03);
  // While accelerating toward the target, reserve the displacement needed to
  // slew a to zero at maximum jerk. Otherwise a fading strip can pull us past the route.
  double error = desired - position;
  if (error * acceleration > 0.) {
    const double t = std::abs(acceleration) / kMaxJerk;
    error -= t * (speed - feedforward + acceleration * t / 3.);
  }
  const double limit = std::sqrt(1.45 * maximum * std::abs(error));
  // Brake relative to the moving intersection. On return the tape can be
  // approaching us at 9 cm/s while the lateral servo is still closing at 13.
  const double closing = std::clamp(2.4 * error, -limit, limit);
  const double target_speed = std::clamp(feedforward + closing, -kMaxSpeed, kMaxSpeed);
  double target_a = std::clamp(8. * (target_speed - speed), -maximum, maximum);
  // Keep full braking authority when a short observation replaces stronger evidence.
  if (weak && target_a * speed >= 0.) {
    target_a = std::clamp(target_a, -kShortAcceleration, kShortAcceleration);
  }
  // A short tick may not have enough jerk budget to snap to the final held value.
  const double slew = dt * kMaxJerk;
  const bool can_zero = std::abs(acceleration) <= slew;
  acceleration += std::clamp(target_a - acceleration, -slew, slew);
  speed += acceleration * dt;
  position += speed * dt;
  if (can_zero && feedforward == 0. && std::abs(position - desired) < .0003 && std::abs(speed) < .001 &&
    std::abs(acceleration) < .005)
  {
    position = desired;
    speed = acceleration = 0.;
  }
}

/** Evaluate an absolute residual. Never feed the last output back into the measurement. */
Adjustment Reference::apply(
  const Input & in, const std::optional<Observation> & sample,
  const Vec2 & vehicle, bool step, double tolerance, double dt, ControlReference & reference)
{
  Adjustment out;
  out.goal = in.goal;
  const Vec2 normal = left(axis_);
  const Vec2 nominal = reference.position.head<2>();
  const double station = axis_.dot(nominal - start_);
  out.station = step ? axis_.dot(vehicle - start_) : station;
  const double remaining = axis_.dot(in.goal - start_) - out.station;
  const double stop = std::max(.10, tolerance);
  // Freeze the final rigid fit for arrival. A first short sighting can still seed a return.
  ending_ = ending_ || remaining <= stop ||
    (!frame_.active() && lateral_.settled(0.) && remaining < stop + kTaperLength);
  if (known_ && sample) {
    const auto & obs = *sample;
    if (obs.task != task_ || obs.segment != segment_ || obs.generation != generation_ ||
      obs.session != session_ || obs.revision != revision_ || obs.stamp_ns < first_ns_ ||
      obs.stamp_ns <= frame_ns_ || obs.stamp_ns > in.now_ns ||
      in.now_ns - obs.stamp_ns > kFrameLifetimeNs)
    {
      reason_ = "过期、乱序或基准不匹配";
    } else {
      reason_ = obs.reason;
      // Explain an observed gap in the existing diagnostic. Never block straight fallback.
      if (!obs.geometry && !obs.unresolved && frame_ns_ && obs.stamp_ns - frame_ns_ > kContinuityNs) {
        reason_ += " · 采集间隔超过 " + std::to_string(kContinuityNs / 1'000'000) + " ms，无法连续确认";
      }
      frame_ns_ = obs.stamp_ns;
      if (obs.unresolved && !obs.unresolved_at) {
        // Older workers only carried a boolean. Keep their receipt time and position paired.
        frame_.challenge(in.now_ns, in.raw.head<2>());
      } else if (obs.unresolved && obs.unresolved_at->allFinite() &&
        (*obs.unresolved_at - in.raw.head<2>()).norm() <= kMaxCaptureDistance)
      {
        frame_.challenge(obs.stamp_ns, obs.unresolved_at);
      } else {
        frame_.challenge(0, {});
      }
      if (obs.geometry && obs.geometry->stamp_ns == obs.stamp_ns &&
        plausible(*obs.geometry, in, axis_))
      {
        history_ = *obs.geometry;
        frame_.observe(*history_, ending_);
        travel_from_ = in.raw.head<2>();
        travel_ = (travel_from_ - history_->observed_at).norm();
        out.accepted = true;
      } else if (obs.geometry) {
        reason_ = "几何或可信度无效";
      }
    }
  }
  out.reason = known_ ? reason_ : "等待连续 raw 与有效 extnav 基准";
  const auto mapping = frame_.project(in, start_, axis_);
  out.mapped = frame_.active();
  out.uncertainty = mapping.uncertainty;
  // A position step is already at the endpoint. Estimate its lateral correction at the
  // actual station until braking, then settle to the same mapped endpoint as a profile.
  const auto offset_at = [&](const Mapping & map, double generated, double measured) {
      const double current = (measured - map.origin.x()) / (1. + map.rate.x());
      return map.offset(step && !ending_ ? current : generated);
    };
  out.task_offset = offset_at(mapping, station, out.station);
  out.goal = mapping.endpoint(start_, in.goal, axis_);
  out.observed_goal = out.goal;
  if (in.observed) {
    out.observed_goal = in.observed->goal;
    // Keep the original live mapping and guard checks without driving the servo with TF noise.
    if (frame_.active()) {
      const auto & live = *in.observed;  // Reuse the same observation without copying the session string.
      const Vec2 delta = live.goal - live.start;
      if (!delta.allFinite() || delta.norm() <= kMinimumLeg) {
        out.guard = true;
        out.reason = "巡线任务坐标基准失效";
        return out;
      }
      const Vec2 direction = delta.normalized();
      const auto projection = frame_.project(in, live.start, direction);
      const auto offset = offset_at(projection, direction.dot(nominal - live.start),
        direction.dot(vehicle - live.start));
      if (!projection.fault.empty() || std::abs(offset.y()) > kMaxTotal) {
        out.guard = true;
        out.reason = projection.fault.empty() ? "巡线参考超出验证范围" : projection.fault;
        return out;
      }
      out.observed_goal = projection.endpoint(live.start, live.goal, direction);
    }
  }
  if (lost_frame_ || !mapping.fault.empty() || std::abs(out.task_offset.y()) > kMaxTotal) {
    out.guard = true;
    out.reason = lost_frame_ ? "巡线任务原始定位不连续" :
      (mapping.fault.empty() ? "巡线参考超出验证范围" : mapping.fault);
    return out;
  }
  const double speed = step ? 0. : axis_.dot(reference.velocity.head<2>());
  const Vec2 feedforward = mapping.rate * speed;
  double desired = out.task_offset.y();
  bool weak = false;
  if (known_ && history_) {
    const auto & g = *history_;
    const Vec2 anchor = in.basis.point(g.point);
    Vec2 tangent = in.basis.direction(g.direction);
    if (tangent.dot(axis_) < 0.) {tangent = -tangent;}
    out.heading = std::atan2(normal.dot(tangent), axis_.dot(tangent));
    out.age_s = (in.now_ns - g.stamp_ns) * 1.e-9;
    out.distance = (in.raw.head<2>() - g.observed_at).norm();
    out.travel = travel_;
    const bool heading_valid = g.span >= kMinimumSpan && g.direction_quality >= .5;
    // Project direction uncertainty into metres; time at a stationary calibration point adds none.
    const double uncertainty = out.distance * (heading_valid ? std::max(.006, g.sigma_rad) : .09);
    weak = !heading_valid && !out.mapped;
    if (out.age_s < 0. || std::abs(out.heading) > kMaxAngle || (!out.mapped && uncertainty >= .16)) {
      out.guard = out.mapped;
      invalidate();
      out.reason = "延长线超出可信范围";
    } else {
      const double base_slope = mapping.rate.y() / (1. + mapping.rate.x());
      const double slope = heading_valid ? std::tan(out.heading) : base_slope;
      const auto line_at = [&](const Vec2 & p) {
          const double dx = axis_.dot(p - anchor);
          // Only the departure from the fitted line consumes the short extension budget.
          return normal.dot(anchor - start_) + base_slope * dx +
                 std::clamp((slope - base_slope) * dx, -.16, .16);
        };
      out.residual = line_at(step ? vehicle : Vec2(nominal + axis_ * out.task_offset.x()));
      out.cross_track = line_at(vehicle) - normal.dot(vehicle - start_);
      const double residual = out.residual - out.task_offset.y();
      // Internal stops never become line endpoints. Retain the frozen long fit and
      // slew only the remaining tape error, independent of the search direction.
      const double taper = in.searching ? 1. :
        (ending_ || in.waiting_camera ? 0. : smoothstep((remaining - stop) / kTaperLength));
      const double weight = 1. - smoothstep((uncertainty - .07) / .09);
      // Keep the measured residual intact. When the axis lies inside the tape
      // there is no need to follow local bends. Engage over two tape widths.
      const double gain = smoothstep((std::abs(residual) - .5 * g.tape_width_m) / (2. * g.tape_width_m));
      // A rebased hover can start well off axis. Let the generator make the initial
      // approach without stacking a lateral acceleration on its return. Blend in
      // over one to three cross-track distances of progress, even in a camera gap.
      const double approach = std::abs(normal.dot(nominal - start_)) - g.tape_width_m;
      double entry = step || approach <= 0. ? 1. :
        smoothstep((out.station - approach) / (2. * approach));
      // A reversal can inherit a large residual at zero speed. Mirror the arrival
      // taper so it does not command full lateral acceleration as the axis reverses.
      if (reversing_ && !step) {
        entry = std::min(entry, smoothstep(out.station / kTaperLength));
      }
      desired += entry * taper * weight * gain * std::clamp(residual, -kMaxShift, kMaxShift);
      out.usable = true;
    }
  }
  const double maximum = step || !valid_raw_ || !history_ ? kStepAcceleration : kProfileAcceleration;
  lateral_.shape(std::clamp(desired, -kMaxTotal, kMaxTotal), feedforward.y(), dt, maximum, weak);
  along_.shape(out.task_offset.x(), feedforward.x(), dt, kShortAcceleration, false);
  out.position = lateral_.position;
  out.longitudinal = along_.position;
  out.velocity = lateral_.speed;
  out.acceleration = lateral_.acceleration;
  out.neutral = lateral_.settled(0.) && along_.settled(0.);
  out.settled = (!step || !out.mapped || ending_) &&
    lateral_.settled(in.searching ? desired : out.task_offset.y()) &&
    along_.settled(out.task_offset.x());
  if (!out.neutral) {
    reference.position.head<2>() += normal * lateral_.position + axis_ * along_.position;
    reference.velocity.head<2>() += normal * lateral_.speed + axis_ * along_.speed;
    reference.acceleration.head<2>() += normal * lateral_.acceleration + axis_ * along_.acceleration;
  }
  return out;
}
}  // namespace onboard_control::line
