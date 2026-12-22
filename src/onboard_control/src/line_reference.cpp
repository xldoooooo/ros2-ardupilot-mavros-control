/** @file line_reference.cpp
 * @brief Apply metric line evidence to the lateral axis only. Arrival uses the original goal.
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
constexpr double kMinimumPositionQuality = 0.5;
constexpr double kTapeWidth = 0.015;  // Measured width, also used by the estimator.
constexpr double kMaxAngle = 25. * 3.141592653589793 / 180.;
// Leave margin for the axis servo to brake. These limits apply to the addition, not the generator.
constexpr double kMaxShift = 0.22;  // Unconfirmed correction around the last verified station.
constexpr double kMaxTotal = 1.30;  // Hard target envelope for a 13 m leg at up to about 5.65 deg.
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
  return (g.observed_at - in.raw.head<2>()).norm() <= 0.55 &&
         std::abs((g.point - g.observed_at).dot(left(g.direction))) < 0.60;
}
}  // namespace

void Reference::invalidate()
{
  history_.reset();
  travel_ = 0.;
  frame_ns_ = 0;
  known_ = false;
  ++generation_;
}

/** A bridge revision alone never breaks raw continuity. Unknown or reset odometry does. */
void Reference::observe_raw(const Input & in)
{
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
    (in.raw - last_raw_).norm() > .12 + 3. * seconds ||
    in.attitude.angularDistance(last_attitude_) > .30 + 4. * seconds))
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
  const Vec2 axis = delta.norm() > .02 ? Vec2(delta.normalized()) : Vec2::Zero();
  const bool changed = task_ != in.task || segment_ != in.segment;
  if (changed) {
    if (task_ != in.task || in.segment != segment_ + 1 ||
      std::abs(axis_.dot(axis)) < .99939 || std::abs(left(axis_).dot(in.start - start_)) > .025)
    {
      invalidate();
    }
    reversing_ = history_.has_value() && axis_.dot(axis) < 0.;
    task_ = in.task;
    segment_ = in.segment;
    shift_ = speed_ = acceleration_ = cruise_ = 0.;
    ending_ = false;
  }
  start_ = in.start;
  axis_ = axis;
  const bool known = valid_raw_ && in.basis.known && in.basis.origin.allFinite() &&
    (!in.basis.corrected || (std::isfinite(in.basis.yaw) && in.basis.translation.allFinite())) &&
    in.start.allFinite() && in.goal.allFinite() && axis_.squaredNorm() > .99 && std::isfinite(in.ground_z);
  if (changed || known != known_ || revision_ != in.basis.revision) {
    ++generation_;
    first_ns_ = in.now_ns;
    frame_ns_ = 0;
    reason_ = "等待新帧";
  }
  known_ = known;
  revision_ = in.basis.revision;
  in.generation = generation_;
  in.basis.known = known;
}

/** Limit p/v/a and slew acceleration, including reacquisition, reversals and fallback. */
void Reference::shape(double desired, double feedforward, double dt, bool step)
{
  dt = std::clamp(dt, 0., .03);
  // While accelerating toward the target, reserve the displacement needed to
  // slew a to zero at maximum jerk. Otherwise a fading strip can pull us past the route.
  double error = desired - shift_;
  if (error * acceleration_ > 0.) {
    const double t = std::abs(acceleration_) / kMaxJerk;
    error -= t * (speed_ - feedforward + acceleration_ * t / 3.);
  }
  // If raw continuity was lost, unwind the now-invalid addition promptly within
  // the same hard envelope as a step target. Ordinary camera gaps keep history.
  const double maximum = step || !valid_raw_ || !history_ ? kStepAcceleration : kProfileAcceleration;
  const double limit = std::sqrt(1.45 * maximum * std::abs(error));
  // Brake relative to the moving intersection. On return the tape can be
  // approaching us at 9 cm/s while the lateral servo is still closing at 13.
  const double closing = std::clamp(2.4 * error, -limit, limit);
  const double target_speed = std::clamp(feedforward + closing, -kMaxSpeed, kMaxSpeed);
  double target_a = std::clamp(8. * (target_speed - speed_), -maximum, maximum);
  // Keep full braking authority when a short observation replaces stronger evidence.
  if (history_ && (history_->span < kMinimumSpan || history_->direction_quality < .5) &&
    target_a * speed_ >= 0.)
  {
    target_a = std::clamp(target_a, -kShortAcceleration, kShortAcceleration);
  }
  // A short tick may not have enough jerk budget to snap the final small value to zero.
  const double slew = dt * kMaxJerk;
  const bool can_zero = std::abs(acceleration_) <= slew;
  acceleration_ += std::clamp(target_a - acceleration_, -slew, slew);
  speed_ += acceleration_ * dt;
  shift_ += speed_ * dt;
  if (can_zero && desired == 0. && std::abs(shift_) < .0003 && std::abs(speed_) < .001 &&
    std::abs(acceleration_) < .005)
  {
    shift_ = speed_ = acceleration_ = 0.;
  }
}

/** Evaluate an absolute residual. Never feed the last output back into the measurement. */
Adjustment Reference::apply(
  const Input & in, const std::optional<Observation> & sample,
  const Vec2 & vehicle, bool step, double tolerance, double dt, ControlReference & reference)
{
  Adjustment out;
  if (known_ && sample) {
    const auto & obs = *sample;
    if (obs.task != task_ || obs.segment != segment_ || obs.generation != generation_ ||
      obs.session != session_ || obs.revision != revision_ || obs.stamp_ns < first_ns_ ||
      obs.stamp_ns <= frame_ns_ || obs.stamp_ns > in.now_ns ||
      in.now_ns - obs.stamp_ns > kFrameLifetimeNs)
    {
      reason_ = "过期、乱序或基准不匹配";
    } else {
      frame_ns_ = obs.stamp_ns;
      reason_ = obs.reason;
      if (obs.geometry && obs.geometry->stamp_ns == obs.stamp_ns &&
        plausible(*obs.geometry, in, axis_))
      {
        history_ = *obs.geometry;
        travel_from_ = in.raw.head<2>();
        travel_ = (travel_from_ - history_->observed_at).norm();
        out.accepted = true;
      } else if (obs.geometry) {
        reason_ = "几何或可信度无效";
      }
    }
  }
  out.reason = known_ ? reason_ : "等待连续 raw 与有效 extnav 基准";
  const Vec2 normal = left(axis_);
  cruise_ = std::max(cruise_, std::abs(reference.velocity.head<2>().dot(axis_)));
  double desired = 0., feedforward = 0.;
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
    if (out.age_s < 0. || std::abs(out.heading) > kMaxAngle || uncertainty >= .16) {
      invalidate();
      out.reason = "延长线超出可信范围";
    } else {
      const double slope = heading_valid ? std::tan(out.heading) : 0.;
      const auto line_at = [&](const Vec2 & p) {
          // Bound direction extrapolation separately from the absolute offset.
          return normal.dot(anchor - start_) +
                 std::clamp(slope * axis_.dot(p - anchor), -.16, .16);
        };
      const Vec2 nominal = reference.position.head<2>();
      out.station = axis_.dot((step ? vehicle : nominal) - start_);
      out.residual = line_at(step ? vehicle : nominal);
      out.cross_track = line_at(vehicle) - normal.dot(vehicle - start_);
      const double remaining = axis_.dot(in.goal - (step ? vehicle : nominal));
      // A step reference starts at the goal. In that case use the actual station for tapering.
      const double stop = std::max(.10, tolerance);
      // A first sighting inside the braking zone still seeds a collinear return.
      // Starting a fresh sideways manoeuvre here would immediately require reversing it.
      const bool neutral = shift_ == 0. && speed_ == 0. && acceleration_ == 0.;
      ending_ = ending_ || remaining <= stop || (vehicle - in.goal).norm() <= stop ||
        (neutral && remaining < stop + kTaperLength);
      const double taper = ending_ ? 0. : smoothstep((remaining - stop) / kTaperLength);
      const double weight = 1. - smoothstep((uncertainty - .07) / .09);
      // Keep the measured residual intact. When the axis lies inside the tape
      // there is no need to follow local bends. Engage over two tape widths.
      const double gain = smoothstep((std::abs(out.residual) - .5 * kTapeWidth) / (2. * kTapeWidth));
      // A rebased hover can start well off axis. Let the generator make the initial
      // approach without stacking a lateral acceleration on its return. Blend in
      // over one to three cross-track distances of progress, even in a camera gap.
      const double approach = std::abs(normal.dot(nominal - start_)) - kTapeWidth;
      double entry = step || approach <= 0. ? 1. :
        smoothstep((out.station - approach) / (2. * approach));
      // A reversal can inherit a large residual at zero speed. Mirror the arrival
      // taper so it does not command full lateral acceleration as the axis reverses.
      if (reversing_ && !step) {
        entry = std::min(entry, smoothstep(out.station / kTaperLength));
      }
      double limit = kMaxShift;
      if (g.anchor) {
        // Reproject on every revision and reversal. Only confirmed displacement on
        // this side of the original route may expand the temporary envelope.
        const double offset = normal.dot(in.basis.point(g.anchor->point) - start_);
        if (offset * out.residual > 0.) {
          // Reserve time to unwind the excess before the ordinary arrival taper.
          // Retain peak along-track speed through braking so the cap never reopens.
          const double seconds = std::max(0., remaining - stop - kTaperLength) /
            std::max(step ? 1. : kMaxSpeed, cruise_);
          limit = std::min(kMaxTotal, kMaxShift + std::min(std::abs(offset), kMaxSpeed * seconds));
          if (!step && std::abs(out.residual) < limit &&
            std::abs(slope * axis_.dot(nominal - anchor)) < .16)
          {
            // Keep the original small-offset servo. Outside its envelope blend
            // in the measured line velocity only while the target is moving.
            const double blend = smoothstep((std::abs(offset) - kMaxShift) / kMaxShift);
            feedforward = blend * entry * taper * weight * gain *
              std::clamp(slope * reference.velocity.head<2>().dot(axis_), -kMaxSpeed, kMaxSpeed);
          }
        }
      }
      desired = entry * taper * weight * gain * std::clamp(out.residual, -limit, limit);
      out.usable = true;
    }
  }
  shape(desired, feedforward, dt, step);
  out.position = shift_;
  out.velocity = speed_;
  out.acceleration = acceleration_;
  out.neutral = shift_ == 0. && speed_ == 0. && acceleration_ == 0.;
  if (!out.neutral) {
    reference.position.head<2>() += normal * shift_;
    reference.velocity.head<2>() += normal * speed_;
    reference.acceleration.head<2>() += normal * acceleration_;
  }
  return out;
}
}  // namespace onboard_control::line
