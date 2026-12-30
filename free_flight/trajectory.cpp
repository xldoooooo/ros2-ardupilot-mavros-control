// Straight ramps and symmetric local turns use the same integrated velocity polynomial.
// Zero acceleration at every join keeps the complete reference C2 continuous.
#include "trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace free_flight
{
State Phase::sample(double elapsed) const
{
  const double u = std::clamp(elapsed / duration, 0., 1.);
  const Point delta = final - initial;
  const double blend = u * u * (3 - 2 * u);
  return {
    origin + duration * (u * initial + u * u * u * (1 - .5 * u) * delta),
    initial + blend * delta,
    (6 * u * (1 - u) / duration) * delta};
}

State Trajectory::sample(double time) const
{
  if (phases.empty() || !std::isfinite(time)) {
    throw std::invalid_argument("Invalid trajectory or sample time");
  }
  auto it = std::upper_bound(phases.begin(), phases.end(), time,
    [](double t, const Phase & p) {return t < p.start;});
  if (it != phases.begin()) {--it;}
  return it->sample(time - it->start);
}

namespace
{
// Peak derivative of smoothstep on the unit interval.
constexpr double kSlope = 1.5;
constexpr double kEpsilon = 1e-10;  // Ignore numerical collinearity and zero-length phases.

struct Bend
{
  size_t index;
  double trim = 0;   // Distance cut from each adjacent chord.
  double speed = 0;  // Equal entry and exit speed.
};

/** Match the midpoint curvature, reserving half each adjacent edge for its other end. */
Bend corner(const std::vector<Point> & path, size_t i, const Limits & limits, double & radius)
{
  const Point before = path[i] - path[i - 1];
  const Point after = path[i + 1] - path[i];
  const Point a = before.normalized(), b = after.normalized();
  const double sine = .5 * (a - b).norm();  // sin(turn angle / 2)
  const double cosine = .5 * (a + b).norm();
  if (sine < kEpsilon) {return {i, 0, limits.speed};}
  if (cosine < kEpsilon || limits.radius == 0) {return {i};}

  // At mid-turn |v| = speed*cosine, |a| = 1.5*speed²*sine/trim.
  const double factor = kSlope * sine / (cosine * cosine);
  const double trim = std::min(limits.radius * factor, .5 * std::min(before.norm(), after.norm()));
  radius = trim / factor;
  const double cap = std::sqrt(std::min(limits.acceleration, limits.deceleration) * trim / (kSlope * sine));
  return {i, trim, std::min(limits.speed, cap)};
}

/** Add a constant-velocity or smooth velocity transition starting at a known position. */
void append(Trajectory & out, double dt, const Point & origin, const Point & from, const Point & to)
{
  // Rounding at a reachable peak can leave a fictitious ramp of a few ulps.
  // Its vanishing duration would produce a spurious jerk spike.
  if (dt <= 32 * std::numeric_limits<double>::epsilon() * std::max(1., out.duration)) {return;}
  out.phases.push_back({out.duration, dt, origin, from, to});
  out.duration += dt;
}

/** Solve for a reachable peak speed, inserting cruise only if there is space. */
void straight(Trajectory & out, const Point & start, const Point & axis, double length,
  double v0, double v1, const Limits & limits)
{
  if (length <= 0) {return;}
  // Each ramp travels (v0+v1)*dt/2, with dt = kSlope*|v1-v0|/limit.
  const double up = kSlope / limits.acceleration, down = kSlope / limits.deceleration;
  const double peak = std::min(limits.speed,
    std::sqrt((2 * length + up * v0 * v0 + down * v1 * v1) / (up + down)));
  const double rise = std::max(0., up * (peak - v0));
  const double fall = std::max(0., down * (peak - v1));
  const double first = .5 * (v0 + peak) * rise;
  const double last = .5 * (peak + v1) * fall;
  append(out, rise, start, axis * v0, axis * peak);
  append(out, (length - first - last) / peak, start + first * axis, axis * peak, axis * peak);
  append(out, fall, start + (length - last) * axis, axis * peak, axis * v1);
}
}  // namespace

Trajectory plan(const std::vector<Point> & path, const Limits & limits)
{
  if (path.size() < 2 || !(limits.speed > 0 && limits.acceleration > 0 &&
    limits.deceleration > 0 && limits.radius >= 0) ||
    !std::isfinite(limits.speed + limits.acceleration + limits.deceleration + limits.radius))
  {
    throw std::invalid_argument("Expected a path, positive motion limits and nonnegative radius");
  }
  for (size_t i = 0; i < path.size(); ++i) {
    if (!path[i].allFinite() || (i && (path[i] - path[i - 1]).norm() < kEpsilon)) {
      throw std::invalid_argument("Non-finite or repeated adjacent point");
    }
  }

  Trajectory out;
  out.times.resize(path.size());
  out.radii.resize(path.size());
  std::vector<Bend> bends{{0}};
  for (size_t i = 1; i + 1 < path.size(); ++i) {
    auto bend = corner(path, i, limits, out.radii[i]);
    // Collinear marks must not split a ramp or change the speed profile.
    if (bend.trim > 0 || bend.speed == 0) {bends.push_back(bend);}
  }
  bends.push_back({path.size() - 1});
  std::vector<double> lengths;
  for (size_t i = 1; i < bends.size(); ++i) {
    auto & a = bends[i - 1];
    auto & b = bends[i];
    const double length = std::max(0., (path[b.index] - path[a.index]).norm() - a.trim - b.trim);
    lengths.push_back(length);
    b.speed = std::min(b.speed, std::sqrt(a.speed * a.speed + 2 * limits.acceleration * length / kSlope));
  }
  // Propagate downstream braking requirements back through short legs.
  for (size_t i = bends.size() - 1; i > 0; --i) {
    auto & a = bends[i - 1];
    const double v = bends[i].speed;
    a.speed = std::min(a.speed, std::sqrt(v * v + 2 * limits.deceleration * lengths[i - 1] / kSlope));
  }
  for (size_t i = 1; i < bends.size(); ++i) {
    const auto & a = bends[i - 1];
    const auto & b = bends[i];
    const Point axis = (path[b.index] - path[a.index]).normalized();
    const double begin = out.duration;
    straight(out, path[a.index] + a.trim * axis, axis, lengths[i - 1], a.speed, b.speed, limits);
    // Projection is monotone on this straight, even when it starts or ends at rest.
    for (size_t k = a.index + 1; k < b.index; ++k) {
      double lo = begin, hi = out.duration;
      for (int j = 0; j < 50; ++j) {
        const double mid = .5 * (lo + hi);
        if ((out.sample(mid).position - path[k]).dot(axis) < 0) {lo = mid;} else {hi = mid;}
      }
      out.times[k] = .5 * (lo + hi);
    }
    out.times[b.index] = out.duration;
    if (b.trim > 0) {
      const Point next = (path[b.index + 1] - path[b.index]).normalized();
      const double dt = 2 * b.trim / b.speed;
      out.times[b.index] += .5 * dt;
      append(out, dt, path[b.index] - b.trim * axis, axis * b.speed, next * b.speed);
    }
  }
  return out;
}
}  // namespace free_flight
