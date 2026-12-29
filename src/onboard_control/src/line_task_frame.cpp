/** @file line_task_frame.cpp
 * @brief Reproject independent raw evidence after fusion and on collinear reversals.
 */
#include "onboard_control/line_reference.hpp"

#include <algorithm>
#include <cmath>

namespace onboard_control::line
{
namespace
{
constexpr double kSigmaFloor = .006;  // Radians, same floor as the metric estimator.
constexpr double kMaxUncertainty = .16;  // Existing extension budget in metres.
constexpr double kConflictTravel = 1.2;  // One more learning span after a disputed 2.4 m run.
// At 1 m/s, 900 additions of .01 m through 9 m round by at most 900 * 2^-50 m.
constexpr double kDistanceRoundoff = 1.e-12;  // Preserve an inclusive comparison, as in _straight.
constexpr double kMaxSlope = .12;  // Same admissible direction as the straight-run fit.
}

void TaskFrame::reset(const Vec2 & pivot)
{
  pivot_ = pivot;
  anchor_.reset();
  conflict_start_.reset();
  conflict_travel_ = 0.;
}

/** A repeated anchor is carried history. A confirmed switch first revokes the old fit. */
void TaskFrame::observe(const Geometry & g, bool ending)
{
  if (!g.anchor) {
    anchor_.reset();
    return;
  }
  if (ending || (anchor_ && anchor_->point == g.anchor->point)) {return;}
  if (g.direction_quality < .5 || g.span < .45) {return;}
  anchor_ = g.anchor;
  sigma_ = std::max(kSigmaFloor, g.sigma_rad);
}

/** Accumulate displacement only between consecutive, fresh independent observations. */
void TaskFrame::challenge(std::int64_t stamp_ns, const std::optional<Vec2> & position)
{
  if (!anchor_ || !position) {
    conflict_start_.reset();
    conflict_travel_ = 0.;
    return;
  }
  if (!conflict_start_ || stamp_ns <= last_conflict_ns_ ||
    stamp_ns - last_conflict_ns_ > kContinuityNs)
  {
    conflict_start_ = position;
  }
  last_conflict_ns_ = stamp_ns;
  conflict_travel_ = (*position - *conflict_start_).norm();
}

/** Fix the unobservable translation along the chain at its original odometric pivot.
 * The same physical point then gets the same correction from either direction.
 */
Mapping TaskFrame::project(const Input & in, const Vec2 & start, const Vec2 & axis) const
{
  Mapping m;
  if (!anchor_) {return m;}
  if (!in.basis.known) {
    m.fault = "巡线任务坐标基准失效";
    return m;
  }
  const Vec2 normal(-axis.y(), axis.x());
  Vec2 direction = in.basis.direction(anchor_->direction).normalized();
  if (axis.dot(direction) < 0.) {direction = -direction;}
  const double c = axis.dot(direction), s = normal.dot(direction);
  if (c <= 0. || std::abs(s) > (kMaxSlope + 1.e-6) * c) {
    m.fault = "巡线方向与当前坐标基准冲突";
    return m;
  }
  const Vec2 p = in.basis.point(anchor_->point) - pivot_;
  const double intercept = normal.dot(p) - s / c * axis.dot(p);
  m.rate = {c - 1., s};
  m.origin = m.rate * axis.dot(start - pivot_);
  m.origin.y() += intercept - normal.dot(start - pivot_);
  // Only the last independent anchor bounds extrapolation. Local or predicted pixels
  // cannot renew its support, and waiting at a waypoint does not consume distance.
  m.uncertainty = sigma_ * (in.raw.head<2>() - anchor_->point).norm();
  if (m.uncertainty >= kMaxUncertainty) {
    m.fault = "巡线任务坐标外推不确定度超限";
  } else if (conflict_travel_ + kDistanceRoundoff >= kConflictTravel) {
    m.fault = "多段独立观测持续冲突，无法确认主线";
  }
  return m;
}
}  // namespace onboard_control::line
