/** @file line_task_frame.hpp
 * @brief A disposable alignment of a straight waypoint chain. No change to vehicle localization.
 */
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <Eigen/Core>

namespace onboard_control::line
{
using Vec2 = Eigen::Vector2d;
struct Input;
struct Geometry;

/** Independently fitted straight run in raw coordinates, never a commanded offset. */
struct Anchor
{
  Vec2 point, direction;
};

/** Difference between the rigidly mapped axis and the nominal axis, in along/left metres. */
struct Mapping
{
  Vec2 origin{Vec2::Zero()}, rate{Vec2::Zero()};
  double uncertainty{};
  std::string fault;
  Vec2 offset(double station) const {return origin + rate * station;}

  /** Express one endpoint in the mapped horizontal frame, preserving its own station. */
  Vec2 endpoint(const Vec2 & start, const Vec2 & goal, const Vec2 & axis) const
  {
    const Vec2 shift = offset(axis.dot(goal - start));
    return goal + axis * shift.x() + Vec2(-axis.y(), axis.x()) * shift.y();
  }
};

class TaskFrame
{
public:
  void reset(const Vec2 & pivot);
  void observe(const Geometry & geometry, bool ending);
  void challenge(std::int64_t stamp_ns, const std::optional<Vec2> & position);
  Mapping project(const Input & input, const Vec2 & start, const Vec2 & axis) const;
  bool active() const {return anchor_.has_value();}

private:
  Vec2 pivot_{Vec2::Zero()};
  std::optional<Anchor> anchor_;
  std::optional<Vec2> conflict_start_;
  std::int64_t last_conflict_ns_{};
  double sigma_{}, conflict_travel_{};
};
}  // namespace onboard_control::line
