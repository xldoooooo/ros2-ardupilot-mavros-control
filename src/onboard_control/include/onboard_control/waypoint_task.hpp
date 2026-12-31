/** @file waypoint_task.hpp
 * @brief Own the uploaded route, projected points, progress, retries and armed configuration.
 * The point type carries inspection and calibration metadata without a dependency on ROS.
 */
#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include "onboard_control/navigation_frame.hpp"
#include "onboard_control/waypoint_arrival_tracker.hpp"

namespace onboard_control
{

/** Successful completion retains progress until a later control handover. */
enum class TaskExit {kCancelled, kFailed, kExternalMode, kDisarmed};

template<typename Point>
class WaypointTask
{
public:
  using Route = std::vector<Point>;
  using Time = WaypointArrivalTracker::TimePoint;
  struct Configuration
  {
    std::uint8_t strategy;
    ReferenceGeneratorType generator;
    TrackingControllerType tracking;
    MotionGuardMode motion_guard{MotionGuardMode::kMonitor};
  };
  struct Retry
  {
    double interval;
    int limit;
  };
  struct Start
  {
    WaypointStartState state;
    int failures;
    bool new_failure;
  };
  struct Tolerances
  {
    double distance, speed, hold_seconds;
  };
  struct Arrival
  {
    WaypointArrivalState state;
    double distance;
    bool new_failure;
    bool capture, calibrate;
  };

  WaypointTask(Retry start = {1., 10}, Retry arrival = {1., 10})
  : start_(start.interval, start.limit), arrival_(arrival.interval, arrival.limit) {}

  /** Arming preserves the first valid combination across commands and temporary holds. */
  bool change_locked(bool armed, const Configuration & requested) const
  {
    return armed && locked_ && (locked_->strategy != requested.strategy ||
      locked_->generator != requested.generator || locked_->tracking != requested.tracking ||
      locked_->motion_guard != requested.motion_guard);
  }

  // Starting takeoff may cancel an old unarmed task. Commit the lock only after that boundary.
  void prepare_takeoff(std::uint8_t strategy) {strategy_ = strategy;}
  void lock_takeoff(const Configuration & requested) {locked_ = requested;}
  void release_if_disarmed(bool armed) {if (!armed) {locked_.reset();}}
  const std::optional<Configuration> & locked() const {return locked_;}
  std::uint8_t strategy() const {return strategy_;}

  /** Commit only after all admission checks, before the node starts its command clock. */
  void accept(const Configuration & requested, const Route & uploaded, bool local_coordinates)
  {
    strategy_ = requested.strategy;
    locked_ = requested;
    uploaded_ = uploaded;
    local_coordinates_ = local_coordinates;
  }

  /** A new local execution starts at the first point with no inherited attempts. */
  void start(const Route & local)
  {
    points_ = local;
    index_ = 0;
    reset_attempts();
  }

  /** Preserve the original metadata and bypass the transform for an explicitly local return. */
  static Point to_local(const Point & waypoint, const NavigationTransform * transform)
  {
    auto local = waypoint;
    if (!transform) {return local;}
    const auto & p = waypoint.position;
    const auto position = transform->point({p.x, p.y, p.z});
    local.position.x = position.x();
    local.position.y = position.y();
    local.position.z = position.z();
    local.yaw = transform->yaw(waypoint.yaw);
    return local;
  }

  /** Reproject from the upload. Keep the updated prefix when a current or future point is invalid. */
  bool reproject(const NavigationTransform & transform)
  {
    if (!has_map_source()) {return true;}
    for (std::size_t i = 0; i < uploaded_.size(); ++i) {
      const auto local = to_local(uploaded_[i], &transform);
      const auto & p = local.position;
      if (i >= index_ && (p.z < 0.1 || p.z > 50.0 ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)))
      {
        return false;
      }
      points_[i] = local;
    }
    return true;
  }

  bool has_map_source() const
  {
    return !local_coordinates_ && !uploaded_.empty() && uploaded_.size() == points_.size();
  }
  void discard_source() {uploaded_.clear();}
  const Point * previous() const {return index_ && index_ <= points_.size() ? &points_[index_ - 1] : nullptr;}
  const Point * current() const {return index_ < points_.size() ? &points_[index_] : nullptr;}
  const Point * next() const {return index_ + 1 < points_.size() ? &points_[index_ + 1] : nullptr;}
  std::size_t index() const {return index_;}
  std::uint32_t number() const {return static_cast<std::uint32_t>(index_ + 1);}
  std::uint32_t count() const {return static_cast<std::uint32_t>(points_.size());}
  std::uint32_t displayed_number() const {return std::min(number(), count());}

  bool start_pending() const {return start_pending_;}
  void await_start() {start_pending_ = true;}
  void activate() {start_pending_ = false; start_.reset();}

  /** Report only a newly counted attempt to the command publisher. */
  Start check_start(Time now, bool valid_velocity, double speed, double tolerance)
  {
    const bool satisfied = valid_velocity && std::isfinite(speed) && speed <= tolerance;
    const int previous = start_.failure_count();
    const auto state = start_.update(now, satisfied);
    return {state, start_.failure_count(), start_.failure_count() > previous};
  }

  /** Arrival may require both a capture and a calibration. Neither action commits progress here. */
  Arrival check_arrival(
    Time now, const Eigen::Vector3d & position, const Eigen::Vector3d & velocity,
    bool reference_finished, const Eigen::Vector2d * line_goal, Tolerances limits,
    const Eigen::Vector3d * accepted_goal = nullptr)
  {
    assert(current());
    const auto & waypoint = *current();
    Eigen::Vector3d goal(waypoint.position.x, waypoint.position.y, waypoint.position.z);
    if (line_goal) {goal.head<2>() = *line_goal;}
    double distance = (position - goal).norm();
    // Map lines must meet the original tolerance at both the live and the commanded point.
    if (accepted_goal) {distance = std::max(distance, (position - *accepted_goal).norm());}
    const bool candidate = reference_finished && distance < limits.distance;
    const bool satisfied = candidate && velocity.norm() <= limits.speed;
    const int previous = arrival_.failure_count();
    const auto state = arrival_.update(now, candidate, satisfied, limits.hold_seconds);
    const bool reached = state == WaypointArrivalState::kReached;
    return {state, distance, arrival_.failure_count() > previous,
      reached && waypoint.is_inspection, reached && waypoint.is_calibration};
  }

  int arrival_failures() const {return arrival_.failure_count();}
  void restart_arrival() {arrival_.reset();}
  void clear_failures() {start_.reset(); arrival_.reset();}
  void reset_attempts() {start_pending_ = false; clear_failures();}

  // The final reset of planner state observes the exhausted route before the last hold is restored.
  bool advance()
  {
    assert(current());
    return ++index_ < points_.size();
  }
  void retain_final_point()
  {
    assert(!points_.empty() && index_ == points_.size());
    index_ = points_.size() - 1;
  }

  /** Only cancellation resets the internal index. Status always reports zero for an empty route. */
  void interrupt(TaskExit exit)
  {
    points_.clear();
    if (exit == TaskExit::kCancelled) {index_ = 0;}
  }

private:
  std::optional<Configuration> locked_;
  std::uint8_t strategy_{};
  Route uploaded_, points_;
  bool local_coordinates_{};
  std::size_t index_{};
  WaypointStartTracker start_;
  bool start_pending_{};
  WaypointArrivalTracker arrival_;
};
}  // namespace onboard_control
