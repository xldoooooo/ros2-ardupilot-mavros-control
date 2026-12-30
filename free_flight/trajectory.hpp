// Time-parameterized 3D path between two stationary endpoints.
// Independent of ROS, vehicle state, mission actions and rendering.
#pragma once

#include <Eigen/Core>
#include <vector>

namespace free_flight
{
using Point = Eigen::Vector3d;

struct Limits
{
  double speed;         // Norm of the spatial velocity, m/s.
  double acceleration;  // Maximum launch acceleration, m/s².
  double deceleration;  // Maximum braking acceleration, m/s².
  double radius;        // Requested minimum curvature radius per fillet, m.
};

struct State
{
  Point position, velocity, acceleration;
};

struct Phase
{
  double start, duration;
  Point origin, initial, final;

  /** Integrate a smooth change of velocity over this phase. */
  State sample(double elapsed) const;
};

struct Trajectory
{
  std::vector<Phase> phases;
  std::vector<double> times;    // One per input knot, including straight-through points.
  std::vector<double> radii;    // Actual minimum radius at each rounded corner.
  double duration = 0;

  /** Evaluate the reference, holding still outside the time interval. */
  State sample(double time) const;
};

/** Plan one path. Interior knots guide turns, endpoints require a full stop. */
Trajectory plan(const std::vector<Point> & path, const Limits & limits);
}  // namespace free_flight
