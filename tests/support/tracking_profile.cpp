/** @file tracking_profile.cpp
 * @brief Exercise production references and PD+DOB on a deterministic synthetic clock.
 * The point mass checks closed-loop sensitivity only. It has no attitude or motor dynamics.
 */
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <iomanip>
#include <iostream>
#include <string>

#include "onboard_control/calibration_hold.hpp"
#include "onboard_control/reference_state.hpp"
#include "onboard_control/waypoint_segment.hpp"
#include "onboard_control/waypoint_task.hpp"

using namespace onboard_control;
using Eigen::Vector3d;

namespace
{
// Freeze the 2026-12-30 simulation/control.yaml straight profile, independent of aircraft selection.
constexpr int kTicks = 2000;  // 20 seconds, including terminal hold.
constexpr int kRetarget = 400;  // Join during established cruise on the 10 m leg.
constexpr int kDelay = 6;  // Extra samples of delay on top of causal zero-order hold.
constexpr int kGapMs = 210;  // Reproduce a single missed-output interval during a map join.
constexpr std::array<int, 8> kUnevenMs{5, 10, 8, 17, 6, 7, 23, 4};  // 80 ms per block.
const Vector3d kStart{0., 0., 1.};  // Synthetic FCU-local ENU metres, stationary at t=0.

/** Freeze common speed and acceleration limits but retain method-specific shape and braking. */
ReferenceGeneratorParameters profile(bool limited)
{
  ReferenceGeneratorParameters p;
  p.second_order = {1.2, 1., .8, 1., 1., .2, .35, .15, .05, .05, limited};
  p.trapezoidal = {1., .2, .35, .15, .4, .18};
  p.s_curve = {1., .2, .35, .15, .4, .18, .4, .16};
  return p;
}

/** Use the simulator's gains and thrust mapping; zero observer gains form the DOB-off control. */
ControllerParameters gains(bool trajectory, bool dob)
{
  ControllerParameters p;
  p.hover_throttle = .22;
  p.max_jerk_xy = 10.;
  p.max_jerk_z = 8.;
  if (trajectory) {
    p.wn_xy = p.wn_z = 1.2;
    p.zeta_xy = p.zeta_z = 1.1;
    p.observer_xy = .5;
    p.observer_z = .3;
  }
  if (!dob) {p.observer_xy = p.observer_z = 0.;}
  return p;
}

/** Rotate and translate the FCU frame during a hold, then cancel on the same tick as a final shift. */
int calibration(bool trajectory, bool moving_frame)
{
  constexpr int first = 40, middle = 100, cancel = 150;  // Two basis changes and return to FCU velocity.
  constexpr double dt = .01;  // Same 100 Hz clock in both frames.
  DobController controller(gains(trajectory, true));
  CalibrationHold hold;
  ReferenceState target;
  target.hover_at({.08, -.04, 1.05}, 0.);
  for (int tick = 0; tick < 200; ++tick) {
    const bool following = tick >= first && tick < cancel;
    const double angle = !moving_frame || tick < first ? 0. :
      (tick < middle ? .37 : (tick < cancel ? -.23 : -.16));
    const Eigen::Rotation2Dd axes(angle);
    const Eigen::Vector2d shift(.5 * angle, -.7 * angle);
    const Vector3d velocity(.035, -.017, 0.);
    const auto position = (kStart + velocity * (dt * tick)).eval();
    const CalibrationHold::Raw raw{position.head<2>(), velocity, Eigen::Quaterniond::Identity()};
    VehicleKinematics state{position, velocity};
    state.position.head<2>() = axes * position.head<2>() + shift;
    state.velocity.head<2>() = axes * velocity.head<2>();
    // The FCU may report a fusion transient while physical raw-Odin velocity stays constant.
    if (moving_frame && following) {state.velocity.x() += .30;}
    if (tick == cancel) {target.hover_at(state.position, angle);}
    if (tick <= cancel) {
      const auto step = hold.project(raw, state, angle, target.current(), tick >= first, tick < cancel);
      if (step.failure) {return 4;}
      if (step.target) {target.follow_calibration(step.target->position, step.target->yaw);}
      if (step.transfer) {
        controller.rotate_horizontal_frame(step.transfer->rotation);
        if (step.transfer->rebase) {
          controller.rebase_horizontal_velocity(hold.state().control_velocity.head<2>());
        }
      }
      if (following) {state.velocity = hold.state().control_velocity;}
    }
    if (tick == cancel) {
      controller.rebase_horizontal_velocity(state.velocity.head<2>());
      hold.reset();
      if (!controller.set_gain_profile(gains(false, true), &state.velocity)) {return 5;}
    }
    const auto out = controller.compute(state, target.current(), dt, trajectory && tick < cancel);
    if (!out.valid) {return 6;}
    // Compare physical vectors after undoing the world-frame change.
    const Eigen::AngleAxisd inverse(-angle, Vector3d::UnitZ());
    std::cout << (inverse * (target.current().position - state.position)).transpose()
              << ' ' << (inverse * out.mapped_acceleration).transpose()
              << ' ' << (inverse * out.disturbance).transpose() << ' ' << out.thrust << '\n';
  }
  return 0;
}

/** The fixed recording follows a prescribed 15 s curve, independent of every controller output. */
VehicleKinematics recording(double time, const Vector3d & leg, Vector3d & applied)
{
  constexpr double duration = 15.;  // Synthetic traversal time, followed by stationary hold.
  const double u = std::min(time / duration, 1.);
  const double position = u * u * u * (10. - 15. * u + 6. * u * u);
  const double speed = 30. * u * u * (1. - u) * (1. - u) / duration;
  applied = leg * (60. * u * (1. - u) * (1. - 2. * u) / (duration * duration));
  return {kStart + leg * position, leg * speed};
}

/** A single point uses the production candidate, retry and dwell checks without ROS dependencies. */
struct Point
{
  struct {double x, y, z;} position;
  bool is_inspection{false}, is_calibration{false};
};

/** Run one method on a common initial state, time base, disturbance and target. */
int replay(ReferenceGeneratorType type, bool trajectory, bool dob, bool limited,
  const std::string & model, const Vector3d & leg, const std::string & clock, double shift)
{
  DobController controller(gains(trajectory, dob));
  WaypointSegment segment;
  segment.select(type);
  segment.prepare(profile(limited));
  WaypointSegment::Goal goal{kStart + leg, 0.};
  segment.anchor(goal);
  segment.started(0, segment.initial_sample(kStart, 0.));
  WaypointTask<Point> task;
  task.start({{{goal.position.x(), goal.position.y(), goal.position.z()}}});

  VehicleKinematics state{kStart, Vector3d::Zero()};
  // Update with the previously issued command, never the command computed at the end of this tick.
  std::deque<Vector3d> inputs(model == "delay" ? kDelay + 1 : 1, Vector3d::Zero());
  int elapsed_ms = 0;
  bool reached = false;
  for (int tick = 0; tick < kTicks; ++tick) {
    int ms = clock == "uneven" ? kUnevenMs[tick % kUnevenMs.size()] : 10;
    if (clock == "gap" && tick == kRetarget + 10) {ms = kGapMs;}
    const double dt = .001 * ms;
    const double before = .001 * elapsed_ms;
    elapsed_ms += ms;
    const auto now = WaypointSegment::Time{} + std::chrono::milliseconds(elapsed_ms);
    Vector3d applied = inputs.front();
    inputs.pop_front();
    if (model == "fixed") {
      state = recording(.001 * elapsed_ms, leg, applied);
    } else {
      // Identical rectangular disturbance with a recovery interval before terminal braking.
      if (before >= 5. && before < 8.) {applied += Vector3d(.25, -.12, .08);}
      state.position += state.velocity * dt + .5 * applied * dt * dt;
      state.velocity += applied * dt;
    }
    if (tick == kRetarget && shift != 0.) {
      goal.position.x() += shift;
      if (reached || !segment.accept_retarget(now, goal, {.05, .035, 1.})) {return 2;}
      segment.join_target(goal, 1.);
      task.start({{{goal.position.x(), goal.position.y(), goal.position.z()}}});
    }
    const auto sample = segment.advance(dt);
    const auto & ref = sample.control;
    auto arrival = WaypointArrivalState::kReached;
    if (!reached) {
      arrival = task.check_arrival(now, state.position, state.velocity, sample.finished,
        nullptr, {.30, .15, .30}).state;
      reached = arrival == WaypointArrivalState::kReached;
    }
    const auto output = controller.compute(state, ref, dt, trajectory, false);
    // The point-mass input is valid only when the thrust mapping did not clip.
    if (!output.valid || output.thrust <= 0. || output.thrust >= 1.) {return 3;}
    inputs.push_back(output.mapped_acceleration);
    std::cout << elapsed_ms << ' ' << sample.finished << ' ' << static_cast<int>(arrival)
              << ' ' << ref.position.transpose() << ' ' << ref.velocity.transpose()
              << ' ' << ref.acceleration.transpose() << ' ' << state.position.transpose()
              << ' ' << state.velocity.transpose() << ' ' << applied.transpose()
              << ' ' << output.mapped_acceleration.transpose() << ' ' << output.disturbance.transpose()
              << ' ' << output.thrust << '\n';
  }
  return 0;
}
}  // namespace

/** Keep stdout a numeric stream for exact per-tick comparisons in replay_tracking.py. */
int main(int argc, char ** argv)
{
  std::cout << std::setprecision(17);
  if (argc == 4 && std::string(argv[1]) == "calibration") {
    return calibration(std::stoi(argv[2]), std::stoi(argv[3]));
  }
  if (argc != 11) {return 1;}
  return replay(static_cast<ReferenceGeneratorType>(std::stoi(argv[1])), std::stoi(argv[2]),
    std::stoi(argv[3]), std::stoi(argv[4]), argv[5],
    {std::stod(argv[6]), std::stod(argv[7]), std::stod(argv[8])},
    argv[9], std::stod(argv[10]));
}
