// Offline point-mass replay. The input is a sampled ENU reference, independent of the planner.
// Only the existing controller computes attitude and thrust. No ROS or actuator interfaces.
#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>

#include "onboard_control/dob_controller.hpp"

namespace py = pybind11;
using namespace onboard_control;
using Matrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using Vector = Eigen::Vector3d;

namespace
{
/** Map the trajectory gain profile and actuator settings, without simulator defaults. */
ControllerParameters parameters(const py::dict & values)
{
  const auto read = [&](const char * name) {return values[name].cast<double>();};
  ControllerParameters p;
  p.wn_xy = read("trajectory_wn_xy");
  p.wn_z = read("trajectory_wn_z");
  p.zeta_xy = read("trajectory_zeta_xy");
  p.zeta_z = read("trajectory_zeta_z");
  p.observer_xy = read("trajectory_dob_L_xy");
  p.observer_z = read("trajectory_dob_L_z");
  p.gravity = read("gravity");
  p.hover_throttle = read("hover_throttle");
  p.thrust_ratio = read("thrust_ratio");
  p.max_acceleration_xy = read("max_acceleration_xy");
  p.max_acceleration_z = read("max_acceleration_z");
  p.min_total_acceleration_z = read("min_total_acceleration_z");
  p.max_disturbance = read("max_disturbance");
  p.max_tilt_rad = read("max_tilt_degrees") * std::acos(-1.) / 180.;
  p.max_jerk_xy = read("max_jerk_xy");
  p.max_jerk_z = read("max_jerk_z");
  return p;
}

/** Advance at the profile clock with a causal zero-order hold and optional extra delay. */
Matrix replay(const Eigen::Ref<const Matrix> & reference, const py::dict & values,
  int delay_ticks, bool disturbance, bool limit_jerk)
{
  const auto p = parameters(values);
  const double dt = 1. / values["control_frequency"].cast<double>();
  if (reference.cols() != 10 || reference.rows() < 2 || !reference.allFinite() ||
    !(dt >= .001 && dt <= .05) || delay_ticks < 0 || delay_ticks > 1. / dt)
  {
    throw std::invalid_argument("Invalid P/V/A/yaw samples, frequency or output delay");
  }
  py::gil_scoped_release release;
  DobController controller(p);
  VehicleKinematics state;
  state.position = reference.row(0).head<3>().transpose();
  std::deque<Vector> pending(delay_ticks + 1, Vector::Zero());
  Eigen::Quaterniond previous = Eigen::Quaterniond::Identity();
  // XYZ, velocity, normalized thrust, tilt, angular rate and hard output limit contact.
  Matrix result(reference.rows(), 10);
  for (Eigen::Index i = 0; i < reference.rows(); ++i) {
    const auto row = reference.row(i);
    const ControlReference target{row.head<3>().transpose(), row.segment<3>(3).transpose(),
      row.segment<3>(6).transpose(), row[9]};
    if (i > 0) {
      Vector applied = pending.front();
      pending.pop_front();
      // Same synthetic 5–8 s acceleration pulse as tests/support/tracking_profile.cpp.
      const double before = (i - 1) * dt;
      if (disturbance && before >= 5. && before < 8.) {applied += Vector(.25, -.12, .08);}
      state.position += dt * state.velocity + .5 * dt * dt * applied;
      state.velocity += dt * applied;
    }
    // The first sample is stationary. Controller updates start at the first elapsed tick.
    if (i == 0) {
      previous = Eigen::AngleAxisd(target.yaw, Vector::UnitZ());
      result.row(i) << state.position.transpose(), state.velocity.transpose(), p.hover_throttle, 0., 0., 0.;
      continue;
    }
    const auto output = controller.compute(state, target, dt, true, limit_jerk);
    if (!output.valid) {throw std::runtime_error("PD+DOB returned an invalid output");}
    Vector force = output.mapped_acceleration;
    force.z() += p.gravity;
    const double tilt = std::atan2(force.head<2>().norm(), force.z());
    const double angular_rate = previous.angularDistance(output.attitude) / dt;
    previous = output.attitude;
    const bool limited = force.head<2>().norm() >= p.max_acceleration_xy - 1e-9 ||
      std::abs(output.mapped_acceleration.z()) >= p.max_acceleration_z - 1e-9 ||
      force.z() <= p.min_total_acceleration_z + 1e-9 || tilt >= p.max_tilt_rad - 1e-9;
    result.row(i) << state.position.transpose(), state.velocity.transpose(), output.thrust,
      tilt, angular_rate, static_cast<double>(limited);
    // mapped_acceleration precedes thrust clipping. Apply only realizable collective.
    if (force.norm() > p.gravity * p.thrust_ratio) {
      force *= p.gravity * p.thrust_ratio / force.norm();
    }
    force.z() -= p.gravity;
    pending.push_back(force);
  }
  return result;
}
}  // namespace

PYBIND11_MODULE(_tracking, m)
{
  m.def("replay", &replay);
}
