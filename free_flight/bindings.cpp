// Offline Python adapter. The trajectory library itself only requires Eigen.
#include "trajectory.hpp"

#include <cmath>
#include <stdexcept>

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace free_flight;

namespace
{
/** Stretch only movement, keeping the same spatial curve, knot positions and radii. */
Trajectory stretched(Trajectory path, double factor)
{
  if (!std::isfinite(factor) || factor < 1.) {throw std::invalid_argument("Invalid time scale");}
  path.duration *= factor;
  for (auto & time : path.times) {time *= factor;}
  for (auto & phase : path.phases) {
    phase.start *= factor;
    phase.duration *= factor;
    phase.initial /= factor;
    phase.final /= factor;
  }
  return path;
}

/** Batch sampling avoids a Python callback per control tick. Columns are XYZ, V and A. */
auto sample_many(const Trajectory & path, const Eigen::VectorXd & times)
{
  Eigen::Matrix<double, Eigen::Dynamic, 9, Eigen::RowMajor> values(times.size(), 9);
  for (Eigen::Index i = 0; i < times.size(); ++i) {
    const auto s = path.sample(times[i]);
    values.row(i) << s.position.transpose(), s.velocity.transpose(), s.acceleration.transpose();
  }
  return values;
}
}  // namespace

PYBIND11_MODULE(_native, m)
{
  py::class_<State>(m, "State")
    .def_readonly("position", &State::position)
    .def_readonly("velocity", &State::velocity)
    .def_readonly("acceleration", &State::acceleration);
  py::class_<Trajectory>(m, "Trajectory")
    .def("stretched", &stretched)
    .def("sample_many", &sample_many)
    .def_property_readonly("ramps", [](const Trajectory & path) {
      py::list ramps;
      for (const auto & p : path.phases) {
        ramps.append(py::make_tuple(p.start, p.duration, p.initial, p.final));
      }
      return ramps;
    })
    .def_readonly("duration", &Trajectory::duration)
    .def_readonly("times", &Trajectory::times)
    .def_readonly("radii", &Trajectory::radii)
    .def_property_readonly("breaks", [](const Trajectory & path) {
      std::vector<double> times;
      for (const auto & phase : path.phases) {times.push_back(phase.start);}
      times.push_back(path.duration);
      return times;
    })
    .def("sample", &Trajectory::sample);
  m.def("plan", [](const std::vector<Point> & points, double speed, double acceleration,
    double deceleration, double radius) {
    return plan(points, {speed, acceleration, deceleration, radius});
  }, py::arg("points"), py::arg("speed"), py::arg("acceleration"), py::arg("deceleration"),
    py::arg("radius"));
}
