// Offline Python adapter. The trajectory library itself only requires Eigen.
#include "trajectory.hpp"

#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace free_flight;

PYBIND11_MODULE(_native, m)
{
  py::class_<State>(m, "State")
    .def_readonly("position", &State::position)
    .def_readonly("velocity", &State::velocity)
    .def_readonly("acceleration", &State::acceleration);
  py::class_<Trajectory>(m, "Trajectory")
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
