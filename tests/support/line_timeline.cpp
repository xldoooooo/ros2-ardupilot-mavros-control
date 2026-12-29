/** @file line_timeline.cpp
 * @brief Drive the production line codec and reference from a synthetic 100 Hz capture clock.
 */
#include <iostream>
#include "line_worker_codec.hpp"

namespace
{
// Synthetic camera and floor match tests.support.line_geometry.PROFILE.
constexpr double kControlPeriod = .01;
constexpr std::int64_t kTickNs = 10'000'000;
constexpr std::int64_t kStartNs = 1'000'000'000;
}

/** One JSON packet per control cycle. Return the real worker input, including the last adopted seed. */
int main()
{
  using namespace onboard_control;
  using namespace line::worker_codec;
  line::Reference reference;
  line::Input in;
  in.task = in.segment = 1;
  in.goal = {25., 0.};
  in.basis.session = "synthetic";
  in.basis.known = in.raw_valid = true;
  in.ground_z = .07;
  in.basis.origin.z() = .06;
  in.now_ns = kStartNs;
  for (std::string request; std::getline(std::cin, request); in.now_ns += kTickNs) {
    const auto tick = Json::parse(request);
    in.raw = {tick.at("x").get<double>(), tick.value("y", 0.), 1.025};
    in.raw_arrival_ns = in.raw_ns = in.now_ns;
    in.raw_ns += tick.value("header_shift_ns", std::int64_t{0});
    if (tick.value("rebase", false)) {
      // New revision, same alignment. Only the observation epoch changes.
      ++in.basis.revision;
      in.basis.corrected = true;
    }
    if (tick.value("jump", false)) {
      in.raw_ns -= kTickNs;
      in.raw.y() = .13;
    }
    reference.prepare(in);
    Json result;
    if (tick.at("capture").get<bool>()) {
      result["state"] = Json::parse(encode(in, reference.history()));
    }
    std::optional<line::Observation> sample;
    if (tick.contains("reply")) {
      const auto packet = tick.at("reply").dump();
      std::string status;
      sample = decode(packet.data(), packet.size(), status);
    }
    ControlReference ref;
    ref.position = in.raw;
    ref.velocity.x() = 1.;
    const auto out = reference.apply(in, sample, in.raw.head<2>(), false, .3, kControlPeriod, ref);
    result["guard"] = out.guard;
    result["mapped"] = out.mapped;
    result["y"] = ref.position.y();
    if (sample || out.guard) {
      result["reason"] = out.reason;
      result["accepted"] = out.accepted;
    }
    std::cout << result.dump() << std::endl;
  }
}
