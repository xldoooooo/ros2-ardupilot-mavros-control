// Disconnected 100 Hz consumer. No ROS, FCU, mission, tracking controller or actuator interface.
// Compile with the production worker and line_reference sources on the target itself.
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <nlohmann/json.hpp>

#include "onboard_control/line_worker.hpp"

namespace
{
using namespace std::chrono_literals;
using Steady = std::chrono::steady_clock;
volatile std::sig_atomic_t running = 1;
void stop(int) {running = 0;}

std::int64_t wall_ns()
{
  const auto now = std::chrono::system_clock::now();
  return std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
}
}  // namespace

/** Feed a stationary synthetic raw pose and record the first use of each received sample. */
int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "consumer /absolute/path/to/input.sh /output/dir [input options]\n";
    return 2;
  }
  const auto directory = std::filesystem::absolute(argv[2]);
  std::filesystem::create_directories(directory);
  nlohmann::json options = nlohmann::json::array();
  for (int i = 3; i < argc; ++i) {options.push_back(argv[i]);}
  setenv("LINE_BENCH_DIR", directory.c_str(), 1);
  setenv("LINE_BENCH_ARGS", options.dump().c_str(), 1);
  auto * output = std::fopen((directory / "consume.csv").c_str(), "wx");
  if (!output) {return 1;}
  std::fprintf(output, "stamp,received,used,work_ns,accepted,age_s,travel,shift,skipped,reason\n");
  std::signal(SIGINT, stop);
  std::signal(SIGTERM, stop);
  using namespace onboard_control;
  line::Worker worker;
  worker.configure(argv[1], true);
  if (const auto * prime = std::getenv("LINE_BENCH_PRIME_MS")) {
    worker.prime();
    std::this_thread::sleep_for(std::chrono::milliseconds(std::stoi(prime)));
    std::cerr << "activation_ns=" << wall_ns() << '\n';
  }
  line::Reference reference;
  line::Input in;
  in.task = in.segment = 1;
  in.basis.session = "offline";
  in.basis.origin = {.085, -.0315, .06};
  in.raw = {-.085, .0315, 2.36};  // Synthetic height gives about 14 px tape, not a flight measurement.
  in.goal = {6., 0.};
  std::string detail;
  auto next = Steady::now();
  while (running) {
    std::this_thread::sleep_until(next);
    const auto tick = Steady::now();
    next = std::max(next + 10ms, tick);
    in.now_ns = in.raw_arrival_ns = wall_ns();
    in.raw_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(tick.time_since_epoch()).count();
    in.basis.known = in.raw_valid = true;
    ControlReference ref;
    reference.prepare(in);
    const auto result = worker.exchange(in, reference.history());
    const auto out = reference.apply(in, result, line::Vec2::Zero(), false, .3, .01, ref);
    const auto used = wall_ns();
    const auto work = std::chrono::duration_cast<std::chrono::nanoseconds>(Steady::now() - tick).count();
    if (worker.detail() != detail) {
      detail = worker.detail();
      std::cerr << detail << '\n';
    }
    std::fprintf(output, "%ld,%ld,%ld,%ld,%d,%.5f,%.5f,%.6f,%lu,%s\n",
      result ? result->stamp_ns : 0L, result ? worker.received_ns() : 0L, used, work,
      int(out.accepted), out.age_s, out.travel, out.position, worker.skipped(), out.reason.c_str());
  }
  worker.release();
  std::fclose(output);
}
