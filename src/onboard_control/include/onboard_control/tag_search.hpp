/** @file tag_search.hpp
 * @brief Segment-local image evidence and one bounded sweep along the immutable arrival axis.
 */
#pragma once

#include <chrono>
#include <deque>
#include <memory>
#include <optional>

#include "onboard_control/raw_observation.hpp"
#include "onboard_control/reference_generator.hpp"

namespace onboard_control::tag
{
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;

struct Parameters
{
  double speed{}, acceleration{}, limit{}, clearance{}, margin{}, observe{}, timeout{};
  double frame_timeout{}, camera_start{}, stop_speed{}, stop_error{};
#ifdef TAG_SEARCH_EXPERIMENT
  double step{}, dwell{};
#endif
};

struct Pose
{
  std::int64_t stamp{}, arrival{};
  Eigen::Vector3d position;
  Eigen::Quaterniond attitude;
};

/** Raw samples cover only the image admission interval. Hits never feed the calibration solver. */
struct Evidence
{
  std::deque<Pose> raw;
  std::optional<Pose> last_seen_pose;
  std::int64_t since{}, last_frame{}, last_seen{};
  int hits{}, frames{};
  bool seen_enroute{};
  std::string error;

  void begin(std::int64_t now)
  {
    since = now;
    last_frame = 0;
    hits = frames = 0;
    error.clear();
  }

  bool append(const RawObservation & input);
  void observe(std::int64_t stamp, std::int64_t now, bool visible, bool enroute);
};

enum class Phase {Idle, Enroute, Observe, Moving, Braking, Recheck, Sampling};

struct Search
{
  Phase phase{Phase::Idle};
  int id{-1}, direction{};
  bool reversed{};
  std::string token, session, instance;
  std::uint64_t revision{};
  Evidence evidence;
  Time renewed{}, started{}, waiting{}, stable{};
  Eigen::Vector2d axis{Eigen::Vector2d::Zero()};
  Eigen::Vector3d center{Eigen::Vector3d::Zero()}, target{Eigen::Vector3d::Zero()};
  double forward{}, backward{}, offset{}, nominal{};
  std::unique_ptr<ReferenceGenerator> motion;

  /** Only level, collinear route segments provide implicit clearance. */
  void bounds(const Eigen::Vector3d & start, const Eigen::Vector3d & goal,
    const std::optional<Eigen::Vector3d> & next, const Parameters & config);
  /** Return the next unsearched signed limit, with at most one change of direction. */
  std::optional<double> next_stop(const Parameters & config);
};
}  // namespace onboard_control::tag
