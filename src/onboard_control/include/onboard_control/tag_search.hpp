/** @file tag_search.hpp
 * @brief Segment-local image evidence and one bounded sweep along the immutable arrival axis.
 */
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>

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

/** Geometry is independent of camera history and of the current reference generator. */
struct Sweep
{
  Eigen::Vector2d axis{Eigen::Vector2d::Zero()};
  double forward{}, backward{};
  int direction{};
  bool reversed{};

  /** Only level, collinear route segments provide implicit clearance. */
  void bounds(const Eigen::Vector3d & start, const Eigen::Vector3d & goal,
    const std::optional<Eigen::Vector3d> & next, const Parameters & config);
  /** Return the next unsearched signed limit, with at most one change of direction. */
  std::optional<double> next_stop(const Parameters & config, double nominal, bool seen_enroute);
};

/** A visit exclusively owns evidence, phase and motion. The adapter holds the execution lock. */
class Search
{
public:
  struct Visit
  {
    Phase phase{Phase::Idle};
    int id{-1};
    std::string token, session, instance;
    std::uint64_t revision{};
    Evidence evidence;
    Time renewed{}, started{}, waiting{}, stable{};
    Sweep sweep;
    Eigen::Vector3d center{Eigen::Vector3d::Zero()}, target{Eigen::Vector3d::Zero()};
    double offset{}, nominal{};
  };
  struct Flight
  {
    const VehicleKinematics & vehicle;
    const ControlReference & reference;
    double tolerance, speed_limit;
    bool waiting_for_clearance;
  };
  enum class Action {Wait, Sample, Move, Follow, Brake, Fail};
  struct Decision
  {
    Action action;
    bool stopped{};
    std::string error{};
  };

  const Visit & visit() const {return visit_;}
  bool enabled() const {return enabled_;}
  bool active() const {return visit_.id >= 0;}
  bool has_motion() const {return motion_ != nullptr;}
  bool searched() const {return visit_.phase == Phase::Sampling && visit_.sweep.direction != 0;}
  const std::string & failure() const {return failure_;}
  void begin_task(bool enabled) {enabled_ = enabled; failure_.clear();}
  void disable() {enabled_ = false;}
  void failed(const std::string & reason);
  void end_visit();
  void prepare(int id, const Eigen::Vector3d & start, const Eigen::Vector3d & goal,
    const std::optional<Eigen::Vector3d> & next, const Parameters & config);
  void start_watch(std::int64_t stamp, std::uint64_t sequence, std::size_t index);
  bool renewal_due(Time now) const;
  void watch_sent(Time now) {visit_.renewed = now;}
  bool release_watch();
  void append(const RawObservation & input, const std::string & instance, bool valid_motion);
  bool admit_frame(const std::string & token, int id, const std::string & error);
  void observe(std::int64_t stamp, std::int64_t now, bool visible);
  void arrive(Time now, std::int64_t stamp, const Eigen::Vector3d & center);
  const char * invalid(Time now, const Parameters & config, std::uint64_t revision,
    const std::string & session, const std::string & instance) const;
  Decision decide(Time now, std::int64_t stamp, const Parameters & config, const Flight & flight);

  std::optional<double> next_stop(const Parameters & config);
  /** Sweeps need continuous motion. Keep the locked route setting unchanged. */
  static constexpr ReferenceGeneratorType motion_method(ReferenceGeneratorType route)
  {
    return route == ReferenceGeneratorType::kStepPosition || route == ReferenceGeneratorType::kPathFollow ?
      ReferenceGeneratorType::kTrapezoidalProfile : route;
  }
  void create_motion(ReferenceGeneratorType type, ReferenceGeneratorParameters params, const Parameters & config);
  void move(const Eigen::Vector3d & origin, double stop, double heading);
  void wait_for_clearance(Time now) {visit_.waiting = now;}
  void resume(const ControlReference & reference);
  GeneratedReference advance(double dt) {return motion_->update(dt);}
  GeneratedReference measure(const Eigen::Vector3d & origin);
  bool settled(Time now, bool finished, bool stopped, const ControlReference & reference,
    const Eigen::Vector3d & position, double tolerance, double hold_seconds);
  void recheck(Time now, std::int64_t stamp);

private:
  bool enabled_{};
  std::string failure_;
  Visit visit_;
  std::unique_ptr<ReferenceGenerator> motion_;
};
}  // namespace onboard_control::tag
