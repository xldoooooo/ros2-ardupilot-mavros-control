/** @file line_reference.hpp
 * @brief Optional raw-Odin line geometry and bounded task-frame corrections to a straight reference.
 * No ROS, camera, image dependency or actuator output. All timestamps are acquisition-clock ns.
 */
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "onboard_control/dob_controller.hpp"
#include "onboard_control/line_task_frame.hpp"
#include "onboard_control/raw_observation.hpp"

namespace onboard_control::line
{

using Basis = RawBasis;  // Preserve the public line geometry type name.

/** Only line following adds task geometry and the generation fence for queued images. */
struct Input : RawObservation
{
  std::uint64_t task{}, segment{}, generation{};
  Vec2 start{Vec2::Zero()}, goal{Vec2::Zero()};
  double ground_z{};  // Local ground datum. The raw plane is ground_z - origin.z.
  bool waiting_camera{}, searching{};
  struct Projection {Vec2 start, goal;};
  std::optional<Projection> observed{};  // Live map projection, for validation only.

  /** Steer on the accepted segment while keeping a different live target for arrival checks. */
  void follow(const Vec2 & accepted_start, const Vec2 & accepted_goal)
  {
    observed.reset();
    if (start == accepted_start && goal == accepted_goal) {return;}
    observed = Projection{start, goal};
    start = accepted_start;
    goal = accepted_goal;
  }
};

/** A physical line, never a previous control correction or a corrected-world point. */
struct Geometry
{
  Vec2 point{Vec2::Zero()}, direction{Vec2::UnitX()}, observed_at{Vec2::Zero()};
  double position_quality{}, direction_quality{}, span{}, sigma_rad{};
  std::int64_t stamp_ns{};
  std::optional<Anchor> anchor{};
  double tape_width_m{0.015};  // Legacy workers omit the default 15 mm width.
};

/** One bounded observation outcome. Missing geometry is distinct from an absent frame. */
struct Observation
{
  std::uint64_t task{}, segment{}, generation{}, revision{};
  std::string session, reason;
  std::int64_t stamp_ns{};
  std::optional<Geometry> geometry;
  bool unresolved{};
  std::optional<Vec2> unresolved_at{};  // Raw FCU XY at the conflicting exposure, if supplied.
};

struct Adjustment
{
  bool accepted{}, usable{}, neutral{true}, settled{true}, mapped{}, guard{};
  Vec2 goal{Vec2::Zero()}, task_offset{Vec2::Zero()};
  Vec2 observed_goal{Vec2::Zero()};  // The same raw anchor applied to the latest map projection.
  double longitudinal{}, uncertainty{};
  double station{}, residual{}, cross_track{}, heading{}, age_s{-1.}, travel{}, distance{};
  double position{}, velocity{}, acceleration{};
  std::string reason;
};

/** The same fresh-frame bound is used by production and the disconnected replay. */
constexpr std::int64_t kFrameLifetimeNs = 120'000'000;
// Match the visual estimator's maximum acquisition gap for consecutive observations.
constexpr std::int64_t kContinuityNs = 350'000'000;

/** Only this class adds to the unmodified generator sample. Call prepare before exchange. */
class Reference
{
public:
  /** Validate continuity and assign an epoch before exposing this input to the worker. */
  void prepare(Input & input);
  /** Undo the mapped join exactly once when starting the nominal generator. */
  Vec2 generator_start(Input input, const Vec2 & physical);
  /** Remove the physical servo offset before projecting a measured position onto the nominal leg. */
  Vec2 offset() const;
  /** Keep checking raw continuity during calibration, without updating the line or any reference. */
  void observe_raw(const RawObservation & input);
  /** Re-evaluate the extension at the current station even when no new frame has arrived. */
  Adjustment apply(const Input & input, const std::optional<Observation> & observation,
    const Vec2 & vehicle, bool step, double tolerance, double dt, ControlReference & reference);
  const std::optional<Geometry> & history() const {return history_;}

private:
  void invalidate();
  void begin_interval(std::int64_t now_ns);
  struct Servo
  {
    double position{}, speed{}, acceleration{};
    void shape(double desired, double feedforward, double dt, double maximum, bool weak);
    bool settled(double target) const {return speed == 0. && acceleration == 0. && position == target;}
  };
  TaskFrame frame_;
  Servo along_, lateral_;
  std::optional<Geometry> history_;
  std::string session_;
  std::uint64_t task_{}, segment_{}, generation_{}, revision_{};
  std::int64_t first_ns_{}, frame_ns_{}, raw_ns_{}, last_progress_ns_{};
  std::int64_t last_tick_ns_{}, last_receipt_ns_{};  // Host clocks, independent of device uptime.
  Eigen::Vector3d last_raw_{Eigen::Vector3d::Zero()};
  Vec2 start_{Vec2::Zero()}, axis_{Vec2::Zero()}, travel_from_{Vec2::Zero()};
  Eigen::Quaterniond last_attitude_{Eigen::Quaterniond::Identity()};
  double travel_{};
  bool lost_frame_{};
  bool known_{}, valid_raw_{}, ending_{}, reversing_{};
  std::string reason_;
};
}  // namespace onboard_control::line
