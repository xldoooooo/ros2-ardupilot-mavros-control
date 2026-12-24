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

namespace onboard_control::line
{

/** One authoritative mapping of the raw FCU frame into the executor's local task axes. */
struct Basis
{
  std::string session;
  std::uint64_t revision{};
  bool known{}, corrected{};
  Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
  Vec2 translation{Vec2::Zero()};
  double yaw{};

  Vec2 direction(const Vec2 & value) const
  {
    return corrected ? Eigen::Rotation2Dd(yaw) * value : value;
  }

  Vec2 point(const Vec2 & value) const
  {
    return direction(value) + (corrected ? translation : Vec2(origin.head<2>()));
  }
};

/** Inputs are read-only snapshots. A generation change fences queued old pixels and results. */
struct Input
{
  std::uint64_t task{}, segment{}, generation{};
  std::int64_t now_ns{}, raw_ns{}, raw_arrival_ns{};
  Vec2 start{Vec2::Zero()}, goal{Vec2::Zero()};
  Eigen::Vector3d raw{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond attitude{Eigen::Quaterniond::Identity()};
  Basis basis;
  double ground_z{};  // Local ground datum. The raw plane is ground_z - origin.z.
  bool raw_valid{}, waiting_camera{}, searching{};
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
};

struct Adjustment
{
  bool accepted{}, usable{}, neutral{true}, settled{true}, mapped{}, guard{};
  Vec2 goal{Vec2::Zero()}, task_offset{Vec2::Zero()};
  double longitudinal{}, uncertainty{};
  double station{}, residual{}, cross_track{}, heading{}, age_s{-1.}, travel{}, distance{};
  double position{}, velocity{}, acceleration{};
  std::string reason;
};

/** The same fresh-frame bound is used by production and the disconnected replay. */
constexpr std::int64_t kFrameLifetimeNs = 120'000'000;

/** Only this class adds to the unmodified generator sample. Call prepare before exchange. */
class Reference
{
public:
  /** Validate continuity and assign an epoch before exposing this input to the worker. */
  void prepare(Input & input);
  /** Undo the mapped join exactly once when starting the nominal generator. */
  Vec2 generator_start(Input input, const Vec2 & physical);
  /** Keep checking raw continuity during calibration, without updating the line or any reference. */
  void observe_raw(const Input & input);
  /** Re-evaluate the extension at the current station even when no new frame has arrived. */
  Adjustment apply(const Input & input, const std::optional<Observation> & observation,
    const Vec2 & vehicle, bool step, double tolerance, double dt, ControlReference & reference);
  const std::optional<Geometry> & history() const {return history_;}

private:
  void invalidate();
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
  Eigen::Vector3d last_raw_{Eigen::Vector3d::Zero()};
  Vec2 start_{Vec2::Zero()}, axis_{Vec2::Zero()}, travel_from_{Vec2::Zero()};
  Eigen::Quaterniond last_attitude_{Eigen::Quaterniond::Identity()};
  double travel_{};
  bool lost_frame_{};
  bool known_{}, valid_raw_{}, ending_{}, reversing_{};
  std::string reason_;
};
}  // namespace onboard_control::line
