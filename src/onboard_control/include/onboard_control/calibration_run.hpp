/** @file calibration_run.hpp
 * @brief Arrival transaction, owner lease, task window and fusion dwell without ROS transport.
 */
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include <Eigen/Core>

namespace onboard_control
{
// Numeric values are part of the control diagnostics.
enum class CalibrationStage {kIdle, kClaim, kClear, kStart, kRun, kFusion, kSimulationWait, kSearch, kPrepare};

class CalibrationRun
{
public:
  using Time = std::chrono::steady_clock::time_point;
  // FCU pose and velocity, then bridge pose and velocity. Each source has its own callback.
  static constexpr std::size_t kFusionInputs = 4;
  using SourceStamps = std::array<std::int64_t, kFusionInputs>;
  struct Fusion
  {
    std::array<Time, kFusionInputs> entered;
    SourceStamps source_ns{};  // Zero denotes an unstamped input.
  };
  enum class Settlement {Waiting, Settling, Complete};
  struct Window
  {
    std::string instance, session;
    std::uint64_t revision;
  };
  struct State
  {
    CalibrationStage stage{CalibrationStage::kIdle};
    std::string source, instance, session, job, detail;
    std::uint64_t window_revision{}, base_revision{}, applied_revision{};
    bool follow_fusion{};
    // Callback entry uses steady time. Source stamps stay in the ROS clock domain.
    Time started{}, application_time{}, stable_since{};
    std::int64_t application_stamp{};
  };

  const State & state() const {return state_;}
  bool active() const {return state_.stage != CalibrationStage::kIdle;}

  // Task history ends here. The service request sequence outlives individual tasks.
  void begin_task() {previous_.reset();}
  bool continues(bool requested) const {return previous_ && requested;}
  bool matches_previous(const std::string & instance, const std::string & session,
    std::uint64_t revision, bool nonempty, bool unknown) const;

  void simulate(Time now);
  bool finish_simulation(Time now);
  void begin(Time now, Window window, std::uint64_t base_revision, std::int64_t stamp, unsigned point);
  bool timed_out(Time now, double seconds) const;
  void claim_sent() {state_.stage = CalibrationStage::kClaim;}
  void claimed(Time now, bool search);
  bool owner_lost(const std::string & owner, Time heartbeat) const;
  bool renewal_due(Time now) const;
  void renewal_sent(Time now) {renewed_ = now;}
  void search_progress(const char * description) {state_.detail = description;}
  void search_finished() {state_.stage = CalibrationStage::kPrepare;}

  std::uint64_t next_sequence() {return ++sequence_;}
  void reuse_window() {state_.stage = CalibrationStage::kStart;}
  void clear_sent();
  bool cleared(bool accepted, const std::string & instance, std::uint64_t revision);
  void start_sent(bool next, int tag);
  void started(const std::string & job);
  bool tracks(const std::string & job) const;
  void observe_application(bool applying, std::uint64_t revision);
  void applied(Time observed, std::int64_t stamp, std::uint64_t revision, std::uint64_t window);
  void interrupt_fusion();
  Settlement settle(Time now, const std::optional<Fusion> & evidence, const Eigen::Vector2d & reference,
    double hold_seconds, bool check_motion, double join_speed);
  void failed(const std::string & reason);
  void taken_over();
  void stop();

private:
  State state_;
  std::optional<Window> previous_;
  std::uint64_t sequence_{};
  Time renewed_{};
  Eigen::Vector2d fusion_start_{Eigen::Vector2d::Zero()};
  SourceStamps source_origins_{};  // Per-source dwell origins, adjusted for forward clock steps.
};
}  // namespace onboard_control
