/** @file line_run.hpp
 * @brief One line-following run, its initial anchor and the handoff from Tag calibration.
 * Worker I/O and reference geometry have their own lifetimes.
 */
#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

#include "onboard_control/line_task_frame.hpp"

namespace onboard_control::line
{
class Run
{
public:
  using Time = std::chrono::steady_clock::time_point;

  void activate(Time now, const Vec2 & start)
  {
    active_ = true;
    last_frame_ = now;
    ++task_;
    start_ = start;
  }

  /** Only a following segment waits for evidence newer than this fusion. */
  void fused(Time now, bool has_next)
  {
    if (has_next) {awaiting_release_ = now;} else {awaiting_release_.reset();}
  }

  void camera_released(Time now)
  {
    awaiting_release_.reset();
    last_frame_ = now;  // Restart the stall timer when the reader can contribute again.
  }

  void received_frame(Time now) {last_frame_ = now;}
  bool stalled(Time now) const {return now - last_frame_ > std::chrono::seconds(1);}

  /** Called after camera release and the final active event. Never reuse the task number. */
  void finish()
  {
    active_ = false;
    awaiting_release_.reset();
  }

  bool active() const {return active_;}
  std::uint64_t task() const {return task_;}
  const Vec2 & start() const {return start_;}
  std::optional<Time> awaiting_release() const {return awaiting_release_;}

private:
  bool active_{};
  std::uint64_t task_{};
  Vec2 start_{Vec2::Zero()};
  Time last_frame_{};
  std::optional<Time> awaiting_release_;
};
}  // namespace onboard_control::line
