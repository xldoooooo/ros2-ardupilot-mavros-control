/** @file calibration_run.cpp
 * @brief Advance calibration on service and evidence events under the caller's lock.
 */
#include "onboard_control/calibration_run.hpp"

#include <algorithm>
#include <utility>

namespace onboard_control
{
namespace
{
// Ownership renewal leaves ample margin inside the service's 15 second lease.
constexpr double kOwnerRenewInterval = 2.0;
// Camera-free SITL demonstrates the arrival action without changing flight execution.
constexpr double kSimulationCalibrationWaitSeconds = 5.0;
}  // namespace

/** NEXT may reuse only the last successfully fused window of the same task. */
bool CalibrationRun::matches_previous(const std::string & instance, const std::string & session,
  std::uint64_t revision, bool nonempty, bool unknown) const
{
  return previous_ && instance == previous_->instance && session == previous_->session &&
    revision == previous_->revision && nonempty && !unknown;
}

void CalibrationRun::simulate(Time now)
{
  state_.started = now;
  state_.stage = CalibrationStage::kSimulationWait;
  state_.detail = "仿真校准：保持当前航点，等待 5 秒";
}

bool CalibrationRun::finish_simulation(Time now)
{
  if (std::chrono::duration<double>(now - state_.started).count() <
    kSimulationCalibrationWaitSeconds) {return false;}
  state_.stage = CalibrationStage::kIdle;
  state_.detail = "仿真校准：5 秒等待完成";
  return true;
}

/** Fence each visit before sending its claim. Only a submitted request enters kClaim. */
void CalibrationRun::begin(Time now, Window window, std::uint64_t base_revision,
  std::int64_t stamp, unsigned point)
{
  state_.started = renewed_ = now;
  state_.instance = std::move(window.instance);
  state_.session = std::move(window.session);
  state_.window_revision = window.revision;
  state_.base_revision = base_revision;
  state_.applied_revision = 0;
  state_.source = "onboard-calibration-" + std::to_string(stamp);
  state_.job.clear();
  state_.follow_fusion = false;
  state_.application_time = {};
  state_.application_stamp = 0;
  state_.stable_since = {};
  state_.detail = "航点 " + std::to_string(point) + " 自动校准：申请独占";
}

bool CalibrationRun::timed_out(Time now, double seconds) const
{
  return std::chrono::duration<double>(now - state_.started).count() > seconds;
}

void CalibrationRun::claimed(Time now, bool search)
{
  renewed_ = now;
  state_.stage = search ? CalibrationStage::kSearch : CalibrationStage::kPrepare;
}

bool CalibrationRun::owner_lost(const std::string & owner, Time heartbeat) const
{
  // A claim response can precede the next status heartbeat.
  return state_.stage != CalibrationStage::kClaim && owner != state_.source && heartbeat > renewed_;
}

bool CalibrationRun::renewal_due(Time now) const
{
  return state_.stage != CalibrationStage::kClaim &&
    std::chrono::duration<double>(now - renewed_).count() >= kOwnerRenewInterval;
}

void CalibrationRun::clear_sent()
{
  state_.stage = CalibrationStage::kClear;
  state_.detail = "自动校准：清空服务残留窗口（保留已生效修正）";
}

bool CalibrationRun::cleared(bool accepted, const std::string & instance, std::uint64_t revision)
{
  if (!accepted || instance != state_.instance) {return false;}
  state_.window_revision = revision;
  state_.stage = CalibrationStage::kStart;
  return true;
}

void CalibrationRun::start_sent(bool next, int tag)
{
  state_.detail = std::string("自动校准：") + (next ? "NEXT" : "FIRST") +
    " Tag " + std::to_string(tag) + "，采样并自动应用";
}

void CalibrationRun::started(const std::string & job)
{
  state_.job = job;
  state_.stage = CalibrationStage::kRun;
}

bool CalibrationRun::tracks(const std::string & job) const
{
  return (state_.stage == CalibrationStage::kRun || state_.stage == CalibrationStage::kFusion) &&
    job == state_.job;
}

void CalibrationRun::observe_application(bool applying, std::uint64_t revision)
{
  if (applying || revision != state_.base_revision) {state_.follow_fusion = true;}
}

/** Fence both FCU streams when the terminal job and frozen bridge sample first agree. */
void CalibrationRun::applied(Time observed, std::int64_t stamp,
  std::uint64_t revision, std::uint64_t window)
{
  state_.stage = CalibrationStage::kFusion;
  state_.applied_revision = revision;
  state_.window_revision = window;
  state_.application_time = observed;
  state_.application_stamp = stamp;
  state_.detail = "自动校准已应用，等待本次修正后的飞控融合输出与悬停稳定";
}

/** Keep the original job and revisions. Restoration requires fresh inputs and a full dwell. */
void CalibrationRun::interrupt_fusion()
{
  if (state_.stage != CalibrationStage::kFusion) {return;}
  state_.stable_since = {};
  state_.application_time = {};
}

/** The frame can translate despite near-zero velocity. Check the same dwell for line joins. */
CalibrationRun::Settlement CalibrationRun::settle(Time now, const std::optional<Fusion> & evidence,
  const Eigen::Vector2d & reference, double hold_seconds, bool check_motion, double join_speed)
{
  if (!evidence || state_.application_time == Time{}) {
    state_.stable_since = {};
    return Settlement::Waiting;
  }
  if (state_.stable_since == Time{}) {
    state_.stable_since = now;
    fusion_start_ = reference;
    source_origins_ = {};
  }
  const double held = std::chrono::duration<double>(now - state_.stable_since).count();
  using Nanoseconds = std::chrono::nanoseconds;
  auto observed = std::chrono::duration_cast<Nanoseconds>(now - state_.stable_since);
  for (std::size_t i = 0; i < source_origins_.size(); ++i) {
    const auto since = evidence->entered[i] - state_.stable_since;
    const auto elapsed = std::max(Nanoseconds::zero(), std::chrono::duration_cast<Nanoseconds>(since));
    observed = std::min(observed, elapsed);
    const auto stamp = evidence->source_ns[i];
    if (stamp == 0) {continue;}
    // Never credit source time beyond this callback, even after a jump partway through the dwell.
    auto & origin = source_origins_[i];
    origin = origin == 0 ? stamp : std::max(origin, stamp - elapsed.count());
    observed = std::min(observed, Nanoseconds(stamp - origin));
  }
  // Polling a single valid sample cannot finish a positive dwell. A zero hold stays immediate.
  if (hold_seconds > 0. && std::chrono::duration<double>(observed).count() < hold_seconds) {
    return Settlement::Waiting;
  }
  if (check_motion && (reference - fusion_start_).norm() > join_speed * held) {
    state_.stable_since = {};
    return Settlement::Settling;
  }
  previous_ = Window{state_.instance, state_.session, state_.window_revision};
  state_.detail = "自动校准完成，飞控已融合；后续绝对航点保持不变";
  return Settlement::Complete;
}

void CalibrationRun::failed(const std::string & reason)
{
  state_.detail = "自动校准失败：" + reason;
}

void CalibrationRun::taken_over()
{
  state_.detail = "自动校准已停止：航点控制已被接管";
}

/** Retain identity for Stop, lease release, diagnostics and the line-reader handoff. */
void CalibrationRun::stop()
{
  if (state_.stage != CalibrationStage::kSimulationWait) {state_.follow_fusion = false;}
  state_.stage = CalibrationStage::kIdle;
}
}  // namespace onboard_control
