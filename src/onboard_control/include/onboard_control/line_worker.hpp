/** @file line_worker.hpp
 * @brief Private bounded transport for an optional process. No image or ROS dependencies.
 */
#pragma once

#include <atomic>
#include <mutex>
#include <thread>

#include "onboard_control/line_reference.hpp"

namespace onboard_control::line
{
/** Newest-only exchange. An epoch is retired only after its direct camera owner has exited. */
class Worker
{
public:
  Worker() = default;
  ~Worker();
  Worker(const Worker &) = delete;
  Worker & operator=(const Worker &) = delete;

  /** Configure once at node startup. An empty path disables only the optional process. */
  void configure(const std::string & executable, bool allow_prime = false);
  /** Load the bundled reader without sending state or permitting device access. */
  void prime();
  /** Submit the current snapshot and take at most one response without waiting for IO. */
  std::optional<Observation> exchange(const Input & in, const std::optional<Geometry> & seed);
  /** Retire the connection immediately. The worker thread owns process exit and descriptor cleanup. */
  void release();
  bool released() const {return stopped_ == requested_;}
  const std::string & detail() const {return detail_;}
  std::uint64_t skipped() const {return skipped_;}
  std::int64_t received_ns() const {return received_ns_;}

private:
  void notify() const;
  void supervise();
  std::string executable_, detail_;
  int wake_{-1};
  bool allow_prime_{false};
  std::thread thread_;
  // Odd numbers are active, even numbers request closure. Rapid close/open cannot resurrect an old job.
  std::atomic<std::uint64_t> requested_{0}, stopped_{0}, failed_{0}, skipped_{0};
  std::atomic<bool> finish_{false};
  std::mutex mutex_;
  std::uint64_t outgoing_epoch_{}, incoming_epoch_{};
  std::optional<Input> outgoing_;
  std::optional<Geometry> seed_;
  std::optional<Observation> incoming_;
  std::string status_;
  std::int64_t arrival_ns_{}, received_ns_{};
};
}  // namespace onboard_control::line
