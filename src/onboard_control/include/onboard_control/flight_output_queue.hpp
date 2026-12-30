/** @file flight_output_queue.hpp
 * @brief Ordered off-thread delivery of flight notifications, independent of the flight locks.
 * Only immutable, fully addressed messages belong here. Never queue setpoints or FCU requests.
 */
#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

namespace onboard_control
{
class FlightOutputQueue
{
public:
  enum class Kind {Refresh, Path, Progress, Motion, Final, Capture, Video};
  // One full 256-waypoint route fits even with two progress events per arrival.
  static constexpr std::size_t kLimit = 1024;
  static constexpr std::size_t kPathLimit = 8;  // Keep large RViz messages separate from events.
  static constexpr std::size_t kEvents = kLimit - kPathLimit;
  // Protect 256 captures and 32 terminal/video events from motion and progress traffic.
  static constexpr std::size_t kReserve = 256 + 32;

  explicit FlightOutputQueue(std::chrono::nanoseconds handoff)
  : handoff_(handoff), worker_([this] {run();}) {}

  ~FlightOutputQueue() {stop();}

  /** Preserve the ordinary send order when idle. Never wait behind a blocked write. */
  bool submit(Kind kind, std::uint64_t ticket, std::function<void()> send)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (closing_) {
      lock.unlock();
      return failure(kind, ticket, "sender stopped");
    }
    const bool idle = !sending_ && pending_.empty();
    if (kind == Kind::Refresh && !idle) {
      // Periodic RViz refresh only. The transition that created or cleared a path is separate.
      ++superseded_;
      return true;
    }
    std::optional<std::uint64_t> replaced_video;
    if (preview(kind)) {
      if (paths_ == kPathLimit) {
        // Retire the oldest display update. Insert the newest at its actual FIFO position.
        pending_.erase(std::find_if(pending_.begin(), pending_.end(),
          [](const Entry & e) {return preview(e.kind);}));
        --paths_;
        ++superseded_;
      }
    } else {
      const auto events = pending_.size() - paths_;
      // Hold the last event slot for the transient-local recording state, including STOP.
      const bool frequent = kind == Kind::Motion || kind == Kind::Progress;
      if (kind != Kind::Video && events >= (frequent ? kEvents - kReserve : kEvents - 1)) {
        lock.unlock();
        return failure(kind, ticket, "queue full");
      }
      if (events == kEvents) {
        // Only a video command can occupy or replace that final slot.
        const auto old = std::find_if(pending_.begin(), pending_.end(),
          [](const Entry & e) {return e.kind == Kind::Video;});
        replaced_video = old->ticket;
        pending_.erase(old);
      }
    }
    pending_.push_back({kind, ticket, std::move(send)});
    if (preview(kind)) {++paths_;}
    ready_.notify_one();
    if (replaced_video) {
      lock.unlock();
      failure(kind, *replaced_video, "replaced by newer recording state at capacity");
    } else if (idle && kind != Kind::Refresh && handoff_.count() > 0) {
      // Wake immediately on normal completion. A slow DDS endpoint cannot own the next tick.
      sent_.wait_for(lock, handoff_, [this] {return !sending_ && pending_.empty();});
    }
    return true;
  }

  /** Close admission and drain accepted work while publishers and their context are alive. */
  void stop()
  {
    std::call_once(stop_once_, [this] {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          closing_ = true;
        }
        ready_.notify_one();
        worker_.join();
      });
  }

  std::uint64_t failures() const {return failures_.load();}
  std::uint64_t superseded() const {return superseded_.load();}

private:
  struct Entry
  {
    Kind kind;
    std::uint64_t ticket;
    std::function<void()> send;
  };

  static bool preview(Kind kind) {return kind == Kind::Refresh || kind == Kind::Path;}

  /** Count every failure. Always report a new kind even during a burst of motion failures. */
  bool failure(Kind kind, std::uint64_t ticket, const char * reason)
  {
    const auto count = ++failures_;
    const unsigned mask = 1u << static_cast<unsigned>(kind);
    if (!(reported_.fetch_or(mask) & mask) || (count & (count - 1)) == 0) {
      constexpr const char * names[] = {
        "refresh", "path", "progress", "motion", "final", "capture", "video"};
      std::fprintf(stderr, "Flight output failed: %s ticket=%llu count=%llu (%s)\n",
        names[static_cast<unsigned>(kind)], static_cast<unsigned long long>(ticket),
        static_cast<unsigned long long>(count), reason);
    }
    return false;
  }

  /** No flight-state access. A throwing publisher must not strand the next ticket. */
  void run()
  {
    for (;;) {
      Entry item;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] {return closing_ || !pending_.empty();});
        if (pending_.empty()) {return;}
        item = std::move(pending_.front());
        pending_.pop_front();
        if (preview(item.kind)) {--paths_;}
        sending_ = true;
      }
      try {
        item.send();
      } catch (const std::exception & error) {
        failure(item.kind, item.ticket, error.what());
      } catch (...) {
        failure(item.kind, item.ticket, "unknown publisher exception");
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        sending_ = false;
      }
      sent_.notify_one();
    }
  }

  const std::chrono::nanoseconds handoff_;
  std::mutex mutex_;
  std::once_flag stop_once_;
  std::condition_variable ready_, sent_;
  std::deque<Entry> pending_;
  bool closing_{false}, sending_{false};
  std::size_t paths_{0};
  std::atomic<std::uint64_t> failures_{0}, superseded_{0};
  std::atomic<unsigned> reported_{0};
  std::thread worker_;
};
}  // namespace onboard_control
