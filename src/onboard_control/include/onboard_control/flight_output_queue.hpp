/** @file flight_output_queue.hpp
 * @brief Ordered off-thread delivery of flight notifications, independent of the flight locks.
 * Only immutable, fully addressed messages belong here. Never queue setpoints or FCU requests.
 */
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <exception>
#include <functional>
#include <iterator>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

namespace onboard_control
{
class FlightOutputQueue
{
public:
  enum class Kind {Refresh, Path, Progress, Motion, Final, Capture, Video, Frame};
  using Origin = std::array<double, 3>;  // The only variable part of odom -> fcu_local.
  static constexpr std::size_t kResultDepth = 512;  // Ground and media DDS/history window.
  // One full 256-waypoint route fits even with two progress events per arrival.
  static constexpr std::size_t kLimit = 1024;
  static constexpr std::size_t kPathLimit = 8;  // Keep large RViz messages separate from events.
  static constexpr std::size_t kFrameLimit = 8;  // Origin changes, independent of path bursts.
  static constexpr std::size_t kEvents = kLimit - kPathLimit - kFrameLimit;
  // Protect 256 captures and 32 terminal/video events from motion and progress traffic.
  static constexpr std::size_t kReserve = 256 + 32;

  explicit FlightOutputQueue(std::chrono::nanoseconds handoff)
  : handoff_(handoff), worker_([this] {run();}) {}

  ~FlightOutputQueue() {stop();}

  /** Preserve the ordinary send order when idle. Never wait behind a blocked write. */
  bool submit(Kind kind, std::uint64_t ticket, std::function<void()> send, Origin origin = {})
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
    std::optional<std::uint64_t> replaced;
    if (kind == Kind::Frame) {
      replaced = prepare_frame(origin);
    } else if (path(kind)) {
      if (paths_ == kPathLimit) {
        // Retire the oldest display update. Insert the newest at its actual FIFO position.
        pending_.erase(std::find_if(pending_.begin(), pending_.end(),
          [](const Entry & e) {return path(e.kind);}));
        --paths_;
        ++superseded_;
      }
    } else {
      const auto events = pending_.size() - paths_ - frames_;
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
        replaced = old->ticket;
        pending_.erase(old);
      }
    }
    pending_.push_back({kind, ticket, std::move(send)});
    if (path(kind)) {++paths_;}
    if (kind == Kind::Frame) {++frames_;}
    ready_.notify_one();
    if (replaced) {
      lock.unlock();
      failure(kind, *replaced, "replaced by newer state at capacity");
    } else if (idle && kind != Kind::Refresh && kind != Kind::Frame && handoff_.count() > 0) {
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

  static bool path(Kind kind) {return kind == Kind::Refresh || kind == Kind::Path;}

  /** Keep the first and last pending transforms. Coalesce only consecutive equal origins. */
  std::optional<std::uint64_t> prepare_frame(const Origin & origin)
  {
    const auto frame = [](const Entry & e) {return e.kind == Kind::Frame;};
    std::optional<std::uint64_t> replaced;
    if (frames_ > 1 && latest_origin_ == origin) {
      const auto last = std::find_if(pending_.rbegin(), pending_.rend(), frame);
      pending_.erase(std::prev(last.base()));
      --frames_;
      ++superseded_;
    } else if (frames_ == kFrameLimit) {
      // Only distinct updates can exhaust the slots. Report loss of an intermediate origin.
      const auto first = std::find_if(pending_.begin(), pending_.end(), frame);
      const auto old = std::find_if(std::next(first), pending_.end(), frame);
      replaced = old->ticket;
      pending_.erase(old);
      --frames_;
    }
    latest_origin_ = origin;
    return replaced;
  }

  /** Count every failure. Always report a new kind even during a burst of motion failures. */
  bool failure(Kind kind, std::uint64_t ticket, const char * reason)
  {
    const auto count = ++failures_;
    const unsigned mask = 1u << static_cast<unsigned>(kind);
    if (!(reported_.fetch_or(mask) & mask) || (count & (count - 1)) == 0) {
      constexpr const char * names[] = {
        "refresh", "path", "progress", "motion", "final", "capture", "video", "frame"};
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
        if (path(item.kind)) {--paths_;}
        if (item.kind == Kind::Frame) {--frames_;}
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
  std::size_t paths_{0}, frames_{0};
  Origin latest_origin_{};
  std::atomic<std::uint64_t> failures_{0}, superseded_{0};
  std::atomic<unsigned> reported_{0};
  std::thread worker_;
};
}  // namespace onboard_control
