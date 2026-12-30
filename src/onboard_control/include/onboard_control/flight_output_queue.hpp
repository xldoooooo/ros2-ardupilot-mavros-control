/** @file flight_output_queue.hpp
 * @brief Off-thread flight notifications. Three FIFO streams keep blocked DDS endpoints apart.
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
#include <functional>
#include <iterator>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

#include <poll.h>
#include <unistd.h>

namespace onboard_control
{
class FlightOutputQueue
{
public:
  enum class Kind {Refresh, Path, Progress, Motion, Final, Capture, Video, Frame, LandFinal, LandProgress};
  using Origin = std::array<double, 3>;  // The only variable part of odom -> fcu_local.
  // Include in-flight sends in the budgets shared with the corresponding DDS readers.
  static constexpr std::size_t kResultDepth = 512;  // Ground and media DDS/history window.
  static constexpr std::size_t kCaptureDepth = 256;  // One full inspection route.
  static constexpr std::size_t kTerminalReserve = 32;  // Protected from progress and motion.
  static constexpr std::size_t kLandReserve = 8;  // Protected even from other terminal results.
  // Display changes and desired recording state cannot consume one-shot event capacity.
  static constexpr std::size_t kVideoLimit = 8;
  static constexpr std::size_t kPathLimit = 8;
  static constexpr std::size_t kFrameLimit = 8;
  // One LAND retry interval is the upper bound for ordinary cross-stream ordering.
  static constexpr auto kCaptureOrderLimit = std::chrono::seconds(1);

  explicit FlightOutputQueue(std::chrono::nanoseconds handoff)
  : handoff_(handoff)
  {
    try {
      for (auto * lane : {&media_, &display_, &results_}) {
        lane->thread = std::thread([this, lane] {run(*lane);});
      }
    } catch (...) {
      stop();
      throw;
    }
  }

  ~FlightOutputQueue() {stop();}

  /** Preserve ordinary send order at transitions. Never wait behind a known backlog. */
  bool submit(Kind kind, std::uint64_t ticket, std::function<void()> send, Origin origin = {})
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (closing_) {return failure(kind, ticket, "sender stopped");}
    // Even a refused progress message must unblock results already ahead of LAND.
    if (kind == Kind::LandFinal || kind == Kind::LandProgress) {release_capture_order();}
    auto & lane = stream(kind);
    const bool idle = lane.idle();
    if (kind == Kind::Refresh && (!idle || !media_.idle() || !results_.idle())) {
      // Do not interpose a timer echo between an arrival's path clear and delayed result.
      ++superseded_;
      return true;
    }
    if (!admit(kind, ticket, origin)) {return false;}
    if (idle) {lane.started = Clock::now();}
    const auto id = ++lane.issued;
    // A refresh starts only on idle streams and has no predecessors. Give it the rest
    // of its handoff before a capture, never waiting on a clear that needs that capture.
    const auto capture = (&lane == &results_ || kind == Kind::Path) ? last_capture_ : 0;
    const auto path = kind == Kind::Capture ? last_refresh_ : (&lane == &results_ ? last_path_ : 0);
    lane.pending.push_back({kind, ticket, std::move(send), id, capture, path});
    if (kind == Kind::Capture) {last_capture_ = id; ++captures_;}
    if (kind == Kind::Video) {++videos_;}
    if (kind == Kind::Refresh) {last_refresh_ = id;}
    if (kind == Kind::Path) {last_path_ = id;}
    if (is_path(kind)) {++paths_;}
    if (kind == Kind::Frame) {++frames_;}
    lane.ready.notify_one();
    if (kind != Kind::Refresh && kind != Kind::Frame && handoff_.count() > 0) {
      // Share one deadline with outstanding predecessors. A blocked capture must not
      // restart the wait for each subsequent path and result in this transition.
      auto first = lane.started;
      if (media_.completed < capture) {first = std::min(first, media_.started);}
      if (display_.completed < path) {first = std::min(first, display_.started);}
      if (first + handoff_ > Clock::now()) {
        completed_.wait_until(lock, first + handoff_, [&] {return lane.completed >= id;});
      }
    }
    return true;
  }

  /** Close admission at a flight transition boundary, then release all flight locks. */
  void close()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closing_ = true;
    for (auto * lane : {&media_, &display_, &results_}) {lane->ready.notify_one();}
  }

  /** Drain accepted work while publishers and the ROS context are still alive. */
  void stop()
  {
    std::call_once(stop_once_, [this] {
        close();
        for (auto * lane : {&media_, &display_, &results_}) {
          if (lane->thread.joinable()) {lane->thread.join();}
        }
        // The result worker can finish before a late media/preview publisher fails.
        std::unique_lock<std::mutex> lock(mutex_);
        const auto remaining = std::exchange(diagnostic_, std::nullopt);
        lock.unlock();
        if (remaining) {report(*remaining);}
      });
  }

  std::uint64_t failures() const {return failures_.load();}
  std::uint64_t superseded() const {return superseded_.load();}
  std::uint64_t bypasses() const {return bypasses_.load();}

private:
  using Clock = std::chrono::steady_clock;

  struct Entry
  {
    Kind kind;
    std::uint64_t ticket;
    std::function<void()> send;
    std::uint64_t id, capture, path;
  };

  struct Lane
  {
    std::thread thread;
    std::condition_variable ready;
    std::deque<Entry> pending;
    std::uint64_t issued{0}, completed{0};
    Clock::time_point started{};
    bool sending{false};
    bool idle() const {return !sending && pending.empty();}
  };

  struct Failure
  {
    Kind kind;
    std::uint64_t ticket, count;
    const char * reason;
  };

  static bool is_path(Kind kind) {return kind == Kind::Refresh || kind == Kind::Path;}

  Lane & stream(Kind kind)
  {
    if (kind == Kind::Capture || kind == Kind::Video) {return media_;}
    if (is_path(kind) || kind == Kind::Frame) {return display_;}
    return results_;
  }

  /** Only replace display updates or desired state. Never evict an accepted one-shot event. */
  bool admit(Kind kind, std::uint64_t ticket, const Origin & origin)
  {
    if (kind == Kind::Frame) {
      prepare_frame(origin);
    } else if (is_path(kind)) {
      if (paths_ == kPathLimit) {
        auto & pending = display_.pending;
        pending.erase(std::find_if(pending.begin(), pending.end(),
          [](const Entry & e) {return is_path(e.kind);}));
        --paths_;
        ++superseded_;
      }
    } else if (kind == Kind::Video) {
      if (videos_ == kVideoLimit) {
        auto & pending = media_.pending;
        const auto old = std::find_if(pending.begin(), pending.end(),
          [](const Entry & e) {return e.kind == Kind::Video;});
        failure(kind, old->ticket, "replaced by newer recording state at capacity");
        pending.erase(old);
        --videos_;
      }
    } else if (kind == Kind::Capture) {
      if (captures_ == kCaptureDepth) {return failure(kind, ticket, "capture queue full");}
    } else {
      const auto reserved = kind == Kind::LandFinal ? 0 :
        (kind == Kind::Final ? kLandReserve : kTerminalReserve);
      if (results_.pending.size() + results_.sending >= kResultDepth - reserved) {
        return failure(kind, ticket, "result queue full");
      }
    }
    return true;
  }

  /** Keep the first and last pending transforms. Coalesce only consecutive equal origins. */
  void prepare_frame(const Origin & origin)
  {
    auto & pending = display_.pending;
    const auto frame = [](const Entry & e) {return e.kind == Kind::Frame;};
    if (frames_ > 1 && latest_origin_ == origin) {
      const auto last = std::find_if(pending.rbegin(), pending.rend(), frame);
      pending.erase(std::prev(last.base()));
      --frames_;
      ++superseded_;
    } else if (frames_ == kFrameLimit) {
      const auto first = std::find_if(pending.begin(), pending.end(), frame);
      const auto old = std::find_if(std::next(first), pending.end(), frame);
      failure(Kind::Frame, old->ticket, "replaced by newer origin at capacity");
      pending.erase(old);
      --frames_;
    }
    latest_origin_ = origin;
  }

  /** Producers hold flight locks: count, retain a bounded diagnostic and never write there. */
  bool failure(Kind kind, std::uint64_t ticket, const char * reason)
  {
    const auto count = ++failures_;
    const unsigned mask = 1u << static_cast<unsigned>(kind);
    if (!(reported_ & mask) || (count & (count - 1)) == 0) {
      reported_ |= mask;
      diagnostic_ = Failure{kind, ticket, count, reason};
      results_.ready.notify_one();
    }
    return false;
  }

  /** Best-effort stderr only from the worker. ControlStatus always carries the failure count. */
  static void report(const Failure & error)
  {
    pollfd output{STDERR_FILENO, POLLOUT, 0};
    if (::poll(&output, 1, 0) != 1 || output.revents != POLLOUT) {return;}
    constexpr const char * names[] = {
      "refresh", "path", "progress", "motion", "final", "capture", "video", "frame",
      "land", "land-progress"};
    char buffer[256];
    const int size = std::snprintf(buffer, sizeof(buffer),
      "Flight output failed: %s ticket=%llu count=%llu (%s)\n",
      names[static_cast<unsigned>(error.kind)], static_cast<unsigned long long>(error.ticket),
      static_cast<unsigned long long>(error.count), error.reason);
    if (size > 0 && static_cast<std::size_t>(size) < sizeof(buffer)) {
      const auto written = ::write(STDERR_FILENO, buffer, size);
      (void)written;
    }
  }

  /** Release all current capture fences on LAND or timeout, without removing any events. */
  void release_capture_order()
  {
    if (last_capture_ <= std::max(media_.completed, released_capture_)) {return;}
    released_capture_ = last_capture_;
    capture_ready_ = Clock::now();
    ++bypasses_;
    completed_.notify_all();
  }

  /** Keep each FIFO strict. Only cross-stream order may degrade under backpressure. */
  void await_predecessors(std::unique_lock<std::mutex> & lock, const Entry & item)
  {
    const auto ready = [&] {return item.capture <= std::max(media_.completed, released_capture_);};
    if (!ready() && !completed_.wait_until(lock, media_.started + kCaptureOrderLimit, ready)) {
      release_capture_order();
    }
    if (display_.completed < item.path) {
      // Only results can give a just-unblocked clear a handoff after the capture.
      const auto start = item.kind == Kind::Capture ?
        display_.started : std::max(display_.started, capture_ready_);
      const auto until = start + handoff_;
      if (Clock::now() < until) {
        completed_.wait_until(lock, until, [&] {return display_.completed >= item.path;});
      }
    }
  }

  /** Workers never touch flight state, and release the queue mutex throughout DDS and logging. */
  void run(Lane & lane)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;) {
      lane.ready.wait(lock, [&] {
          return closing_ || !lane.pending.empty() || (&lane == &results_ && diagnostic_);
        });
      if (&lane == &results_ && diagnostic_) {
        const auto error = *diagnostic_;
        diagnostic_.reset();
        lock.unlock();
        report(error);
        lock.lock();
        continue;
      }
      if (lane.pending.empty()) {return;}
      auto item = std::move(lane.pending.front());
      lane.pending.pop_front();
      if (is_path(item.kind)) {--paths_;}
      if (item.kind == Kind::Frame) {--frames_;}
      lane.sending = true;
      await_predecessors(lock, item);
      lock.unlock();
      bool failed = false;
      try {
        item.send();
      } catch (...) {
        failed = true;
      }
      lock.lock();
      if (failed) {failure(item.kind, item.ticket, "publisher exception");}
      if (item.kind == Kind::Capture) {
        --captures_;
        capture_ready_ = Clock::now();
      }
      if (item.kind == Kind::Video) {--videos_;}
      lane.completed = item.id;
      lane.sending = false;
      completed_.notify_all();
    }
  }

  const std::chrono::nanoseconds handoff_;
  std::mutex mutex_;
  std::once_flag stop_once_;
  std::condition_variable completed_;
  Lane media_, display_, results_;
  bool closing_{false};
  std::size_t paths_{0}, frames_{0}, videos_{0}, captures_{0};
  std::uint64_t last_capture_{0}, released_capture_{0}, last_refresh_{0}, last_path_{0};
  Clock::time_point capture_ready_{};
  Origin latest_origin_{};
  std::atomic<std::uint64_t> failures_{0}, superseded_{0}, bypasses_{0};
  unsigned reported_{0};
  std::optional<Failure> diagnostic_;
};
}  // namespace onboard_control
