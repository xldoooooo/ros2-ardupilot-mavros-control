/** @file line_worker.cpp
 * @brief Local socketpair supervisor. Process creation, JSON and reaping stay off the control thread.
 */
#include "onboard_control/line_worker.hpp"

#include <cerrno>
#include <chrono>
#include <csignal>
#include <poll.h>
#include <spawn.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <nlohmann/json.hpp>

extern char ** environ;

namespace onboard_control::line
{
namespace
{
using Json = nlohmann::json;
using namespace std::chrono_literals;

Json xy(const Vec2 & value) {return {value.x(), value.y()};}

/** Send the frozen raw geometry only, never a signed offset from a previous segment. */
std::string encode(const Input & in, const std::optional<Geometry> & seed)
{
  const auto & b = in.basis;
  const auto & q = in.attitude;
  Json payload{{"task", in.task}, {"segment", in.segment}, {"generation", in.generation},
    {"now_ns", in.now_ns}, {"raw_ns", in.raw_ns}, {"raw_arrival_ns", in.raw_arrival_ns},
    {"session", b.session},
    {"revision", b.revision}, {"known", b.known}, {"corrected", b.corrected},
    {"origin", {b.origin.x(), b.origin.y(), b.origin.z()}},
    {"translation", xy(b.translation)}, {"yaw", b.yaw}, {"ground_z", in.ground_z},
    {"start", xy(in.start)}, {"goal", xy(in.goal)},
    {"raw", {in.raw.x(), in.raw.y(), in.raw.z()}}, {"xyzw", {q.x(), q.y(), q.z(), q.w()}}};
  if (seed) {
    payload["seed"] = {{"point", xy(seed->point)}, {"direction", xy(seed->direction)},
      {"observed_at", xy(seed->observed_at)}, {"position_quality", seed->position_quality},
      {"direction_quality", seed->direction_quality}, {"span", seed->span},
      {"sigma_rad", seed->sigma_rad}, {"stamp_ns", seed->stamp_ns}};
    if (seed->anchor) {
      payload["seed"]["anchor"] = {{"point", xy(seed->anchor->point)},
        {"direction", xy(seed->anchor->direction)}};
    }
  }
  return payload.dump();
}

/** Decode bounded, local observations. The consumer independently checks identity, time and scale. */
Observation decode(const Json & body)
{
  Observation result{body.at("task"), body.at("segment"), body.at("generation"),
    body.at("revision"), body.at("session"), body.at("reason"), body.at("stamp_ns"), {}};
  result.unresolved = body.value("unresolved", false);
  if (body.contains("geometry")) {
    const auto & g = body.at("geometry");
    const auto point = [](const Json & value) -> Vec2 {return {value.at(0).get<double>(), value.at(1).get<double>()};};
    result.geometry = Geometry{point(g.at("point")), point(g.at("direction")),
      point(g.at("observed_at")), g.at("position_quality"), g.at("direction_quality"),
      g.at("span"), g.at("sigma_rad"), g.at("stamp_ns")};
    result.geometry->tape_width_m = g.value("tape_width_m", result.geometry->tape_width_m);
    if (g.contains("anchor")) {
      const auto & anchor = g.at("anchor");
      result.geometry->anchor = Anchor{point(anchor.at("point")), point(anchor.at("direction"))};
    }
  }
  return result;
}

/** The child owns the camera directly. Only its socket is inherited, on stdin. */
int launch(const std::string & path, pid_t & pid)
{
  int pair[2];
  if (::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, pair) != 0) {return -1;}
  // Bound the kernel queues too. A blocked reader must not accumulate seconds of odometry.
  const int bytes = 8192;
  for (int fd : pair) {::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &bytes, sizeof(bytes));}
  posix_spawn_file_actions_t actions;
  int error = posix_spawn_file_actions_init(&actions);
  if (!error) {
    error = posix_spawn_file_actions_adddup2(&actions, pair[1], STDIN_FILENO);
    if (!error) {error = posix_spawn_file_actions_addclosefrom_np(&actions, 3);}
    char * args[] = {const_cast<char *>(path.c_str()), nullptr};
    if (!error) {error = posix_spawn(&pid, path.c_str(), &actions, nullptr, args, environ);}
    posix_spawn_file_actions_destroy(&actions);
  }
  ::close(pair[1]);
  if (error) {::close(pair[0]); pid = -1; return -1;}
  return pair[0];
}

/** EOF normally closes capture. Reap even a stalled decoder before declaring Tag handoff safe. */
void retire(int & fd, pid_t & pid)
{
  if (fd >= 0) {::close(fd); fd = -1;}
  if (pid <= 0) {return;}
  for (int attempt = 0; attempt < 60; ++attempt) {
    const auto result = ::waitpid(pid, nullptr, WNOHANG);
    if (result == pid || (result < 0 && errno == ECHILD)) {pid = -1; return;}
    if (attempt == 30) {::kill(pid, SIGTERM);}
    std::this_thread::sleep_for(10ms);
  }
  ::kill(pid, SIGKILL);
  while (::waitpid(pid, nullptr, 0) < 0 && errno == EINTR) {}
  pid = -1;
}
}  // namespace

Worker::~Worker()
{
  finish_ = true;
  notify();
  if (thread_.joinable()) {thread_.join();}
  if (wake_ >= 0) {::close(wake_);}
}

/** A configured, unselected module only sleeps on an eventfd; no child, camera or timer. */
void Worker::configure(const std::string & executable, bool allow_prime)
{
  if (executable.empty() || executable.front() != '/') {detail_ = "未配置巡线视觉进程"; return;}
  executable_ = executable;
  allow_prime_ = allow_prime;
  wake_ = ::eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
  if (wake_ >= 0) {
    try {
      thread_ = std::thread(&Worker::supervise, this);
      return;
    } catch (const std::system_error &) {
      ::close(wake_);
      wake_ = -1;
    }
  }
  detail_ = "巡线通信线程不可用";
}

void Worker::notify() const
{
  if (wake_ < 0) {return;}
  const std::uint64_t value = 1;
  while (::write(wake_, &value, sizeof(value)) < 0 && errno == EINTR) {}
}

void Worker::prime()
{
  // Only the bundled worker implements the activation gate. Never prime custom programs.
  if (!allow_prime_ || wake_ < 0 || requested_ % 2 != 0) {return;}
  ++requested_;
  detail_ = "预加载巡线视觉，未请求相机";
  notify();
}

void Worker::release()
{
  if (requested_ % 2 != 0) {
    ++requested_;
    notify();
    detail_ = "释放巡线相机";
  }
}

std::optional<Observation> Worker::exchange(
  const Input & in, const std::optional<Geometry> & seed)
{
  if (wake_ < 0) {return {};}
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock) {++skipped_; return {};}
  if (requested_ % 2 == 0) {
    ++requested_;
    detail_ = "等待巡线视觉进程";
  }
  const bool alive = failed_ != requested_;
  if (alive) {
    if (outgoing_) {++skipped_;}
    outgoing_ = in;
    seed_ = seed;
    outgoing_epoch_ = requested_;
  }
  std::optional<Observation> result;
  if (incoming_epoch_ == requested_) {
    detail_ = status_;
    result.swap(incoming_);
    received_ns_ = arrival_ns_;
  }
  lock.unlock();
  if (alive) {notify();}
  return result;
}

void Worker::supervise()
{
  int fd = -1;
  pid_t pid = -1;
  std::uint64_t epoch = 0;
  std::string error;
  const auto report = [&](const std::string & status, std::optional<Observation> result = {}) {
      const auto now = std::chrono::system_clock::now().time_since_epoch();
      std::lock_guard<std::mutex> lock(mutex_);
      if (incoming_ && incoming_epoch_ == epoch) {++skipped_;}
      incoming_epoch_ = epoch;
      status_ = status;
      incoming_ = std::move(result);
      arrival_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
    };
  while (!finish_) {
    pollfd events[] = {{wake_, POLLIN, 0}, {fd, POLLIN, 0}};
    if (::poll(events, 2, -1) < 0) {
      if (errno == EINTR) {continue;}
      break;
    }
    if (events[0].revents & POLLIN) {
      std::uint64_t count;
      if (::read(wake_, &count, sizeof(count)) < 0 && errno == EINTR) {continue;}
    }
    if (finish_) {break;}
    const auto request = requested_.load();
    if (request != epoch) {
      retire(fd, pid);
      epoch = request;
      if (epoch % 2 == 0) {stopped_ = epoch; continue;}
      if (requested_ != epoch || finish_) {continue;}
      fd = launch(executable_, pid);
      error.clear();
      if (fd < 0) {failed_ = epoch;}
      report(fd < 0 ? "巡线视觉模块未安装或启动失败" : "等待相机");
      events[1].revents = 0;
    }
    if (epoch % 2 == 0) {continue;}
    std::optional<Input> input;
    std::optional<Geometry> seed;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (outgoing_epoch_ == epoch) {input.swap(outgoing_); seed = seed_;}
    }
    if (fd < 0) {continue;}
    try {
      bool closed = events[1].revents & (POLLHUP | POLLERR | POLLNVAL);
      if (events[1].revents & POLLIN) {
        char buffer[4096];
        const auto size = ::recv(fd, buffer, sizeof(buffer), MSG_DONTWAIT | MSG_TRUNC);
        if (size == 0) {closed = true;}
        if (size > 0 && size <= static_cast<ssize_t>(sizeof(buffer))) {
          auto body = Json::parse(buffer, buffer + size);
          if (body.contains("status")) {
            error = body.at("status").get<std::string>();
            report(error);
          } else {
            error.clear();
            report("相机已就绪", decode(body));
          }
        }
      }
      if (closed) {
        failed_ = epoch;
        retire(fd, pid);
        report(error.empty() ? "巡线视觉进程退出" : error);
        continue;
      }
      if (input) {
        const auto packet = encode(*input, seed);
        if (::send(fd, packet.data(), packet.size(), MSG_DONTWAIT | MSG_NOSIGNAL) < 0) {++skipped_;}
      }
    } catch (const Json::exception &) {
      report("巡线视觉结果格式错误");
    }
  }
  retire(fd, pid);
}
}  // namespace onboard_control::line
