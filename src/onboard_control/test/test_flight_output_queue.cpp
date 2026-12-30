/** @file test_flight_output_queue.cpp
 * @brief Deterministic DDS backpressure and shutdown scenarios without a ROS context.
 */
#include <gtest/gtest.h>

#include <cerrno>
#include <future>
#include <mutex>
#include <stdexcept>
#include <vector>

#include <fcntl.h>
#include <unistd.h>

#include "onboard_control/flight_output_queue.hpp"

namespace onboard_control
{
namespace
{
using namespace std::chrono_literals;
using Queue = FlightOutputQueue;
using Kind = Queue::Kind;

TEST(FlightOutputQueue, PriorRefreshCannotInterposeBetweenCaptureAndPathClear)
{
  std::promise<void> started, captured;
  auto capture = captured.get_future();
  std::mutex mutex;
  std::vector<char> trace;
  auto record = [&](char event) {
      std::lock_guard<std::mutex> lock(mutex);
      trace.push_back(event);
    };
  Queue queue(500ms);
  ASSERT_TRUE(queue.submit(Kind::Refresh, 0, [&] {
      started.set_value();
      // Keep the old preview in flight briefly, well inside the test handoff.
      capture.wait_for(50ms);
      record('R');
    }));
  ASSERT_EQ(started.get_future().wait_for(5s), std::future_status::ready);
  ASSERT_TRUE(queue.submit(Kind::Capture, 1, [&] {record('C'); captured.set_value();}));
  ASSERT_TRUE(queue.submit(Kind::Path, 1, [&] {record('P');}));
  ASSERT_TRUE(queue.submit(Kind::Final, 1, [&] {record('F');}));
  queue.stop();
  EXPECT_EQ(trace, (std::vector<char>{'R', 'C', 'P', 'F'}));
  EXPECT_EQ(queue.failures(), 0u);
}

TEST(FlightOutputQueue, StalledRefreshDoesNotStrandCaptureOrLand)
{
  std::promise<void> started, resume, captured, landed;
  auto gate = resume.get_future();
  Queue queue(3ms);
  ASSERT_TRUE(queue.submit(Kind::Refresh, 0, [&] {
      started.set_value();
      if (gate.wait_for(5s) != std::future_status::ready) {throw std::runtime_error("test gate");}
    }));
  ASSERT_EQ(started.get_future().wait_for(5s), std::future_status::ready);
  ASSERT_TRUE(queue.submit(Kind::Capture, 1, [&] {captured.set_value();}));
  EXPECT_EQ(captured.get_future().wait_for(200ms), std::future_status::ready);
  ASSERT_TRUE(queue.submit(Kind::Path, 1, [] {}));
  ASSERT_TRUE(queue.submit(Kind::LandFinal, 2, [&] {landed.set_value();}));
  EXPECT_EQ(landed.get_future().wait_for(200ms), std::future_status::ready);
  resume.set_value();
  queue.stop();
  EXPECT_EQ(queue.failures(), 0u);
}

TEST(FlightOutputQueue, FullDiagnosticPipeCannotSuspendAdmission)
{
  std::promise<void> started, resume;
  auto gate = resume.get_future();
  Queue queue(0ns);
  ASSERT_TRUE(queue.submit(Kind::Final, 0, [&] {
      started.set_value();
      if (gate.wait_for(5s) != std::future_status::ready) {throw std::runtime_error("test gate");}
    }));
  ASSERT_EQ(started.get_future().wait_for(5s), std::future_status::ready);
  int pipe[2];
  ASSERT_EQ(::pipe2(pipe, O_CLOEXEC | O_NONBLOCK), 0);
  char block[4096]{};
  while (::write(pipe[1], block, sizeof(block)) > 0) {}
  ASSERT_EQ(errno, EAGAIN);
  ASSERT_EQ(::fcntl(pipe[1], F_SETFL, 0), 0);
  const auto saved = ::dup(STDERR_FILENO);
  ASSERT_GE(saved, 0);
  ASSERT_EQ(::dup2(pipe[1], STDERR_FILENO), STDERR_FILENO);
  auto submit = std::async(std::launch::async, [&] {
      for (std::size_t i = 1; i <= Queue::kResultDepth * 2; ++i) {
        if (!queue.submit(Kind::Final, i, [] {})) {return true;}
      }
      return false;
    });
  const auto state = submit.wait_for(200ms);
  // Release even a regressing writer before checking anything through gtest's stderr.
  while (::read(pipe[0], block, sizeof(block)) > 0) {}
  const bool refused = submit.get();
  const auto restored = ::dup2(saved, STDERR_FILENO);
  ::close(saved);
  ::close(pipe[0]);
  ::close(pipe[1]);
  resume.set_value();
  queue.stop();
  EXPECT_EQ(restored, STDERR_FILENO);
  EXPECT_EQ(state, std::future_status::ready);
  EXPECT_TRUE(refused);
  EXPECT_EQ(queue.failures(), 1u);
}

TEST(FlightOutputQueue, SaturationProtectsCapturesFinalResultsAndLatestStopInOrder)
{
  std::array<std::promise<void>, 3> started;
  std::promise<void> resume;
  auto gate = resume.get_future().share();
  std::array<std::vector<std::size_t>, 3> offered, delivered;
  Queue queue(0ns);
  // Block each stream separately. Active sends consume result and media capacity too.
  const Kind blockers[] = {Kind::Progress, Kind::Video, Kind::Frame};
  for (std::size_t i = 0; i < started.size(); ++i) {
    ASSERT_TRUE(queue.submit(blockers[i], 0, [&, i] {
        started[i].set_value();
        if (gate.wait_for(5s) != std::future_status::ready) {throw std::runtime_error("test gate");}
      }));
    ASSERT_EQ(started[i].get_future().wait_for(5s), std::future_status::ready);
  }
  auto lane = [](Kind kind) {
      if (kind == Kind::Capture || kind == Kind::Video) {return 1;}
      if (kind == Kind::Refresh || kind == Kind::Frame || kind == Kind::Path) {return 2;}
      return 0;
    };
  auto enqueue = [&](Kind kind, std::size_t ticket) {
      return queue.submit(kind, ticket, [&, ticket, kind] {delivered[lane(kind)].push_back(ticket);});
    };
  auto keep = [&](Kind kind, std::size_t ticket) {
      EXPECT_TRUE(enqueue(kind, ticket));
      offered[lane(kind)].push_back(ticket);
    };
  // A stalled writer sees neither a timer backlog nor unbounded path snapshots.
  for (std::size_t i = 0; i < 5000; ++i) {EXPECT_TRUE(enqueue(Kind::Refresh, i));}
  for (std::size_t i = 0; i < 32; ++i) {EXPECT_TRUE(enqueue(Kind::Path, i));}
  keep(Kind::Progress, 32);
  for (std::size_t i = 0; i < Queue::kPathLimit; ++i) {keep(Kind::Path, 33 + i);}
  EXPECT_EQ(queue.superseded(), 5032u);
  auto frame = [&](std::size_t ticket, double z) {
      EXPECT_TRUE(queue.submit(Kind::Frame, ticket,
        [&, ticket] {delivered[2].push_back(ticket);}, {0., 0., z}));
    };
  frame(50, .05);
  offered[2].push_back(50);
  frame(51, .051);  // Only the ninth distinct origin can displace this intermediate frame.
  frame(52, .052);  // A one-shot change survives thousands of refreshes for another origin.
  offered[2].push_back(52);
  for (std::size_t i = 0; i < 5000; ++i) {frame(10'000 + i, .053);}
  offered[2].push_back(14'999);
  EXPECT_EQ(queue.superseded(), 5032u + 4999u);
  EXPECT_EQ(queue.failures(), 0u);
  for (std::size_t i = 3; i < Queue::kFrameLimit; ++i) {
    frame(60 + i, .06 + i * .001);
    offered[2].push_back(60 + i);
  }
  EXPECT_EQ(queue.failures(), 1u);
  for (std::size_t i = 2; i < Queue::kResultDepth - Queue::kTerminalReserve; ++i) {
    keep(Kind::Motion, 100 + i);
  }
  EXPECT_FALSE(enqueue(Kind::Motion, 901));
  EXPECT_FALSE(enqueue(Kind::Progress, 902));
  for (std::size_t i = 0; i < Queue::kTerminalReserve - Queue::kLandReserve; ++i) {
    keep(Kind::Final, 2000 + i);
  }
  EXPECT_FALSE(enqueue(Kind::Final, 2031));
  for (std::size_t i = 0; i < Queue::kLandReserve; ++i) {keep(Kind::LandFinal, 2100 + i);}
  EXPECT_FALSE(enqueue(Kind::LandFinal, 2200));
  for (std::size_t i = 0; i < Queue::kCaptureDepth; ++i) {keep(Kind::Capture, 1000 + i);}
  EXPECT_FALSE(enqueue(Kind::Capture, 2032));
  EXPECT_TRUE(enqueue(Kind::Video, 3000));  // START is replaced only at the hard limit.
  for (std::size_t i = 1; i < Queue::kVideoLimit - 1; ++i) {keep(Kind::Video, 3000 + i);}
  keep(Kind::Video, 4000);  // STOP
  EXPECT_EQ(queue.failures(), 7u);
  resume.set_value();
  queue.stop();
  EXPECT_EQ(queue.failures(), 7u);
  EXPECT_EQ(delivered[0].size() + 1, Queue::kResultDepth);
  EXPECT_EQ(delivered[1].size() + 1, Queue::kCaptureDepth + Queue::kVideoLimit);
  EXPECT_EQ(delivered[2].size(), Queue::kPathLimit + Queue::kFrameLimit);
  EXPECT_EQ(delivered, offered);
}

TEST(FlightOutputQueue, PublisherFailureDoesNotStrandFollowingTicketsOrShutdown)
{
  std::vector<int> trace;
  {
    Queue queue(0ns);
    EXPECT_TRUE(queue.submit(Kind::Progress, 1, [] {throw std::runtime_error("send failed");}));
    EXPECT_TRUE(queue.submit(Kind::Final, 2, [&] {trace.push_back(2);}));
    queue.stop();
    queue.stop();
    EXPECT_EQ(queue.failures(), 1u);
    EXPECT_FALSE(queue.submit(Kind::Final, 3, [&] {trace.push_back(3);}));
    EXPECT_EQ(queue.failures(), 2u);
  }
  {
    Queue queue(0ns);
    EXPECT_TRUE(queue.submit(Kind::Capture, 4, [&] {trace.push_back(4);}));
    EXPECT_TRUE(queue.submit(Kind::Final, 5, [&] {trace.push_back(5);}));
  }
  EXPECT_EQ(trace, (std::vector<int>{2, 4, 5}));
}
}  // namespace
}  // namespace onboard_control
