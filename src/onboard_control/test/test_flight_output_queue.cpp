/** @file test_flight_output_queue.cpp
 * @brief Deterministic DDS backpressure and shutdown scenarios without a ROS context.
 */
#include <gtest/gtest.h>

#include <future>
#include <stdexcept>
#include <vector>

#include "onboard_control/flight_output_queue.hpp"

namespace onboard_control
{
namespace
{
using namespace std::chrono_literals;
using Queue = FlightOutputQueue;
using Kind = Queue::Kind;

TEST(FlightOutputQueue, SaturationProtectsCapturesFinalResultsAndLatestStopInOrder)
{
  std::promise<void> started, resume;
  auto gate = resume.get_future();
  std::vector<std::size_t> offered, delivered;
  Queue queue(0ns);
  ASSERT_TRUE(queue.submit(Kind::Capture, 0, [&] {
      started.set_value();
      if (gate.wait_for(5s) != std::future_status::ready) {throw std::runtime_error("test gate");}
    }));
  ASSERT_EQ(started.get_future().wait_for(5s), std::future_status::ready);
  auto enqueue = [&](Kind kind, std::size_t ticket) {
      return queue.submit(kind, ticket, [&, ticket] {delivered.push_back(ticket);});
    };
  auto keep = [&](Kind kind, std::size_t ticket) {
      EXPECT_TRUE(enqueue(kind, ticket));
      offered.push_back(ticket);
    };
  // A stalled writer sees neither a timer backlog nor unbounded path snapshots.
  for (std::size_t i = 0; i < 5000; ++i) {EXPECT_TRUE(enqueue(Kind::Refresh, i));}
  for (std::size_t i = 0; i < 32; ++i) {EXPECT_TRUE(enqueue(Kind::Path, i));}
  keep(Kind::Progress, 32);
  for (std::size_t i = 0; i < Queue::kPathLimit; ++i) {keep(Kind::Path, 33 + i);}
  EXPECT_EQ(queue.superseded(), 5032u);
  auto frame = [&](std::size_t ticket, double z) {
      EXPECT_TRUE(queue.submit(Kind::Frame, ticket,
        [&, ticket] {delivered.push_back(ticket);}, {0., 0., z}));
    };
  frame(50, .05);
  offered.push_back(50);
  frame(51, .051);  // Only the ninth distinct origin can displace this intermediate frame.
  frame(52, .052);  // A one-shot change survives thousands of refreshes for another origin.
  offered.push_back(52);
  for (std::size_t i = 0; i < 5000; ++i) {frame(10'000 + i, .053);}
  offered.push_back(14'999);
  EXPECT_EQ(queue.superseded(), 5032u + 4999u);
  EXPECT_EQ(queue.failures(), 0u);
  for (std::size_t i = 3; i < Queue::kFrameLimit; ++i) {
    frame(60 + i, .06 + i * .001);
    offered.push_back(60 + i);
  }
  EXPECT_EQ(queue.failures(), 1u);
  for (std::size_t i = 1; i < Queue::kEvents - Queue::kReserve; ++i) {
    keep(Kind::Motion, 100 + i);
  }
  EXPECT_FALSE(enqueue(Kind::Motion, 901));
  EXPECT_FALSE(enqueue(Kind::Progress, 902));
  for (std::size_t i = 0; i < 256; ++i) {keep(Kind::Capture, 1000 + i);}
  for (std::size_t i = 0; i < 31; ++i) {keep(Kind::Final, 2000 + i);}
  EXPECT_FALSE(enqueue(Kind::Final, 2031));
  EXPECT_FALSE(enqueue(Kind::Capture, 2032));
  EXPECT_TRUE(enqueue(Kind::Video, 3000));  // START is replaced only at the hard limit.
  keep(Kind::Video, 3001);  // STOP
  EXPECT_EQ(queue.failures(), 6u);
  resume.set_value();
  queue.stop();
  EXPECT_EQ(queue.failures(), 6u);
  EXPECT_EQ(delivered.size(), Queue::kLimit);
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
