#include <gtest/gtest.h>

#include <chrono>
#include <future>
#include <memory>
#include <thread>
#include <vector>

#include "depth_debug_core/latest_frame_buffer.hpp"

namespace {
using depth_debug_core::LatestFrameBuffer;
using depth_debug_core::LatestFrameStats;
using namespace std::chrono_literals;

void expectConserved(const LatestFrameStats& stats) {
  EXPECT_EQ(stats.accepted, stats.taken + stats.overwritten +
                            stats.discarded_on_close + static_cast<uint64_t>(stats.pending));
}

TEST(LatestFrameBuffer, OverwritesOldPendingFramesAndTakesOnlyLatest) {
  LatestFrameBuffer<int> buffer;
  EXPECT_TRUE(buffer.publish(std::make_shared<const int>(1)));
  EXPECT_TRUE(buffer.publish(std::make_shared<const int>(2)));
  EXPECT_TRUE(buffer.publish(std::make_shared<const int>(3)));
  const auto frame = buffer.takeFor(0ms);
  ASSERT_TRUE(frame);
  EXPECT_EQ(*frame, 3);
  EXPECT_FALSE(buffer.takeFor(0ms));
  const auto stats = buffer.stats();
  EXPECT_EQ(stats.accepted, 3U);
  EXPECT_EQ(stats.taken, 1U);
  EXPECT_EQ(stats.overwritten, 2U);
  EXPECT_FALSE(stats.pending);
  EXPECT_FALSE(stats.closed);
  expectConserved(stats);
  buffer.close();
}

TEST(LatestFrameBuffer, TakenFrameRemainsAliveWhileNewFramesArrive) {
  LatestFrameBuffer<std::vector<int>> buffer;
  auto source = std::make_shared<const std::vector<int>>(std::initializer_list<int>{1, 2, 3});
  std::weak_ptr<const std::vector<int>> lifetime = source;
  buffer.publish(source);
  source.reset();
  auto held = buffer.takeFor(0ms);
  ASSERT_TRUE(held);
  buffer.publish(std::make_shared<const std::vector<int>>(std::initializer_list<int>{4, 5}));
  buffer.close();
  EXPECT_EQ(*held, (std::vector<int>{1, 2, 3}));
  EXPECT_FALSE(lifetime.expired());
  held.reset();
  EXPECT_TRUE(lifetime.expired());
}

TEST(LatestFrameBuffer, CloseDiscardsPendingWorkAndRejectsFuturePublications) {
  LatestFrameBuffer<int> buffer;
  buffer.publish(std::make_shared<const int>(1));
  buffer.close();
  buffer.close();
  EXPECT_FALSE(buffer.publish(std::make_shared<const int>(2)));
  EXPECT_FALSE(buffer.takeFor(1s));
  const auto stats = buffer.stats();
  EXPECT_EQ(stats.accepted, 1U);
  EXPECT_EQ(stats.taken, 0U);
  EXPECT_EQ(stats.discarded_on_close, 1U);
  EXPECT_FALSE(stats.pending);
  EXPECT_TRUE(stats.closed);
  expectConserved(stats);
}

TEST(LatestFrameBuffer, CloseWakesAllWaitingConsumers) {
  LatestFrameBuffer<int> buffer;
  std::promise<void> first_started, second_started;
  auto first = std::async(std::launch::async, [&] {
    first_started.set_value();
    return buffer.takeFor(2s);
  });
  auto second = std::async(std::launch::async, [&] {
    second_started.set_value();
    return buffer.takeFor(2s);
  });
  first_started.get_future().wait();
  second_started.get_future().wait();
  buffer.close();
  EXPECT_EQ(first.wait_for(1s), std::future_status::ready);
  EXPECT_EQ(second.wait_for(1s), std::future_status::ready);
  EXPECT_FALSE(first.get());
  EXPECT_FALSE(second.get());
  expectConserved(buffer.stats());
}

TEST(LatestFrameBuffer, PublishingWakesConsumerWithoutClosing) {
  LatestFrameBuffer<int> buffer;
  std::promise<void> started;
  auto consumer = std::async(std::launch::async, [&] {
    started.set_value();
    return buffer.takeFor(2s);
  });
  started.get_future().wait();
  buffer.publish(std::make_shared<const int>(42));
  EXPECT_EQ(consumer.wait_for(1s), std::future_status::ready);
  const auto frame = consumer.get();
  ASSERT_TRUE(frame);
  EXPECT_EQ(*frame, 42);
  EXPECT_FALSE(buffer.stats().closed);
  buffer.close();
}

TEST(LatestFrameBuffer, EmptyPollAndInvalidArgumentsDoNotChangeCounters) {
  LatestFrameBuffer<int> buffer;
  EXPECT_FALSE(buffer.takeFor(0ms));
  EXPECT_THROW(buffer.publish({}), std::invalid_argument);
  EXPECT_THROW(buffer.takeFor(-1ms), std::invalid_argument);
  const auto stats = buffer.stats();
  EXPECT_EQ(stats.accepted, 0U);
  EXPECT_EQ(stats.taken, 0U);
  expectConserved(stats);
  buffer.close();
}

TEST(LatestFrameBuffer, RejectsOversizedWaitsInsteadOfOverflowingDeadline) {
  LatestFrameBuffer<int> buffer;
  EXPECT_THROW(buffer.takeFor(std::chrono::milliseconds::max()), std::invalid_argument);
  EXPECT_THROW(buffer.takeFor(LatestFrameBuffer<int>::kMaxWait + 1ms), std::invalid_argument);
  EXPECT_EQ(buffer.stats().taken, 0U);
  EXPECT_FALSE(buffer.stats().closed);
  buffer.close();
  // Validate the inclusive upper boundary without actually waiting 24 hours.
  EXPECT_FALSE(buffer.takeFor(LatestFrameBuffer<int>::kMaxWait));
  expectConserved(buffer.stats());
}

TEST(LatestFrameBuffer, ConcurrentProducerConsumerPreserveOrderAndAccounting) {
  LatestFrameBuffer<int> buffer;
  std::vector<int> observed;
  std::promise<void> first_taken;
  auto first_ready = first_taken.get_future();
  std::thread consumer([&] {
    while (true) {
      const auto frame = buffer.takeFor(100ms);
      if (frame) {
        observed.push_back(*frame);
        if (observed.size() == 1) first_taken.set_value();
      } else if (buffer.stats().closed) {
        return;
      }
    }
  });
  buffer.publish(std::make_shared<const int>(0));
  EXPECT_EQ(first_ready.wait_for(1s), std::future_status::ready);
  for (int i = 1; i < 1000; ++i) {
    buffer.publish(std::make_shared<const int>(i));
  }
  buffer.close();
  consumer.join();
  for (std::size_t i = 1; i < observed.size(); ++i) {
    EXPECT_LT(observed[i - 1], observed[i]);
  }
  const auto stats = buffer.stats();
  EXPECT_GT(stats.taken, 0U);
  EXPECT_EQ(stats.accepted, 1000U);
  EXPECT_EQ(stats.taken, observed.size());
  EXPECT_FALSE(stats.pending);
  expectConserved(stats);
}

}  // namespace
