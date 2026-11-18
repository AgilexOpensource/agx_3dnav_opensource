// Copyright 2026 AgileX Robotics
#include <chrono>
#include <condition_variable>
#include <future>
#include <mutex>
#include <vector>
#include <gtest/gtest.h>
#include "latest_message_publisher.hpp"

TEST(LatestMessagePublisher, SlowVisualizationDoesNotBlockRealtimeSubmission)
{
  std::promise<void> started, resume;
  auto resume_future = resume.get_future().share();
  std::mutex mutex;
  std::condition_variable received;
  std::vector<int> messages;
  fast_lio::LatestMessagePublisher<int> publisher([&](const int &message) {
    if (message == 1) {
      started.set_value();
      resume_future.wait();
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      messages.push_back(message);
    }
    received.notify_one();
  });
  publisher.submit(std::make_shared<int>(1));
  const auto ready = started.get_future().wait_for(std::chrono::seconds(2));
  if (ready != std::future_status::ready) {
    resume.set_value();
    FAIL() << "Visualization worker did not start";
  }
  publisher.submit(std::make_shared<int>(2));
  publisher.submit(std::make_shared<int>(3));
  publisher.submit(std::make_shared<int>(4));
  resume.set_value();
  std::unique_lock<std::mutex> lock(mutex);
  ASSERT_TRUE(received.wait_for(lock, std::chrono::seconds(2), [&] {
    return messages.size() == 2;
  }));
  EXPECT_EQ(messages, (std::vector<int>{1, 4}));
}
