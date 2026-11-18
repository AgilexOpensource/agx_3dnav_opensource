// Copyright 2026 AgileX Robotics
#pragma once
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

namespace fast_lio
{
// Large visualization messages must never block the scan-matching thread.
// At most one pending visualization frame is kept; SLAM scans use a separate
// synchronous path and are never passed through this queue.
template <typename Message>
class LatestMessagePublisher
{
public:
  using Ptr = std::shared_ptr<const Message>;
  explicit LatestMessagePublisher(std::function<void(const Message &)> publish)
  : publish_(std::move(publish)), worker_([this] { run(); }) {}

  ~LatestMessagePublisher()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopped_ = true;
    }
    condition_.notify_one();
    worker_.join();
  }

  void submit(Ptr message)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pending_ = std::move(message);
    }
    condition_.notify_one();
  }

private:
  void run()
  {
    while (true) {
      Ptr message;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [this] { return stopped_ || pending_; });
        if (stopped_) return;
        message = std::move(pending_);
      }
      publish_(*message);
    }
  }

  std::function<void(const Message &)> publish_;
  std::mutex mutex_;
  std::condition_variable condition_;
  Ptr pending_;
  bool stopped_ = false;
  std::thread worker_;
};
}  // namespace fast_lio
