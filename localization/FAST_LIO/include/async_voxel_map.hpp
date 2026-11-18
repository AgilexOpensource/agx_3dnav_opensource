// Copyright 2026 AgileX Robotics
#pragma once
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include "incremental_voxel_map.hpp"

namespace fast_lio
{
// The worker owns the map. Every accepted mapping frame is processed in order;
// disk I/O and large-map serialization cannot hold up the LiDAR callback.
template <typename PointT>
class AsyncVoxelMap
{
public:
  using Cloud = pcl::PointCloud<PointT>;
  using Map = IncrementalVoxelMap<PointT>;

  AsyncVoxelMap() : worker_([this] { run(); }) {}
  ~AsyncVoxelMap()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopped_ = true;
    }
    condition_.notify_one();
    worker_.join();
  }

  void setVoxelSize(double size)
  {
    auto task = std::make_shared<std::packaged_task<void(Map &)>>(
      [size](Map &map) { map.setVoxelSize(size); });
    auto result = task->get_future();
    enqueue([task](Map &map) { (*task)(map); });
    result.get();
  }

  void insert(const Cloud &cloud)
  {
    // Copy only this small registration cloud, never the accumulated map.
    auto copy = std::make_shared<Cloud>(cloud);
    enqueue([copy](Map &map) { map.insert(*copy); });
  }

  std::size_t size() const { return size_.load(std::memory_order_relaxed); }

  template <typename Function>
  auto withCloud(Function function) -> std::future<decltype(function(std::declval<const Cloud &>()))>
  {
    using Result = decltype(function(std::declval<const Cloud &>()));
    auto task = std::make_shared<std::packaged_task<Result(Map &)>>(
      [function = std::move(function)](Map &map) { return function(map.cloud()); });
    auto result = task->get_future();
    enqueue([task](Map &map) { (*task)(map); });
    return result;
  }

private:
  void enqueue(std::function<void(Map &)> operation)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      operations_.push_back(std::move(operation));
    }
    condition_.notify_one();
  }

  void run()
  {
    while (true) {
      std::function<void(Map &)> operation;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [this] { return stopped_ || !operations_.empty(); });
        if (stopped_ && operations_.empty()) return;
        operation = std::move(operations_.front());
        operations_.pop_front();
      }
      operation(map_);
      size_.store(map_.cloud().size(), std::memory_order_relaxed);
    }
  }

  Map map_;
  std::atomic<std::size_t> size_{0};
  std::mutex mutex_;
  std::condition_variable condition_;
  std::deque<std::function<void(Map &)>> operations_;
  bool stopped_ = false;
  std::thread worker_;
};
}  // namespace fast_lio
