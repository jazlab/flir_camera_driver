// Copyright 2026 The TableTop contributors. Licensed under Apache-2.0.
#ifndef SPINNAKER_CAMERA_DRIVER__ARCHIVE_WORKER_POOL_HPP_
#define SPINNAKER_CAMERA_DRIVER__ARCHIVE_WORKER_POOL_HPP_

#include <condition_variable>
#include <deque>
#include <functional>
#include <future>
#include <mutex>
#include <thread>
#include <vector>

#include <spinnaker_camera_driver/archive_frame.hpp>

namespace spinnaker_camera_driver
{
struct EncodedArchiveFrame
{
  flir_camera_msgs::msg::ArchiveFrame frame;
  ArchiveTimings timings;
};

// One FIFO shared by the synchronized cameras. Camera owns admission and
// keeps each frame against its existing per-camera budget until publication.
// Workers never call ROS, the synchronizer, or any camera/SDK object.
class ArchiveWorkerPool
{
public:
  using Encoder = std::function<EncodedArchiveFrame(const Image &, int)>;
  explicit ArchiveWorkerPool(size_t workers, Encoder encoder = {});
  ~ArchiveWorkerPool();
  ArchiveWorkerPool(const ArchiveWorkerPool &) = delete;
  ArchiveWorkerPool & operator=(const ArchiveWorkerPool &) = delete;

  std::future<EncodedArchiveFrame> submit(const ImageConstPtr & image, int quality);

private:
  using Job = std::packaged_task<EncodedArchiveFrame()>;
  void run();
  void shutdown();

  const Encoder encoder_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Job> jobs_;
  std::vector<std::thread> workers_;
  bool closed_{false};
};
}  // namespace spinnaker_camera_driver
#endif  // SPINNAKER_CAMERA_DRIVER__ARCHIVE_WORKER_POOL_HPP_
