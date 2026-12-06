// Copyright 2026 The TableTop contributors. Licensed under Apache-2.0.
#include <stdexcept>
#include <utility>

#include <spinnaker_camera_driver/archive_worker_pool.hpp>

namespace spinnaker_camera_driver
{
namespace
{
EncodedArchiveFrame encode(const Image & image, int quality)
{
  EncodedArchiveFrame result;
  // Stamp and sync validity are added by the ordered camera publisher.
  result.frame = encodeArchiveFrame(image, std_msgs::msg::Header{}, false, quality, &result.timings);
  return result;
}
}  // namespace

ArchiveWorkerPool::ArchiveWorkerPool(size_t workers, Encoder encoder)
: encoder_(encoder ? std::move(encoder) : Encoder(encode))
{
  if (workers == 0 || workers > 8) {
    throw std::invalid_argument("archive worker count must be in [1, 8]");
  }
  workers_.reserve(workers);
  try {
    for (size_t n = 0; n < workers; ++n) {
      workers_.emplace_back(&ArchiveWorkerPool::run, this);
    }
  } catch (...) {
    shutdown();
    throw;
  }
}

ArchiveWorkerPool::~ArchiveWorkerPool() {shutdown();}

std::future<EncodedArchiveFrame> ArchiveWorkerPool::submit(const ImageConstPtr & image, int quality)
{
  Job work([this, image, quality]() {return encoder_(*image, quality);});
  auto result = work.get_future();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      throw std::runtime_error("archive worker pool is closed");
    }
    jobs_.push_back(std::move(work));
  }
  cv_.notify_one();
  return result;
}

void ArchiveWorkerPool::run()
{
  for (;;) {
    Job job;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this]() {return closed_ || !jobs_.empty();});
      if (jobs_.empty()) {return;}
      job = std::move(jobs_.front());
      jobs_.pop_front();
    }
    // packaged_task stores codec errors in the future; one bad frame does
    // not terminate the worker or prevent subsequent frames from publishing.
    job();
  }
}

void ArchiveWorkerPool::shutdown()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = true;
  }
  cv_.notify_all();
  for (auto & worker : workers_) {worker.join();}
}
}  // namespace spinnaker_camera_driver
