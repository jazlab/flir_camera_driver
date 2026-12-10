#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <ctime>

namespace spinnaker_camera_driver
{
struct StageSample
{
  uint64_t wall_us{0};
  uint64_t cpu_us{0};
  bool measured{false};
};

struct ArchiveTimings
{
  StageSample color, jpeg, ros;
};

class StageTimer
{
public:
  explicit StageTimer(StageSample * sample) : sample_(sample)
  {
    if (sample_) {
      wall_ = std::chrono::steady_clock::now();
      cpu_ = thread_cpu_ns();
    }
  }
  ~StageTimer()
  {
    if (sample_) {
      const auto cpu_end = thread_cpu_ns();
      sample_->cpu_us = cpu_ >= 0 && cpu_end >= cpu_ ?
        static_cast<uint64_t>(cpu_end - cpu_) / 1000 : 0;
      sample_->wall_us = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - wall_).count();
      sample_->measured = true;
    }
  }
  StageTimer(const StageTimer &) = delete;
  StageTimer & operator=(const StageTimer &) = delete;

private:
  static int64_t thread_cpu_ns()
  {
    struct timespec value {};
    return clock_gettime(CLOCK_THREAD_CPUTIME_ID, &value) == 0 ?
      static_cast<int64_t>(value.tv_sec) * 1000000000 + value.tv_nsec : -1;
  }
  StageSample * sample_;
  std::chrono::steady_clock::time_point wall_{};
  int64_t cpu_{-1};
};

struct StageTotals
{
  static constexpr uint64_t bucket_us = 250;
  std::array<uint64_t, 65> hist{};
  uint64_t frames{0}, wall_us{0}, cpu_us{0}, max_us{0};

  void add(const StageSample & sample)
  {
    if (!sample.measured) {return;}
    ++frames;
    wall_us += sample.wall_us;
    cpu_us += sample.cpu_us;
    max_us = std::max(max_us, sample.wall_us);
    ++hist[std::min<uint64_t>(hist.size() - 1, sample.wall_us / bucket_us)];
  }

  // Bucket upper bound; fall back to the measured maximum for overflow.
  uint64_t p95_us() const
  {
    if (!frames) {return 0;}
    const auto rank = frames - frames / 20;
    uint64_t seen = 0;
    for (std::size_t i = 0; i < hist.size() - 1; ++i) {
      seen += hist[i];
      if (seen >= rank) {return std::min(max_us, (i + 1) * bucket_us);}
    }
    return max_us;
  }
};
}  // namespace spinnaker_camera_driver
