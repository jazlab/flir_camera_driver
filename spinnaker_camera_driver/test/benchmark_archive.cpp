// Copyright 2026 The TableTop contributors. Licensed under Apache-2.0.
// Optional offline throughput probe. Six 1920x1200 8-bit BayerRGGB images,
// one per argument. No SDK, DDS or rig interaction. Does not simulate I/O.
#include <array>
#include <atomic>
#include <chrono>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <spinnaker_camera_driver/archive_frame.hpp>
#include <thread>

int main(int argc, char ** argv)
{
  constexpr unsigned int cameras = 6, cycles = 64;
  if (argc != cameras + 1) {
    std::cerr << "usage: benchmark_archive cam1.pgm ... cam6.pgm (BayerRGGB8)\n";
    return 2;
  }
  std::array<cv::Mat, cameras> samples;
  for (size_t i = 0; i < cameras; ++i) {
    samples[i] = cv::imread(argv[i + 1], cv::IMREAD_UNCHANGED);
    if (samples[i].type() != CV_8UC1 || samples[i].rows != 1200 || samples[i].cols != 1920) {
      std::cerr << "expected actual configured Bayer dimensions for " << argv[i + 1] << "\n";
      return 2;
    }
  }
  using Clock = std::chrono::steady_clock;
  std::array<uint64_t, cameras> bytes{};
  std::array<std::thread, cameras> workers;
  std::array<double, cameras> elapsed{};
  std::atomic<unsigned int> ready{0};
  std::atomic<bool> go{false};
  for (size_t i = 0; i < cameras; ++i) {
    workers[i] = std::thread([&, i] {
      const auto & sample = samples[i];
      auto run = [&](uint64_t frame_id) {
        spinnaker_camera_driver::Image im;
        im.pixelFormat_ = spinnaker_camera_driver::pixel_format::BayerRG8;
        im.frameId_ = frame_id;
        im.frameIdValid_ = true;
        if (!im.ownPixels(sample.data, sample.rows * sample.step, sample.cols, sample.rows, sample.step)) {
          throw std::runtime_error("fixture invalid");
        }
        std_msgs::msg::Header header;
        return spinnaker_camera_driver::encodeArchiveFrame(im, header, frame_id % 2 == 0, 80).data.size();
      };
      run(0);  // load codec before the timed interval
      ++ready;
      while (!go) { std::this_thread::yield(); }
      const auto start = Clock::now();
      for (uint64_t n = 0; n < cycles; ++n) {
        bytes[i] += run(n);
      }
      elapsed[i] = std::chrono::duration<double>(Clock::now() - start).count();
    });
  }
  while (ready != cameras) { std::this_thread::yield(); }
  const auto start = Clock::now();
  go = true;
  for (auto & worker : workers) { worker.join(); }
  const double seconds = std::chrono::duration<double>(Clock::now() - start).count();
  std::cout << "cameras=" << cameras << " frames_per_camera=" << cycles
            << " wall_s=" << seconds << " aggregate_fps=" << cameras * cycles / seconds
            << " opencv_threads=" << cv::getNumThreads() << "\n";
  for (size_t i = 0; i < cameras; ++i) {
    std::cout << argv[i + 1] << " fps=" << cycles / elapsed[i] << " bytes/frame=" << bytes[i] / cycles << "\n";
  }
}
