// Copyright 2026 The TableTop contributors. Licensed under Apache-2.0.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <opencv2/imgcodecs.hpp>
#include <spinnaker_camera_driver/archive_frame.hpp>

namespace scd = spinnaker_camera_driver;

TEST(ArchiveFrame, reusableCodecMatchesOptionalSixCameraSamples)
{
  const auto * root = std::getenv("FLIR_REAL_RAW_SAMPLES");
  if (!scd::reusableJpegAvailable() || !root || !*root) {
    GTEST_SKIP() << "Requires libjpeg-turbo and FLIR_REAL_RAW_SAMPLES";
  }
  const std::string cameras[] = {"left_front_top", "left_back_top", "left_bottom",
    "right_front_top", "right_back_top", "right_bottom"};
  const std_msgs::msg::Header header;
  for (const auto & camera : cameras) {
    for (int i = 0; i < 24; ++i) {
      SCOPED_TRACE(camera + ":" + std::to_string(i));
      const auto name = std::string(root) + "/" + camera + "_cam." +
        (i < 10 ? "0" : "") + std::to_string(i) + ".pgm";
      const auto raw = cv::imread(name, cv::IMREAD_GRAYSCALE);
      ASSERT_EQ(raw.cols, 1920);
      ASSERT_EQ(raw.rows, 1200);
      scd::Image im;
      im.pixelFormat_ = scd::pixel_format::BayerRG8;
      im.frameId_ = 30 + i;
      im.imageTime_ = 90000 + i;
      im.frameIdValid_ = im.cameraTimeValid_ = im.lineStatusValid_ = true;
      im.exposureEndLineStatus = i % 2 == 0 ? 8 : 0;
      ASSERT_TRUE(im.ownPixels(raw.data, raw.rows * raw.step, raw.cols, raw.rows, raw.step));
      const auto original = scd::encodeArchiveFrame(im, header, true, 80);
      EXPECT_EQ(original, scd::encodeArchiveFrame(im, header, true, 80, nullptr, true));
    }
  }
}

TEST(ArchiveFrame, reusableCodecPreservesOwnershipAndRecoversAfterFatalError)
{
  if (!scd::reusableJpegAvailable()) {GTEST_SKIP() << "Requires libjpeg-turbo";}
  scd::Image good, bad;
  good.pixelFormat_ = bad.pixelFormat_ = scd::pixel_format::BGR8;
  const std::vector<uint8_t> red(90 * 50 * 3, 70);
  const std::vector<uint8_t> too_wide(70000 * 3, 20);
  ASSERT_TRUE(good.ownPixels(red.data(), red.size(), 90, 50, 90 * 3));
  ASSERT_TRUE(bad.ownPixels(too_wide.data(), too_wide.size(), 70000, 1, 70000 * 3));
  const std_msgs::msg::Header header;
  const auto reference = scd::encodeArchiveFrame(good, header, true, 80);
  const auto retained = scd::encodeArchiveFrame(good, header, true, 80, nullptr, true);
  EXPECT_EQ(retained, reference);
  EXPECT_THROW(scd::encodeArchiveFrame(bad, header, true, 80, nullptr, true), std::runtime_error);
  const std::vector<uint8_t> different(48 * 30 * 3, 210);
  ASSERT_TRUE(good.ownPixels(different.data(), different.size(), 48, 30, 48 * 3));
  const auto next = scd::encodeArchiveFrame(good, header, false, 73, nullptr, true);
  EXPECT_EQ(next, scd::encodeArchiveFrame(good, header, false, 73));
  EXPECT_NE(next.data, retained.data);
  EXPECT_EQ(retained, reference);
}

TEST(ArchiveFrame, reusedSdkBufferKeepsFirstExposureAndBothPathsHaveIdenticalColor)
{
  constexpr int w = 40, h = 32, stride = w + 8;
  // BayerRGGB with a known red target and row padding; fake SDK appends chunks.
  std::vector<uint8_t> sdk(stride * h + 32, 33);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      sdk[y * stride + x] = y % 2 == 0 && x % 2 == 0 ? 240 : 16;
    }
  }
  scd::Image im;
  im.frameId_ = 42;
  im.frameIdValid_ = true;
  im.cameraTimeValid_ = true;
  im.lineStatusValid_ = true;
  im.imageTime_ = 12345;
  im.time_ = 987654;
  im.exposureEndLineStatus = 8;
  im.exposureTime_ = 999;
  im.pixelFormat_ = scd::pixel_format::BayerRG8;
  ASSERT_TRUE(im.ownPixels(sdk.data(), sdk.size(), w, h, stride));
  EXPECT_EQ(im.pixels_.size(), stride * h);
  std::fill(sdk.begin(), sdk.end(), 0);  // callback ends; SDK immediately reuses buffer
  std_msgs::msg::Header header;
  header.frame_id = "camera";
  header.stamp.sec = 100;
  auto matched = scd::encodeArchiveFrame(im, header, true, 80);
  auto unmatched = scd::encodeArchiveFrame(im, header, false, 80);
  EXPECT_TRUE(matched.synchronized_timestamp_valid);
  EXPECT_FALSE(unmatched.synchronized_timestamp_valid);
  EXPECT_EQ(matched.data, unmatched.data);
  EXPECT_EQ(matched.format, unmatched.format);
  EXPECT_EQ(unmatched.camera_frame_id, 42u);
  EXPECT_EQ(unmatched.camera_time, 12345u);
  EXPECT_EQ(unmatched.host_arrival_time, 987654u);
  EXPECT_EQ(unmatched.line_status, 8);
  EXPECT_EQ(unmatched.exposure_time, 999u);
  const auto decoded = cv::imdecode(unmatched.data, cv::IMREAD_UNCHANGED);
  ASSERT_EQ(decoded.type(), CV_8UC3);
  ASSERT_EQ(decoded.rows, h);
  ASSERT_EQ(decoded.cols, w);
  const auto pixel = decoded.at<cv::Vec3b>(h / 2, w / 2);
  EXPECT_GT(pixel[2], 190);
  EXPECT_LT(pixel[0], 40);
  EXPECT_LT(pixel[1], 40);
  // Two exposures are not interchangeable, even with identical ROS stamps.
  scd::Image next;
  next.frameId_ = 43;
  next.frameIdValid_ = true;
  next.pixelFormat_ = im.pixelFormat_;
  ASSERT_TRUE(next.ownPixels(sdk.data(), sdk.size(), w, h, stride));
  auto second = scd::encodeArchiveFrame(next, header, true, 80);
  EXPECT_EQ(second.header.stamp, matched.header.stamp);
  EXPECT_NE(second.camera_frame_id, matched.camera_frame_id);
  EXPECT_NE(second.data, matched.data);
  EXPECT_FALSE(second.camera_time_valid);
  EXPECT_FALSE(second.line_status_valid);
}

TEST(ArchiveFrame, refusesTruncatedOrUnrepresentablePayload)
{
  const uint8_t byte = 0;
  scd::Image im;
  EXPECT_FALSE(im.ownPixels(nullptr, 100, 10, 10, 10));
  EXPECT_FALSE(im.ownPixels(&byte, 1, 2, 1, 1));
  EXPECT_FALSE(im.ownPixels(&byte, 1, 1, std::numeric_limits<size_t>::max(), 2));
  EXPECT_FALSE(im.ownPixels(&byte, 1, 1, 1, 0));
  EXPECT_TRUE(im.ownPixels(&byte, 1, 1, 1, 1));
  im.pixelFormat_ = scd::pixel_format::BGR8;
  const std_msgs::msg::Header header;
  EXPECT_THROW(scd::encodeArchiveFrame(im, header, false, 80), std::invalid_argument);
  im.pixelFormat_ = scd::pixel_format::Mono8;
  EXPECT_THROW(scd::encodeArchiveFrame(im, header, false, 80), std::invalid_argument);
}
TEST(ArchiveStageTiming, AggregatesOnlyMeasuredStages)
{
  spinnaker_camera_driver::StageTotals totals;
  totals.add({12000, 12000, false});
  for (int i = 0; i < 95; ++i) {
    totals.add({2111, 1900, true});
  }
  for (int i = 0; i < 5; ++i) {
    totals.add({13000, 6500, true});
  }
  EXPECT_EQ(totals.frames, 100u);
  EXPECT_EQ(totals.wall_us, 95u * 2111u + 65000u);
  EXPECT_EQ(totals.cpu_us, 95u * 1900u + 32500u);
  EXPECT_EQ(totals.p95_us(), 2250u);
  EXPECT_EQ(totals.max_us, 13000u);
}
