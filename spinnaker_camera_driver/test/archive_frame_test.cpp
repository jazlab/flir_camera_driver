// Copyright 2026 The TableTop contributors. Licensed under Apache-2.0.
#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <opencv2/imgcodecs.hpp>
#include <spinnaker_camera_driver/archive_frame.hpp>

namespace scd = spinnaker_camera_driver;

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
