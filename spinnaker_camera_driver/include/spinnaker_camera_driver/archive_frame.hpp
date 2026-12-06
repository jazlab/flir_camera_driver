// Copyright 2026 The TableTop contributors. Licensed under Apache-2.0.
#ifndef SPINNAKER_CAMERA_DRIVER__ARCHIVE_FRAME_HPP_
#define SPINNAKER_CAMERA_DRIVER__ARCHIVE_FRAME_HPP_

#include <flir_camera_msgs/msg/archive_frame.hpp>
#include <spinnaker_camera_driver/archive_timing.hpp>
#include <spinnaker_camera_driver/image.hpp>

namespace spinnaker_camera_driver
{
// The direct BGR codec uses a libjpeg-turbo extension. OpenCV remains available
// when the system libjpeg does not provide it.
bool reusableJpegAvailable() noexcept;

// Successful results always decode to color (BGR). Missing native metadata
// does not discard pixels; its validity bits are carried in the same record.
flir_camera_msgs::msg::ArchiveFrame encodeArchiveFrame(
  const Image & image, const std_msgs::msg::Header & header, bool synchronized, int quality,
  ArchiveTimings * timings = nullptr, bool reuse = false);
}  // namespace spinnaker_camera_driver
#endif  // SPINNAKER_CAMERA_DRIVER__ARCHIVE_FRAME_HPP_
