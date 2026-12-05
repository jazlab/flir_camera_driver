// Copyright 2026 The TableTop contributors. Licensed under Apache-2.0.
#include <limits>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <spinnaker_camera_driver/archive_frame.hpp>
#include <stdexcept>

namespace spinnaker_camera_driver
{
flir_camera_msgs::msg::ArchiveFrame encodeArchiveFrame(
  const Image & im, const std_msgs::msg::Header & header, bool synchronized, int quality)
{
  using namespace pixel_format;
  int channels = 1, convert = -1;
  switch (im.pixelFormat_) {
    case BayerRG8: convert = cv::COLOR_BayerRGGB2BGR; break;
    case BayerGR8: convert = cv::COLOR_BayerGRBG2BGR; break;
    case BayerGB8: convert = cv::COLOR_BayerGBRG2BGR; break;
    case BayerBG8: convert = cv::COLOR_BayerBGGR2BGR; break;
    case RGB8:
    case RGB8Packed: channels = 3; convert = cv::COLOR_RGB2BGR; break;
    case BGR8: channels = 3; break;
    case BGRa8: channels = 4; convert = cv::COLOR_BGRA2BGR; break;
    default: throw std::invalid_argument("unsupported color archive pixel format");
  }
  const auto max_dim = static_cast<size_t>(std::numeric_limits<int>::max());
  if (!im.width_ || !im.height_ || im.width_ > max_dim || im.height_ > max_dim ||
      im.stride_ / channels < im.width_ || im.height_ > im.pixels_.size() / im.stride_) {
    throw std::invalid_argument("invalid archive pixel extent");
  }
  // OpenCV lacks a const external-buffer constructor; cvtColor and imencode
  // treat this view as an InputArray. Never modify or retain it.
  const cv::Mat src(static_cast<int>(im.height_), static_cast<int>(im.width_),
                    CV_8UC(channels), const_cast<uint8_t *>(im.pixels_.data()), im.stride_);
  cv::Mat bgr = src;
  if (convert != -1) {
    cv::Mat converted;
    cv::cvtColor(src, converted, convert);
    bgr = converted;
  }
  flir_camera_msgs::msg::ArchiveFrame frame;
  frame.header = header;
  frame.camera_frame_id = im.frameId_;
  frame.camera_time = im.cameraTimeValid_ ? im.imageTime_ : 0;
  frame.host_arrival_time = im.time_;
  frame.line_status = im.exposureEndLineStatus;
  frame.camera_frame_id_valid = im.frameIdValid_;
  frame.camera_time_valid = im.cameraTimeValid_;
  frame.line_status_valid = im.lineStatusValid_;
  frame.synchronized_timestamp_valid = synchronized;
  frame.brightness = im.brightness_;
  frame.exposure_time = im.exposureTime_;
  frame.max_exposure_time = im.maxExposureTime_;
  frame.gain = im.gain_;
  frame.format = "bgr8; jpeg compressed bgr8";
  if (!cv::imencode(".jpg", bgr, frame.data, {cv::IMWRITE_JPEG_QUALITY, quality}) ||
      frame.data.size() < 4 || frame.data[0] != 0xff || frame.data[1] != 0xd8 ||
      frame.data[frame.data.size() - 2] != 0xff || frame.data.back() != 0xd9) {
    throw std::runtime_error("JPEG encoder returned no complete payload");
  }
  return frame;
}
}  // namespace spinnaker_camera_driver
