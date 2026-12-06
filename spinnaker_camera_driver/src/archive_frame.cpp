// Copyright 2026 The TableTop contributors. Licensed under Apache-2.0.
#include <csetjmp>
#include <cstdio>
#include <cstdlib>
#include <jpeglib.h>
#include <jerror.h>
#include <limits>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <spinnaker_camera_driver/archive_frame.hpp>
#include <stdexcept>

namespace spinnaker_camera_driver
{
#ifdef JCS_EXTENSIONS
namespace
{
// Keep one codec and scratch set per publisher thread, but never let a
// published frame borrow its pixels or metadata from the scratch storage.
class ReusableJpeg
{
public:
  cv::Mat converted;

  ~ReusableJpeg()
  {
    if (compressor_.mem) {jpeg_destroy_compress(&compressor_);}
    std::free(destination_.data);
  }

  void encode(const cv::Mat & bgr, int quality, std::vector<uint8_t> & owned)
  {
    // No non-trivial automatic objects cross libjpeg's fatal-error jump.
    if (setjmp(error_.escape)) {
      if (compressor_.mem) {jpeg_destroy_compress(&compressor_);}
      compressor_ = {};
      throw std::runtime_error(error_.message);
    }
    if (!compressor_.mem) {
      compressor_.err = jpeg_std_error(&error_.manager);
      error_.manager.error_exit = [](j_common_ptr p) {
          auto & error = *reinterpret_cast<Error *>(p->err);
          p->err->format_message(p, error.message);
          std::longjmp(error.escape, 1);
        };
      jpeg_create_compress(&compressor_);
      compressor_.dest = &destination_.manager;
      destination_.manager.init_destination = [](j_compress_ptr p) {
          auto & dst = *reinterpret_cast<Destination *>(p->dest);
          if (!dst.data) {resize(p, dst, 64 * 1024);}
          dst.manager.next_output_byte = dst.data;
          dst.manager.free_in_buffer = dst.capacity;
        };
      destination_.manager.empty_output_buffer = [](j_compress_ptr p) -> boolean {
          auto & dst = *reinterpret_cast<Destination *>(p->dest);
          const auto used = dst.capacity;
          if (used >= 64 * 1024 * 1024) {ERREXIT(p, JERR_OUT_OF_MEMORY);}
          resize(p, dst, 2 * used);
          dst.manager.next_output_byte = dst.data + used;
          dst.manager.free_in_buffer = dst.capacity - used;
          return TRUE;
        };
      destination_.manager.term_destination = [](j_compress_ptr p) {
          auto & dst = *reinterpret_cast<Destination *>(p->dest);
          dst.used = dst.capacity - dst.manager.free_in_buffer;
        };
    }
    compressor_.image_width = bgr.cols;
    compressor_.image_height = bgr.rows;
    compressor_.input_components = 3;
    compressor_.in_color_space = JCS_EXT_BGR;
    jpeg_set_defaults(&compressor_);
    jpeg_set_quality(&compressor_, quality, TRUE);
    jpeg_start_compress(&compressor_, TRUE);
    while (compressor_.next_scanline < compressor_.image_height) {
      auto row = const_cast<JSAMPLE *>(bgr.ptr<JSAMPLE>(compressor_.next_scanline));
      jpeg_write_scanlines(&compressor_, &row, 1);
    }
    jpeg_finish_compress(&compressor_);
    owned.assign(destination_.data, destination_.data + destination_.used);
  }

private:
  struct Error
  {
    jpeg_error_mgr manager{};
    jmp_buf escape;
    char message[JMSG_LENGTH_MAX]{};
  } error_;

  struct Destination
  {
    jpeg_destination_mgr manager{};
    JOCTET * data{nullptr};
    size_t capacity{0}, used{0};
  } destination_;

  static void resize(j_compress_ptr p, Destination & dst, size_t capacity)
  {
    auto * buffer = static_cast<JOCTET *>(std::realloc(dst.data, capacity));
    if (!buffer) {ERREXIT(p, JERR_OUT_OF_MEMORY);}
    dst.data = buffer;
    dst.capacity = capacity;
  }

  jpeg_compress_struct compressor_{};
};
}  // namespace
#endif  // JCS_EXTENSIONS

bool reusableJpegAvailable() noexcept
{
#ifdef JCS_EXTENSIONS
  return true;
#else
  return false;
#endif
}

flir_camera_msgs::msg::ArchiveFrame encodeArchiveFrame(
  const Image & im, const std_msgs::msg::Header & header, bool synchronized, int quality,
  ArchiveTimings * timings, bool reuse)
{
#ifndef JCS_EXTENSIONS
  if (reuse) {throw std::invalid_argument("reusable JPEG requires libjpeg-turbo");}
#endif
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
#ifdef JCS_EXTENSIONS
  ReusableJpeg * codec = nullptr;
  if (reuse) {
    thread_local ReusableJpeg reusable;
    codec = &reusable;
  }
#endif
  if (convert != -1) {
    cv::Mat converted;
#ifdef JCS_EXTENSIONS
    auto & destination = codec ? codec->converted : converted;
#else
    auto & destination = converted;
#endif
    {
      StageTimer measure(timings ? &timings->color : nullptr);
      cv::cvtColor(src, destination, convert);
    }
    bgr = destination;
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
  bool encoded = true;
  {
    StageTimer measure(timings ? &timings->jpeg : nullptr);
#ifdef JCS_EXTENSIONS
    if (codec) {
      codec->encode(bgr, quality, frame.data);
    } else
#endif
    {
      encoded = cv::imencode(".jpg", bgr, frame.data, {cv::IMWRITE_JPEG_QUALITY, quality});
    }
  }
  if (!encoded ||
      frame.data.size() < 4 || frame.data[0] != 0xff || frame.data[1] != 0xd8 ||
      frame.data[frame.data.size() - 2] != 0xff || frame.data.back() != 0xd9) {
    throw std::runtime_error("JPEG encoder returned no complete payload");
  }
  return frame;
}
}  // namespace spinnaker_camera_driver
