// -*-c++-*--------------------------------------------------------------------
// Copyright 2023 Bernd Pfrommer <bernd.pfrommer@gmail.com>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef SPINNAKER_CAMERA_DRIVER__IMAGE_HPP_
#define SPINNAKER_CAMERA_DRIVER__IMAGE_HPP_

#include <memory>
#include <spinnaker_camera_driver/pixel_format.hpp>
#include <vector>

namespace spinnaker_camera_driver
{
class Image
{
public:
  // Must be called before returning the SDK buffer. Only image rows (including
  // row padding), never trailing chunk records, are copied into the queue.
  bool ownPixels(const void * data, size_t bytes, size_t w, size_t h, size_t stride);

  // ----- variables --
  uint64_t time_{0};
  int16_t brightness_{-1};
  uint32_t exposureTime_{0};
  uint32_t maxExposureTime_{0};
  float gain_{0};
  int64_t imageTime_{0};
  int64_t exposureEndLineStatus{0};
  std::vector<uint8_t> pixels_;
  size_t width_{0}, height_{0}, stride_{0};
  uint64_t frameId_{0};
  bool frameIdValid_{false}, cameraTimeValid_{false}, lineStatusValid_{false};
  pixel_format::PixelFormat pixelFormat_{pixel_format::INVALID};
  size_t numIncomplete_{0};
  const char * dropReason_{nullptr};
};
typedef std::shared_ptr<Image> ImagePtr;
typedef std::shared_ptr<const Image> ImageConstPtr;
}  // namespace spinnaker_camera_driver
#endif  // SPINNAKER_CAMERA_DRIVER__IMAGE_HPP_
