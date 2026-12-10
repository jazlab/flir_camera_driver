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

#include <spinnaker_camera_driver/image.hpp>
namespace spinnaker_camera_driver
{
bool Image::ownPixels(const void * data, size_t bytes, size_t w, size_t h, size_t stride)
{
  if (!data || !w || !h || stride < w || h > bytes / stride) {
    return false;
  }
  const auto * first = static_cast<const uint8_t *>(data);
  pixels_.assign(first, first + h * stride);
  width_ = w;
  height_ = h;
  stride_ = stride;
  return true;
}
}  // namespace spinnaker_camera_driver
