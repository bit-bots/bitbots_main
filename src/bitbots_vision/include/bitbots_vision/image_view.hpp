#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <opencv2/core.hpp>

namespace bitbots_vision {

/// Order of the 8 bit channels of an image
enum class PixelFormat { kBgr8, kRgb8, kBgra8, kRgba8 };

/// Refers to the pixels of an image without owning them
struct ImageView {
  const uint8_t* data{nullptr};
  int width{0};
  int height{0};
  size_t step{0};  ///< Bytes per line, including padding
  PixelFormat format{PixelFormat::kBgr8};

  ImageView() = default;
  ImageView(const uint8_t* data, int width, int height, size_t step, PixelFormat format)
      : data(data), width(width), height(height), step(step), format(format) {}
  /// @param image  Must have as many 8 bit channels as the format
  ImageView(const cv::Mat& image, PixelFormat format)
      : ImageView(image.data, image.cols, image.rows, image.step, format) {
    CV_Assert(image.depth() == CV_8U && image.channels() == channels());
  }

  int channels() const { return format == PixelFormat::kBgr8 || format == PixelFormat::kRgb8 ? 3 : 4; }
  bool red_first() const { return format == PixelFormat::kRgb8 || format == PixelFormat::kRgba8; }
  size_t row_size() const { return static_cast<size_t>(width) * static_cast<size_t>(channels()); }
  /// Number of bytes from the first to the last pixel
  size_t size() const { return step * static_cast<size_t>(height - 1) + row_size(); }
  bool valid() const { return data != nullptr && width > 0 && height > 0 && step >= row_size(); }
};

/// Allocation that contains the pixels of an image, for devices that are able to access it directly.
///
/// Making an allocation accessible is expensive, so this is only done if any of these values changed since the previous
/// image. Therefore, an owner must not replace its allocation by another one with the same size, unless it notifies
/// about the change by a different `owner`. A std::vector fulfills this if `size` is its capacity, because it only
/// grows.
struct ImageMemory {
  std::shared_ptr<const void> owner;  ///< Keeps the allocation alive. If it is empty, the image is copied instead.
  const uint8_t* data{nullptr};
  size_t size{0};

  bool operator==(const ImageMemory& other) const {
    return owner == other.owner && data == other.data && size == other.size;
  }
};

}  // namespace bitbots_vision
