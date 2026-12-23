#include <bitbots_vision/image_message.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <stdexcept>
#include <string>

namespace bitbots_vision {

namespace {

std::optional<PixelFormat> pixel_format(const std::string& encoding) {
  namespace encodings = sensor_msgs::image_encodings;
  if (encoding == encodings::BGR8) {
    return PixelFormat::kBgr8;
  }
  if (encoding == encodings::RGB8) {
    return PixelFormat::kRgb8;
  }
  if (encoding == encodings::BGRA8) {
    return PixelFormat::kBgra8;
  }
  if (encoding == encodings::RGBA8) {
    return PixelFormat::kRgba8;
  }
  return std::nullopt;
}

}  // namespace

std::optional<ImageView> view_image(const sensor_msgs::msg::Image& message) {
  const auto format = pixel_format(message.encoding);
  if (!format) {
    return std::nullopt;
  }
  const ImageView image(message.data.data(), static_cast<int>(message.width), static_cast<int>(message.height),
                        message.step, *format);
  if (!image.valid() || message.data.size() < image.size()) {
    throw std::invalid_argument("malformed image with " + std::to_string(message.width) + "x" +
                                std::to_string(message.height) + " pixels (" + message.encoding + "), a step of " +
                                std::to_string(message.step) + ", and " + std::to_string(message.data.size()) +
                                " bytes of data");
  }
  return image;
}

ImageMemory image_memory(const sensor_msgs::msg::Image::ConstSharedPtr& message) {
  return {message, message->data.data(), message->data.capacity()};
}

std::shared_ptr<ReusedImageStrategy::Image> ReusedImageStrategy::borrow_message() {
  if (borrowed_) {
    message_ = std::make_shared<Image>();  // The previous message is still in use
  }
  borrowed_ = true;
  return message_;
}

void ReusedImageStrategy::return_message(std::shared_ptr<Image>& message) {
  if (message == message_) {
    borrowed_ = false;
  }
  message.reset();
}

}  // namespace bitbots_vision
