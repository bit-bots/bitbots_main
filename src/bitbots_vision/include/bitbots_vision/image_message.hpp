#pragma once

#include <bitbots_vision/image_view.hpp>
#include <memory>
#include <optional>
#include <rclcpp/message_memory_strategy.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace bitbots_vision {

/// Refers to the pixels of a message. Returns nothing if the encoding has to be converted first.
/// Throws std::invalid_argument if the message is malformed, i.e. if its data does not match its dimensions.
std::optional<ImageView> view_image(const sensor_msgs::msg::Image& message);

/// Refers to the memory of a message, which has to outlive the usage of the image
ImageMemory image_memory(const sensor_msgs::msg::Image::ConstSharedPtr& message);

/// Receives all images of a subscription in the same message. Its memory stays the same as long as the size of the
/// images doesn't change, so the GPU only has to be granted access to it once. This also avoids an allocation per
/// image.
///
/// The callback must not use the message after it returned, because it is overwritten by the next image.
class ReusedImageStrategy : public rclcpp::message_memory_strategy::MessageMemoryStrategy<sensor_msgs::msg::Image> {
 public:
  using Image = sensor_msgs::msg::Image;

  std::shared_ptr<Image> borrow_message() override;
  void return_message(std::shared_ptr<Image>& message) override;

 private:
  std::shared_ptr<Image> message_{std::make_shared<Image>()};
  bool borrowed_{false};
};

}  // namespace bitbots_vision
