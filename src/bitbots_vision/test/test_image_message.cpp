#include <gtest/gtest.h>

#include <bitbots_vision/image_message.hpp>
#include <memory>
#include <stdexcept>
#include <string>

using namespace bitbots_vision;
using sensor_msgs::msg::Image;

namespace {

Image make_image(const std::string& encoding, uint32_t width, uint32_t height, uint32_t step) {
  Image message;
  message.encoding = encoding;
  message.width = width;
  message.height = height;
  message.step = step;
  message.data.resize(step * height);
  return message;
}

}  // namespace

TEST(ViewImage, SupportsColorEncodings) {
  const std::pair<const char*, PixelFormat> encodings[] = {{"bgr8", PixelFormat::kBgr8},
                                                           {"rgb8", PixelFormat::kRgb8},
                                                           {"bgra8", PixelFormat::kBgra8},
                                                           {"rgba8", PixelFormat::kRgba8}};
  for (const auto& [encoding, format] : encodings) {
    const Image message = make_image(encoding, 10, 5, 48);
    const auto image = view_image(message);
    ASSERT_TRUE(image.has_value()) << encoding;
    EXPECT_EQ(image->data, message.data.data());
    EXPECT_EQ(image->width, 10);
    EXPECT_EQ(image->height, 5);
    EXPECT_EQ(image->step, 48u);
    EXPECT_EQ(image->format, format);
  }
}

TEST(ViewImage, OtherEncodingsHaveToBeConverted) {
  EXPECT_FALSE(view_image(make_image("mono8", 10, 5, 10)).has_value());
  EXPECT_FALSE(view_image(make_image("yuv422_yuy2", 10, 5, 20)).has_value());
}

TEST(ViewImage, RejectsMalformedMessages) {
  EXPECT_THROW(view_image(make_image("bgr8", 0, 0, 0)), std::invalid_argument);
  EXPECT_THROW(view_image(make_image("bgr8", 10, 5, 29)), std::invalid_argument) << "The lines overlap";
  Image message = make_image("bgr8", 10, 5, 30);
  message.data.pop_back();
  EXPECT_THROW(view_image(message), std::invalid_argument) << "The last pixel is incomplete";
}

TEST(ReusedImageStrategy, KeepsTheMemory) {
  ReusedImageStrategy strategy;
  auto message = strategy.borrow_message();
  message->data.resize(1000);
  const ImageMemory memory = image_memory(message);
  strategy.return_message(message);
  EXPECT_EQ(message, nullptr);
  message = strategy.borrow_message();
  message->data.resize(1000);
  EXPECT_TRUE(image_memory(message) == memory);
  message->data.resize(memory.size + 1);
  EXPECT_FALSE(image_memory(message) == memory) << "The memory was reallocated";
}

TEST(ReusedImageStrategy, DoesNotShareBorrowedMessages) {
  ReusedImageStrategy strategy;
  auto first = strategy.borrow_message();
  auto second = strategy.borrow_message();
  EXPECT_NE(first, second);
  strategy.return_message(first);  // Must not make the second one available
  EXPECT_NE(strategy.borrow_message(), second);
}
