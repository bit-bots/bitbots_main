#include <gtest/gtest.h>

#include <bitbots_localization/map.hpp>
#include <opencv2/core.hpp>
#include <string>

TEST(MapValidationTest, throws_for_maps_beyond_expected_range) {
  uchar data[] = {0, 51, 153, 204, 12, 25, 128, 255};
  cv::Mat map(2, 4, CV_8U, data);

  EXPECT_THROW(bitbots_localization::validate_map_value_range(map, "lines.png"), std::invalid_argument);

  try {
    bitbots_localization::validate_map_value_range(map, "lines.png");
  } catch (const std::invalid_argument& e) {
    const std::string message = e.what();
    EXPECT_NE(message.find("lines.png"), std::string::npos);
    EXPECT_NE(message.find("255"), std::string::npos);
    EXPECT_NE(message.find("100"), std::string::npos);
  }
}

TEST(MapValidationTest, accepts_maps_within_expected_range) {
  uchar data[] = {0, 33, 66, 100};
  cv::Mat map(1, 4, CV_8U, data);

  EXPECT_NO_THROW(bitbots_localization::validate_map_value_range(map, "lines.png"));
}

nav_msgs::msg::OccupancyGrid make_map_msg() {
  nav_msgs::msg::OccupancyGrid msg;
  msg.info.resolution = 0.01;
  msg.info.width = 4;
  msg.info.height = 2;
  msg.info.origin.position.x = -0.02;
  msg.info.origin.position.y = -0.01;
  msg.data = {0, 10, 20, 30, 40, 50, 60, 100};
  return msg;
}

TEST(MapFromMessageTest, preserves_occupancy_and_orientation) {
  bitbots_localization::Map map(make_map_msg(), -50.0);

  EXPECT_DOUBLE_EQ(map.get_occupancy(-0.02, -0.01), 0.0);
  EXPECT_DOUBLE_EQ(map.get_occupancy(0.01, -0.01), 0.3);
  EXPECT_DOUBLE_EQ(map.get_occupancy(-0.02, 0.0), 0.4);
  EXPECT_DOUBLE_EQ(map.get_occupancy(0.01, 0.0), 1.0);
  EXPECT_DOUBLE_EQ(map.get_occupancy(1.0, 0.0), -0.5);
}

TEST(MapFromMessageTest, rejects_unexpected_layouts_and_values) {
  using bitbots_localization::Map;
  EXPECT_THROW(Map(nav_msgs::msg::OccupancyGrid(), 0.0), std::invalid_argument);

  auto msg = make_map_msg();
  msg.data.pop_back();
  EXPECT_THROW(Map(msg, 0.0), std::invalid_argument);

  msg = make_map_msg();
  msg.info.resolution = 0.05;
  EXPECT_THROW(Map(msg, 0.0), std::invalid_argument);

  msg = make_map_msg();
  msg.info.origin.position.x = 0.0;
  EXPECT_THROW(Map(msg, 0.0), std::invalid_argument);

  msg = make_map_msg();
  msg.data[0] = -1;
  EXPECT_THROW(Map(msg, 0.0), std::invalid_argument);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
