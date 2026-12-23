#include <gtest/gtest.h>

#include <bitbots_localization/map.hpp>
#include <stdexcept>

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
