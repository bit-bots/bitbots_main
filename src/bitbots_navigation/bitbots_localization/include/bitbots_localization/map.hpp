//
// Created by judith on 08.03.19.
//

#ifndef BITBOTS_LOCALIZATION_MAP_H
#define BITBOTS_LOCALIZATION_MAP_H

#include <bitbots_localization/RobotState.hpp>
#include <bitbots_localization/tools.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace gm = geometry_msgs;
namespace bl = bitbots_localization;

namespace bitbots_localization {

/**
 * Validates that all intensities of the given grayscale map are within the expected [0, 100] range.
 * Throws a std::invalid_argument with a helpful message if the map exceeds the range,
 * which e.g. happens for maps from the field map generator that use the full [0, 255] range.
 */
void validate_map_value_range(const cv::Mat& map, const std::string& map_path);

struct FieldDimensions {
  double x = 0;        // in m, x is the length of the field from goal to goal
  double y = 0;        // in m, y is the width of the field
  double padding = 0;  // in m, padding is the distance from the field lines to the field boundary
};

/**
 * @class Map
 * @brief Stores a map for a measurement class (e.g. a map of the lines)
 */
class Map {
 public:
  /**
   * @param name of the environment.
   * @param type of the map. (E.g. lines)
   * @param out_of_map_value value used for padding the out of field area.
   */
  explicit Map(const std::string& name, const std::string& type, const double out_of_map_value);

  /**
   * Throws a std::invalid_argument if the message does not have the expected resolution, origin, or value range.
   * @param msg occupancy grid as published by the field publisher.
   * @param out_of_map_value value used for padding the out of field area.
   */
  explicit Map(const nav_msgs::msg::OccupancyGrid& msg, const double out_of_map_value);

  cv::Mat map;

  std::vector<double> provideRating(const RobotState& state,
                                    const std::vector<std::pair<double, double>>& observations);

  double get_occupancy(double x, double y);

  CartesianCoordinates getObservationCoordinatesInMapFrame(PolarCoordinates observation, double stateX, double stateY,
                                                           double stateT);

 private:
  double out_of_map_value_;
};
};  // namespace bitbots_localization
#endif  // BITBOTS_LOCALIZATION_MAP_H
