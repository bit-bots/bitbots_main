//
// Created by judith on 08.03.19.
//

#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <bitbots_localization/map.hpp>
#include <boost/filesystem.hpp>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace fs = boost::filesystem;

namespace bitbots_localization {

namespace {
constexpr double kExpectedMaxIntensity = 100.0;
constexpr double kPixelsPerMeter = 100.0;
}  // namespace

void validate_map_value_range(const cv::Mat& map, const std::string& map_path) {
  double max_intensity = 0.0;
  cv::minMaxLoc(map, nullptr, &max_intensity);
  if (max_intensity > kExpectedMaxIntensity) {
    std::stringstream message;
    message << "Map '" << map_path << "' contains pixel intensities up to " << static_cast<int>(max_intensity)
            << ", but the localization expects values within [0, " << static_cast<int>(kExpectedMaxIntensity)
            << "]. If the map comes from the field map generator, convert it to the expected range.";
    throw std::invalid_argument(message.str());
  }
}

Map::Map(const std::string& name, const std::string& type, const double out_of_map_value) {
  // Set config
  out_of_map_value_ = out_of_map_value;
  // get package path
  std::string map_package_path = ament_index_cpp::get_package_share_directory("bitbots_parameter_blackboard");
  // make boost path
  fs::path map_path = fs::path("config/fields") / fs::path(name) / fs::path(type);
  // convert to absolute path
  fs::path absolute_map_path = fs::absolute(map_path, map_package_path);
  // load map
  map = cv::imread(absolute_map_path.string(), cv::IMREAD_GRAYSCALE);
  if (!map.data) {
    RCLCPP_ERROR(rclcpp::get_logger("bitbots_localization"), "No image data '%s'", map_path.c_str());
    return;
  }
  validate_map_value_range(map, absolute_map_path.string());
}

Map::Map(const nav_msgs::msg::OccupancyGrid& msg, const double out_of_map_value) : out_of_map_value_(out_of_map_value) {
  const auto& info = msg.info;
  if (info.width == 0 || info.height == 0 || msg.data.size() != static_cast<size_t>(info.width) * info.height) {
    throw std::invalid_argument("Field map message is empty or its data does not match its dimensions");
  }
  // The lookup in get_occupancy relies on this layout
  constexpr double tolerance = 1e-4;
  if (std::abs(info.resolution * kPixelsPerMeter - 1.0) > tolerance ||
      std::abs(info.origin.position.x + info.width / 2.0 * info.resolution) > tolerance ||
      std::abs(info.origin.position.y + info.height / 2.0 * info.resolution) > tolerance) {
    throw std::invalid_argument("Field map message must have a resolution of one centimeter and be centered");
  }

  map.create(info.height, info.width, CV_8UC1);
  std::transform(msg.data.begin(), msg.data.end(), map.begin<uchar>(), [](int8_t occupancy) {
    if (occupancy < 0 || occupancy > kExpectedMaxIntensity) {
      throw std::invalid_argument("Field map message contains unknown or out of range occupancy values");
    }
    return static_cast<uchar>(kExpectedMaxIntensity - occupancy);
  });
}

double Map::get_occupancy(double x, double y) {
  // get dimensions of field
  int mapWidth = map.cols;
  int mapHeight = map.rows;

  // m to pixel (=cm)
  x = x * kPixelsPerMeter;
  y = y * kPixelsPerMeter;

  // ursprung in feldmitte
  x = std::round(x + mapWidth / 2.0);  // assuming lines are centered on map
  y = std::round(y + mapHeight / 2.0);

  double occupancy = out_of_map_value_;  // punish points outside the map

  if (x < mapWidth && x >= 0 && y < mapHeight && y >= 0) {
    occupancy = 100 - map.at<uchar>(y, x);
  }
  return occupancy / 100.0;
}

std::vector<double> Map::provideRating(const RobotState& state,
                                       const std::vector<std::pair<double, double>>& observations) {
  std::vector<double> rating;
  for (const std::pair<double, double>& observation : observations) {
    // lines are in polar form!
    const PolarCoordinates observation_polar{observation.first, observation.second};

    // get rating per line
    const CartesianCoordinates line_relative =
        getObservationCoordinatesInMapFrame(observation_polar, state.getXPos(), state.getYPos(), state.getTheta());
    double occupancy = get_occupancy(line_relative.x, line_relative.y);

    rating.push_back(occupancy);
  }
  return rating;
}

CartesianCoordinates Map::getObservationCoordinatesInMapFrame(PolarCoordinates observation, double stateX,
                                                              double stateY, double stateT) {
  // queries the Cartesian metric map coordinates for a given observation (in polar coordinates)
  // taken relative to a given state (in Cartesian coordinates)
  // Input: Observation coordinates in polar coordinates, state coordinates in Cartesian coordinates
  // Output: Observation coordinates in Cartesian coordinates in the map frame

  // add theta and convert back to cartesian
  const CartesianCoordinates observation_with_theta =
      polarToCartesian({observation.angle + stateT, observation.radius});

  // add to particle
  return {stateX + observation_with_theta.x, stateY + observation_with_theta.y};
}
}  // namespace bitbots_localization
