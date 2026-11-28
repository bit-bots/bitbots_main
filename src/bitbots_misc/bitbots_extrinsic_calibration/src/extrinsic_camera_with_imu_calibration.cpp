#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <bitbots_extrinsic_calibration/head_imu.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <string>
#include <tf2_eigen/tf2_eigen.hpp>

namespace bitbots_extrinsic_calibration {

// Publishes the camera calibration transform for every head IMU message, see head_imu.hpp
class ExtrinsicCameraWithImuCalibration : public rclcpp::Node {
 public:
  ExtrinsicCameraWithImuCalibration()
      : Node("bitbots_extrinsic_camera_imu_calibration"),
        base_frame_(declare_parameter<std::string>("base_frame", "base_footprint")),
        parent_frame_(declare_parameter<std::string>("parent_frame", "camera_optical_frame_left_uncalibrated")),
        child_frame_(declare_parameter<std::string>("child_frame", "zed_left_camera_optical_frame")),
        // Empty to use the frame of the IMU messages
        imu_frame_(declare_parameter<std::string>("imu_frame", "")),
        transform_timeout_(rclcpp::Duration::from_seconds(declare_parameter<double>("transform_timeout", 0.05))),
        tf_buffer_(std::make_shared<tf2_ros::Buffer>(get_clock())) {
    const auto imu_topic = declare_parameter<std::string>("imu_topic", "zed/zed_node/imu/data");
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, 10, [this](const sensor_msgs::msg::Imu::SharedPtr msg) { imuCallback(*msg); });
  }

 private:
  void imuCallback(const sensor_msgs::msg::Imu& msg) {
    const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());
    // Republishing a stamp would cause TF_REPEATED_DATA warnings
    if (last_stamp_ && stamp <= *last_stamp_) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf_imu_cam, tf_base_cam;
    try {
      tf_imu_cam = tf_buffer_->lookupTransform(imu_frame_.empty() ? msg.header.frame_id : imu_frame_, parent_frame_,
                                               tf2::TimePointZero);
      tf_base_cam = tf_buffer_->lookupTransform(base_frame_, parent_frame_, stamp, transform_timeout_);
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Could not look up camera transforms: %s", e.what());
      return;
    }

    Eigen::Quaterniond q_base_cam, q_world_imu, q_imu_cam;
    tf2::fromMsg(tf_base_cam.transform.rotation, q_base_cam);
    tf2::fromMsg(msg.orientation, q_world_imu);
    tf2::fromMsg(tf_imu_cam.transform.rotation, q_imu_cam);

    const auto q_correction = cameraCorrection(q_base_cam, q_world_imu, q_imu_cam);
    if (!q_correction) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "Head IMU and kinematic camera orientation disagree too much to determine the heading");
      return;
    }

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = msg.header.stamp;
    tf.header.frame_id = parent_frame_;
    tf.child_frame_id = child_frame_;
    tf.transform.rotation = tf2::toMsg(*q_correction);
    tf_broadcaster_->sendTransform(tf);
    last_stamp_ = stamp;
  }

  std::string base_frame_, parent_frame_, child_frame_, imu_frame_;
  rclcpp::Duration transform_timeout_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  std::optional<rclcpp::Time> last_stamp_;
};

}  // namespace bitbots_extrinsic_calibration

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<bitbots_extrinsic_calibration::ExtrinsicCameraWithImuCalibration>());
  rclcpp::shutdown();
  return 0;
}
