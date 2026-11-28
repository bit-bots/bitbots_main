#include <bitbots_extrinsic_calibration/head_imu.hpp>
#include <cmath>

namespace bitbots_extrinsic_calibration {

constexpr double kMinTwistNorm = 1e-3;

std::optional<double> yawTwist(const Eigen::Quaterniond& q) {
  if (std::hypot(q.w(), q.z()) < kMinTwistNorm) {
    return std::nullopt;
  }
  return std::remainder(2.0 * std::atan2(q.z(), q.w()), 2.0 * M_PI);
}

std::optional<Eigen::Quaterniond> fuseCameraOrientation(const Eigen::Quaterniond& q_base_cam_kinematic,
                                                        const Eigen::Quaterniond& q_world_imu,
                                                        const Eigen::Quaterniond& q_imu_cam) {
  const Eigen::Quaterniond q_world_cam = q_world_imu * q_imu_cam;
  // Only the heading of this rotation is meaningful, as both frames are gravity aligned
  const auto yaw = yawTwist(q_base_cam_kinematic * q_world_cam.conjugate());
  if (!yaw) {
    return std::nullopt;
  }
  return (Eigen::Quaterniond(Eigen::AngleAxisd(*yaw, Eigen::Vector3d::UnitZ())) * q_world_cam).normalized();
}

std::optional<Eigen::Quaterniond> cameraCorrection(const Eigen::Quaterniond& q_base_cam_kinematic,
                                                   const Eigen::Quaterniond& q_world_imu,
                                                   const Eigen::Quaterniond& q_imu_cam) {
  const auto q_base_cam = fuseCameraOrientation(q_base_cam_kinematic, q_world_imu, q_imu_cam);
  if (!q_base_cam) {
    return std::nullopt;
  }
  return (q_base_cam_kinematic.conjugate() * *q_base_cam).normalized();
}

}  // namespace bitbots_extrinsic_calibration
