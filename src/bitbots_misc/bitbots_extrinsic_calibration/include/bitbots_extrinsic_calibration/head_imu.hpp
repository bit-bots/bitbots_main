#pragma once

#include <Eigen/Geometry>
#include <optional>

// Camera orientation with the tilt (relative to gravity) from the head IMU and the heading from the kinematic chain.
namespace bitbots_extrinsic_calibration {

/**
 * Angle in [-pi, pi] of the rotation around z that is closest to q (twist of the swing-twist decomposition).
 * Empty if q has (almost) no rotation component around z.
 */
std::optional<double> yawTwist(const Eigen::Quaterniond& q);

/**
 * @param q_base_cam_kinematic Camera orientation in a gravity aligned base frame from the kinematic chain
 * @param q_world_imu IMU orientation in its gravity aligned world frame with arbitrary heading
 * @param q_imu_cam Camera orientation in the IMU frame
 * @return Camera orientation in the base frame, empty if the heading is undefined
 */
std::optional<Eigen::Quaterniond> fuseCameraOrientation(const Eigen::Quaterniond& q_base_cam_kinematic,
                                                        const Eigen::Quaterniond& q_world_imu,
                                                        const Eigen::Quaterniond& q_imu_cam);

/**
 * Rotation from the kinematic camera frame to the fused camera frame, see fuseCameraOrientation.
 */
std::optional<Eigen::Quaterniond> cameraCorrection(const Eigen::Quaterniond& q_base_cam_kinematic,
                                                   const Eigen::Quaterniond& q_world_imu,
                                                   const Eigen::Quaterniond& q_imu_cam);

}  // namespace bitbots_extrinsic_calibration
