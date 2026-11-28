#include <gtest/gtest.h>

#include <bitbots_extrinsic_calibration/head_imu.hpp>
#include <cmath>
#include <tuple>
#include <vector>

using namespace bitbots_extrinsic_calibration;

namespace {

Eigen::Quaterniond axisAngle(double angle, const Eigen::Vector3d& axis) {
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, axis));
}

// Optical frame (z forward, y down) in the IMU frame (x forward, z up)
const Eigen::Quaterniond kImuCam =
    axisAngle(-M_PI / 2, Eigen::Vector3d::UnitZ()) * axisAngle(-M_PI / 2, Eigen::Vector3d::UnitX());

Eigen::Quaterniond cameraOrientation(double pan, double tilt, double roll) {
  return axisAngle(roll, Eigen::Vector3d::UnitX()) * axisAngle(pan, Eigen::Vector3d::UnitZ()) *
         axisAngle(tilt, Eigen::Vector3d::UnitY()) * kImuCam;
}

Eigen::Quaterniond imuOrientation(const Eigen::Quaterniond& q_base_cam, double heading) {
  return axisAngle(heading, Eigen::Vector3d::UnitZ()) * q_base_cam * kImuCam.conjugate();
}

void expectSameRotation(const Eigen::Quaterniond& a, const Eigen::Quaterniond& b) {
  EXPECT_NEAR(std::abs(a.dot(b)), 1.0, 1e-9) << a.coeffs().transpose() << " != " << b.coeffs().transpose();
}

Eigen::Vector3d gravityInCamera(const Eigen::Quaterniond& q_base_cam) {
  return q_base_cam.conjugate() * Eigen::Vector3d(0, 0, -1);
}

// (pan, tilt, roll), including a camera looking straight down
const std::vector<std::tuple<double, double, double>> kCameraPoses = {
    {0.0, 0.0, 0.0}, {0.7, 0.3, 0.0}, {-1.2, 0.9, 0.05}, {0.4, 1.3, -0.08}, {-0.3, M_PI / 2, 0.0}, {2.5, -0.4, 0.1}};
const std::vector<double> kImuHeadings = {0.0, 1.0, -2.8};

}  // namespace

TEST(HeadImu, CorrectionIsIdentityForConsistentEstimates) {
  for (const auto& [pan, tilt, roll] : kCameraPoses) {
    for (double heading : kImuHeadings) {
      const auto q_true = cameraOrientation(pan, tilt, roll);
      const auto correction = cameraCorrection(q_true, imuOrientation(q_true, heading), kImuCam);
      ASSERT_TRUE(correction);
      expectSameRotation(*correction, Eigen::Quaterniond::Identity());
    }
  }
}

TEST(HeadImu, HeadPitchOffsetIsRemoved) {
  for (const auto& [pan, tilt, roll] : kCameraPoses) {
    for (double heading : kImuHeadings) {
      const auto q_true = cameraOrientation(pan, tilt, 0.0);
      const auto q_kinematic = cameraOrientation(pan, tilt + 0.05, 0.0);
      const auto correction = cameraCorrection(q_kinematic, imuOrientation(q_true, heading), kImuCam);
      ASSERT_TRUE(correction);
      expectSameRotation(q_kinematic * *correction, q_true);
    }
  }
}

TEST(HeadImu, TiltFromImuHeadingFromKinematics) {
  for (const auto& [pan, tilt, roll] : kCameraPoses) {
    for (double heading : kImuHeadings) {
      const auto q_true = cameraOrientation(pan, tilt, roll);
      const Eigen::Quaterniond q_kinematic = q_true * axisAngle(0.08, Eigen::Vector3d(0.4, -0.7, 0.6).normalized());
      const auto fused = fuseCameraOrientation(q_kinematic, imuOrientation(q_true, heading), kImuCam);
      ASSERT_TRUE(fused);
      EXPECT_TRUE(gravityInCamera(*fused).isApprox(gravityInCamera(q_true), 1e-9));
      EXPECT_NEAR(yawTwist(q_kinematic * fused->conjugate()).value(), 0.0, 1e-9);
    }
  }
}

TEST(HeadImu, HeadingErrorIsKept) {
  for (const auto& [pan, tilt, roll] : kCameraPoses) {
    const auto q_true = cameraOrientation(pan, tilt, roll);
    const Eigen::Quaterniond q_kinematic = axisAngle(0.1, Eigen::Vector3d::UnitZ()) * q_true;
    const auto correction = cameraCorrection(q_kinematic, imuOrientation(q_true, 0.5), kImuCam);
    ASSERT_TRUE(correction);
    expectSameRotation(*correction, Eigen::Quaterniond::Identity());
  }
}

TEST(HeadImu, UndefinedHeadingReturnsEmpty) {
  const auto q_true = cameraOrientation(0.0, 0.0, 0.0);
  const Eigen::Quaterniond q_upside_down = axisAngle(M_PI, Eigen::Vector3d::UnitX()) * q_true;
  EXPECT_FALSE(cameraCorrection(q_upside_down, imuOrientation(q_true, 0.0), kImuCam));
}

TEST(HeadImu, YawTwistIsWrapped) {
  for (double angle : {-4.0, -3.0, -0.5, 0.0, 0.5, 3.0, 4.0}) {
    const auto q = axisAngle(angle, Eigen::Vector3d::UnitZ());
    EXPECT_NEAR(yawTwist(q).value(), std::remainder(angle, 2 * M_PI), 1e-12);
    EXPECT_NEAR(yawTwist(Eigen::Quaterniond(-q.coeffs())).value(), std::remainder(angle, 2 * M_PI), 1e-12);
  }
}
