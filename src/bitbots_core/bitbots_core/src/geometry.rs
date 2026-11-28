//! Geometry helpers: conversions between messages, `nalgebra` and the `transforms` crate.
//!
//! Use these helpers (and nalgebra's quaternion functions) instead of manual quaternion math.

use bitbots_msgs::{foxglove, geometry_msgs};
use nalgebra::{Isometry3, Quaternion, Translation3, UnitQuaternion, Vector3};

use crate::Time;

pub type Iso3 = Isometry3<f64>;

pub fn quat_from_msg(q: &geometry_msgs::Quaternion) -> UnitQuaternion<f64> {
    let q = Quaternion::new(q.w, q.x, q.y, q.z);
    if q.norm() < 1e-9 { UnitQuaternion::identity() } else { UnitQuaternion::from_quaternion(q) }
}

pub fn quat_to_msg(q: &UnitQuaternion<f64>) -> geometry_msgs::Quaternion {
    geometry_msgs::Quaternion { x: q.i, y: q.j, z: q.k, w: q.w }
}

/// Quaternion message from roll, pitch, yaw (extrinsic XYZ, like tf2 `setRPY`)
pub fn quat_from_rpy(roll: f64, pitch: f64, yaw: f64) -> geometry_msgs::Quaternion {
    quat_to_msg(&UnitQuaternion::from_euler_angles(roll, pitch, yaw))
}

/// Yaw of a quaternion message (like tf2 `getYaw`)
pub fn yaw(q: &geometry_msgs::Quaternion) -> f64 {
    quat_from_msg(q).euler_angles().2
}

pub fn pose_to_iso(p: &geometry_msgs::Pose) -> Iso3 {
    let t = p.position.unwrap_or_default();
    let q = p.orientation.as_ref().map_or_else(UnitQuaternion::identity, quat_from_msg);
    Isometry3::from_parts(Translation3::new(t.x, t.y, t.z), q)
}

pub fn iso_to_pose(iso: &Iso3) -> geometry_msgs::Pose {
    let t = iso.translation.vector;
    geometry_msgs::Pose {
        position: Some(geometry_msgs::Point { x: t.x, y: t.y, z: t.z }),
        orientation: Some(quat_to_msg(&iso.rotation)),
    }
}

pub fn transform_to_iso(t: &geometry_msgs::Transform) -> Iso3 {
    let v = t.translation.unwrap_or_default();
    let q = t.rotation.as_ref().map_or_else(UnitQuaternion::identity, quat_from_msg);
    Isometry3::from_parts(Translation3::new(v.x, v.y, v.z), q)
}

pub fn iso_to_transform(iso: &Iso3) -> geometry_msgs::Transform {
    let t = iso.translation.vector;
    geometry_msgs::Transform {
        translation: Some(geometry_msgs::Vector3 { x: t.x, y: t.y, z: t.z }),
        rotation: Some(quat_to_msg(&iso.rotation)),
    }
}

/// Planar isometry (x, y, yaw)
pub fn iso_2d(x: f64, y: f64, yaw: f64) -> Iso3 {
    Isometry3::from_parts(Translation3::new(x, y, 0.0), UnitQuaternion::from_euler_angles(0.0, 0.0, yaw))
}

/// Yaw of an isometry
pub fn iso_yaw(iso: &Iso3) -> f64 {
    iso.rotation.euler_angles().2
}

/// Foxglove frame transform message
pub fn frame_transform(parent: &str, child: &str, iso: &Iso3, stamp: Time) -> foxglove::FrameTransform {
    let t = iso.translation.vector;
    let q = iso.rotation;
    foxglove::FrameTransform {
        timestamp: Some(stamp.to_timestamp()),
        parent_frame_id: parent.to_string(),
        child_frame_id: child.to_string(),
        translation: Some(foxglove::Vector3 { x: t.x, y: t.y, z: t.z }),
        rotation: Some(foxglove::Quaternion { x: q.i, y: q.j, z: q.k, w: q.w }),
    }
}

pub fn frame_transform_to_iso(t: &foxglove::FrameTransform) -> Iso3 {
    let v = t.translation.unwrap_or_default();
    let q = t.rotation.unwrap_or(foxglove::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 });
    let q = Quaternion::new(q.w, q.x, q.y, q.z);
    let q = if q.norm() < 1e-9 { UnitQuaternion::identity() } else { UnitQuaternion::from_quaternion(q) };
    Isometry3::from_parts(Translation3::new(v.x, v.y, v.z), q)
}

pub(crate) fn iso_to_tf_parts(iso: &Iso3) -> (transforms::geometry::Vector3, transforms::geometry::Quaternion) {
    let t = iso.translation.vector;
    let q = iso.rotation;
    (
        transforms::geometry::Vector3 { x: t.x, y: t.y, z: t.z },
        transforms::geometry::Quaternion { w: q.w, x: q.i, y: q.j, z: q.k },
    )
}

pub(crate) fn tf_to_iso<T: transforms::time::TimePoint>(t: &transforms::Transform<T>) -> Iso3 {
    let v = t.translation();
    let q = t.rotation();
    Isometry3::from_parts(
        Translation3::new(v.x, v.y, v.z),
        UnitQuaternion::from_quaternion(Quaternion::new(q.w, q.x, q.y, q.z)),
    )
}

/// Rotates a 6x6 row-major pose covariance (x, y, z, roll, pitch, yaw) by `rotation`
pub fn rotate_covariance(cov: &[f64], rotation: &UnitQuaternion<f64>) -> Vec<f64> {
    if cov.len() != 36 {
        return cov.to_vec();
    }
    let r = rotation.to_rotation_matrix().into_inner();
    let mut r6 = nalgebra::Matrix6::<f64>::zeros();
    r6.fixed_view_mut::<3, 3>(0, 0).copy_from(&r);
    r6.fixed_view_mut::<3, 3>(3, 3).copy_from(&r);
    let c = nalgebra::Matrix6::from_row_slice(cov);
    let out = r6 * c * r6.transpose();
    (0..6).flat_map(|i| (0..6).map(move |j| (i, j))).map(|(i, j)| out[(i, j)]).collect()
}

/// Vector helper
pub fn vec3(v: &geometry_msgs::Vector3) -> Vector3<f64> {
    Vector3::new(v.x, v.y, v.z)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rpy_roundtrip() {
        let q = quat_from_rpy(0.0, 0.0, 1.2);
        assert!((yaw(&q) - 1.2).abs() < 1e-12);
        let iso = iso_2d(1.0, 2.0, -0.5);
        let back = pose_to_iso(&iso_to_pose(&iso));
        assert!((iso_yaw(&back) + 0.5).abs() < 1e-12);
    }

    #[test]
    fn covariance_rotation() {
        let mut cov = vec![0.0; 36];
        cov[0] = 1.0; // var x
        let rotated =
            rotate_covariance(&cov, &UnitQuaternion::from_euler_angles(0.0, 0.0, std::f64::consts::FRAC_PI_2));
        assert!((rotated[7] - 1.0).abs() < 1e-12, "x variance becomes y variance");
    }
}

/// Fused yaw of a rotation (like `rot_conv::FYawOfQuat`), in (-pi, pi]. Unlike the Euler yaw it does not depend
/// on the order of the tilt, which makes it the natural heading of a tilted robot.
pub fn fused_yaw(q: &UnitQuaternion<f64>) -> f64 {
    use std::f64::consts::PI;
    let mut yaw = 2.0 * q.k.atan2(q.w);
    if yaw > PI {
        yaw -= 2.0 * PI;
    }
    if yaw <= -PI {
        yaw += 2.0 * PI;
    }
    yaw
}

#[cfg(test)]
mod fused_tests {
    use super::*;

    #[test]
    fn fused_yaw_matches_yaw_without_tilt() {
        for yaw in [-3.0, -1.0, 0.0, 0.5, 3.1] {
            assert!((fused_yaw(&UnitQuaternion::from_euler_angles(0.0, 0.0, yaw)) - yaw).abs() < 1e-12);
        }
    }
}

/// Removes the Euler ZYX yaw from a rotation (like `rot_conv::QuatNoEYaw`)
pub fn no_euler_yaw(q: &UnitQuaternion<f64>) -> UnitQuaternion<f64> {
    let yaw = q.euler_angles().2;
    UnitQuaternion::from_euler_angles(0.0, 0.0, -yaw) * q
}
