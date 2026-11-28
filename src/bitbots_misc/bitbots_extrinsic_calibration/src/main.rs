//! Publishes a calibrated frame (`child_frame`) rotated by the configured offsets relative to its uncalibrated
//! parent frame. The offsets can be changed at runtime (e.g. with `bb param set` or the web UI) to calibrate.

use anyhow::Result;
use bitbots_core::{Params, Time, geometry::Iso3};
use nalgebra::{Translation3, UnitQuaternion};

#[derive(Params, Clone, Debug)]
struct Config {
    /// Uncalibrated frame from the robot model
    #[param(default = "camera_optical_frame_left_uncalibrated", read_only)]
    parent_frame: String,
    /// Calibrated frame that is published
    #[param(default = "zed_left_camera_optical_frame", read_only)]
    child_frame: String,
    /// Rotation offset around x (roll, rad)
    #[param(default = 0.0)]
    offset_x: f64,
    /// Rotation offset around y (pitch, rad)
    #[param(default = 0.0)]
    offset_y: f64,
    /// Rotation offset around z (yaw, rad)
    #[param(default = 0.0)]
    offset_z: f64,
}

/// Calibration transform (ZYX Euler angles like `rot_conv::QuatFromEuler(yaw, pitch, roll)`)
fn calibration(c: &Config) -> Iso3 {
    Iso3::from_parts(Translation3::identity(), UnitQuaternion::from_euler_angles(c.offset_x, c.offset_y, c.offset_z))
}

fn main() -> Result<()> {
    bitbots_core::run("bitbots_extrinsic_calibration", |node| async move {
        let mut params = node.params::<Config>()?;
        let broadcaster = node.static_tf_broadcaster().await?;
        let mut config = params.get();
        loop {
            broadcaster.send(&config.parent_frame, &config.child_frame, &calibration(&config), Time::ZERO)?;
            tracing::info!(
                "Published {} -> {} ({:?})",
                config.parent_frame,
                config.child_frame,
                calibration(&config).rotation.euler_angles()
            );
            config = params.changed().await;
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_are_zyx_euler_angles() {
        let mut c = <Config as bitbots_core::params::Params>::defaults();
        assert!(calibration(&c).rotation.angle() < 1e-12);
        c.offset_x = 0.1;
        c.offset_z = -0.2;
        let (roll, pitch, yaw) = calibration(&c).rotation.euler_angles();
        assert!((roll - 0.1).abs() < 1e-12 && pitch.abs() < 1e-12 && (yaw + 0.2).abs() < 1e-12);
    }
}
