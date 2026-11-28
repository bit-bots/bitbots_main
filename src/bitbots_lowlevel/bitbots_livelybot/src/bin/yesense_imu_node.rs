//! Yesense IMU driver (port of `yesense_imu_node`): publishes `imu/data` (`sensor_msgs.Imu`) for every frame.
//!
//! - Orientation from the Euler angles of the IMU (roll, pitch, yaw like `tf2::Quaternion::setRPY`), angular
//!   velocity converted from deg/s to rad/s, acceleration in m/s².
//! - The covariance diagonals are set to the configured standard deviations (like the original).
//! - The port is opened again every 5 s until it is available.
//!
//! Not ported (unused by the stack, available at the tag `ros2-migration-basis`): the configuration commands of
//! the IMU (baud rate, frequency, output content, ...), the raw `yesense/*` topics, GNSS output, the pose, path and
//! marker debug topics.

use std::{io::Read, time::Duration};

use anyhow::Result;
use bitbots_core::{
    Params, Qos,
    msgs::{geometry_msgs, sensor_msgs},
};
use bitbots_livelybot::{
    serial,
    yesense::{Event, ImuValues, Parser},
};
use nalgebra::UnitQuaternion;

#[derive(Params, Clone, Debug)]
struct Config {
    /// Serial port the Yesense IMU is connected to
    #[param(default = "/dev/ttyS7", read_only)]
    yesense_port: String,
    /// Serial baud rate of the IMU
    #[param(default = 460800, read_only)]
    yesense_baudrate: i64,
    /// Frame id of the published IMU messages
    #[param(default = "imu_frame", read_only)]
    frame_id: String,
    /// Value of the linear acceleration covariance diagonal
    #[param(default = 0.0, min = 0.0, max = 100.0, read_only)]
    linear_acceleration_stddev: f64,
    /// Value of the angular velocity covariance diagonal
    #[param(default = 0.0, min = 0.0, max = 100.0, read_only)]
    angular_velocity_stddev: f64,
    /// Value of the orientation covariance diagonal
    #[param(default = 0.0, min = 0.0, max = 100.0, read_only)]
    orientation_stddev: f64,
}

fn diagonal(value: f64) -> Vec<f64> {
    vec![value, 0.0, 0.0, 0.0, value, 0.0, 0.0, 0.0, value]
}

/// IMU message of the decoded values (`publish_imu`)
fn imu_message(v: &ImuValues, header: bitbots_core::msgs::std_msgs::Header, c: &Config) -> sensor_msgs::Imu {
    let rad = |deg: f32| deg as f64 / 180.0 * std::f64::consts::PI;
    let q = UnitQuaternion::from_euler_angles(rad(v.roll), rad(v.pitch), rad(v.yaw));
    sensor_msgs::Imu {
        header: Some(header),
        orientation: Some(geometry_msgs::Quaternion { x: q.i, y: q.j, z: q.k, w: q.w }),
        orientation_covariance: diagonal(c.orientation_stddev),
        angular_velocity: Some(geometry_msgs::Vector3 { x: rad(v.gyro[0]), y: rad(v.gyro[1]), z: rad(v.gyro[2]) }),
        angular_velocity_covariance: diagonal(c.angular_velocity_stddev),
        linear_acceleration: Some(geometry_msgs::Vector3 {
            x: v.accel[0] as f64,
            y: v.accel[1] as f64,
            z: v.accel[2] as f64,
        }),
        linear_acceleration_covariance: diagonal(c.linear_acceleration_stddev),
    }
}

fn main() -> Result<()> {
    bitbots_core::run("yesense_imu_node", |node| async move {
        let config = node.params::<Config>()?.get();
        let publisher = node.publisher::<sensor_msgs::Imu>("imu/data", Qos::sensor().depth(2)).await?;
        let file = loop {
            match serial::open_raw(&config.yesense_port, config.yesense_baudrate as u32) {
                Ok(f) => break f,
                Err(e) => {
                    tracing::info!("Unable to open serial port: {e:#}. Trying again in 5 seconds.");
                    node.clock().sleep(Duration::from_secs(5)).await;
                }
            }
        };
        tracing::info!("Serial port: {} initialized and opened.", config.yesense_port);
        let clock = node.clock().clone();
        let reader = tokio::task::spawn_blocking(move || -> Result<()> {
            let mut file = file;
            let mut parser = Parser::default();
            let mut buf = [0u8; 4096];
            let mut last_warning = f64::MIN;
            loop {
                let n = match file.read(&mut buf) {
                    Ok(0) => continue,
                    Ok(n) => n,
                    Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                    Err(e) => return Err(anyhow::anyhow!("Reading the IMU failed: {e}")),
                };
                let mut result = Ok(());
                parser.push(&buf[..n], |event| match event {
                    Event::Frame(values) => {
                        let msg = imu_message(&values, clock.now().header(config.frame_id.clone()), &config);
                        if let Err(e) = publisher.publish(&msg) {
                            result = Err(e);
                        }
                    }
                    Event::FramesLost { previous, current } => {
                        let now = clock.now().as_secs_f64();
                        if now - last_warning >= 1.0 {
                            last_warning = now;
                            tracing::warn!("Frame lost: prev_TID: {previous}, cur_TID: {current}");
                        }
                    }
                    Event::ChecksumError { tid } => tracing::warn!("Error checksum, TID: {tid}"),
                });
                result?;
            }
        });
        // The reader only returns on errors; the node is restarted by the launch file
        reader.await?
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn orientation_from_euler_angles() {
        let config = <Config as bitbots_core::params::Params>::defaults();
        let values = ImuValues { roll: 0.0, pitch: 0.0, yaw: 90.0, gyro: [0.0, 0.0, 180.0], ..Default::default() };
        let msg = imu_message(&values, Default::default(), &config);
        let q = msg.orientation.unwrap();
        assert!(
            (q.z - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-9
                && (q.w - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-9
        );
        assert!((msg.angular_velocity.unwrap().z - std::f64::consts::PI).abs() < 1e-6);
        assert_eq!(msg.orientation_covariance.len(), 9);
    }
}
