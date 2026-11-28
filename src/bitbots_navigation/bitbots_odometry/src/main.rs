//! Leg odometry fused with the IMU orientation (port of the former C++ `motion_odometry`).
//!
//! The support foot is the foot with the lowest sole corner (in world orientation from the IMU). When the
//! support foot changes, the odometry is advanced by the step between the feet, using a contact model that
//! rotates each sole around its lowest corner. The translation is propagated around the contact point and the
//! orientation is taken from the IMU.

use anyhow::Result;
use bitbots_core::{
    Node, Params, Qos, Time,
    geometry::{Iso3, iso_to_pose, no_euler_yaw, quat_from_msg},
    msgs::{Msg, biped_interfaces::Phase, geometry_msgs, nav_msgs::Odometry, sensor_msgs::Imu},
    tf::{TfBuffer, TfError},
};
use nalgebra::{Translation3, UnitQuaternion};

#[derive(Params, Clone, Debug)]
struct Config {
    #[param(default = "base_link", read_only)]
    base_link_frame: String,
    #[param(default = "imu_frame", read_only)]
    imu_frame: String,
    #[param(default = "r_sole", read_only)]
    r_sole_frame: String,
    #[param(default = "r_sole_front_left", read_only)]
    r_front_left_corner_frame: String,
    #[param(default = "r_sole_front_right", read_only)]
    r_front_right_corner_frame: String,
    #[param(default = "r_sole_back_left", read_only)]
    r_back_left_corner_frame: String,
    #[param(default = "r_sole_back_right", read_only)]
    r_back_right_corner_frame: String,
    #[param(default = "l_sole", read_only)]
    l_sole_frame: String,
    #[param(default = "l_sole_front_left", read_only)]
    l_front_left_corner_frame: String,
    #[param(default = "l_sole_front_right", read_only)]
    l_front_right_corner_frame: String,
    #[param(default = "l_sole_back_left", read_only)]
    l_back_left_corner_frame: String,
    #[param(default = "l_sole_back_right", read_only)]
    l_back_right_corner_frame: String,
    #[param(default = "odom", read_only)]
    odom_frame: String,
    /// Scaling factor in forward x direction (currently not applied, kept for the robot configurations)
    #[param(default = 1.25, min = 0.5, max = 1.5)]
    x_forward_scaling: f64,
    /// Scaling factor in backward x direction (currently not applied)
    #[param(default = 0.95, min = 0.5, max = 1.5)]
    x_backward_scaling: f64,
    /// Scaling factor in y direction (currently not applied)
    #[param(default = 1.0, min = 0.5, max = 1.5)]
    y_scaling: f64,
    /// Scaling factor for rotation in yaw direction (currently not applied)
    #[param(default = 0.6, min = 0.2, max = 2.5)]
    yaw_scaling: f64,
    /// Should odom tf be published (currently not applied, the tf is always published)
    #[param(default = false)]
    publish_walk_odom_tf: bool,
}

const LEFT_STANCE: i32 = Phase::LEFT_STANCE;
const RIGHT_STANCE: i32 = Phase::RIGHT_STANCE;
const DOUBLE_STANCE: i32 = Phase::DOUBLE_STANCE;

struct MotionOdometry {
    config: Config,
    tf: TfBuffer,
    // Start in left support, as the robot starts standing on the left
    previous_support_state: i32,
    odometry_to_support_foot: Iso3,
    odom_to_base_link: Iso3,
    previous_odom_to_base_link_internal: Iso3,
    previous_imu_orientation_in_base_link: UnitQuaternion<f64>,
}

/// Result of one odometry step
struct Step {
    support_state: i32,
    imu_stamp: Time,
    odometry: Option<(Iso3, Time)>,
}

impl MotionOdometry {
    fn new(config: Config, tf: TfBuffer) -> Self {
        Self {
            config,
            tf,
            previous_support_state: LEFT_STANCE,
            odometry_to_support_foot: Iso3::identity(),
            odom_to_base_link: Iso3::identity(),
            previous_odom_to_base_link_internal: Iso3::identity(),
            previous_imu_orientation_in_base_link: UnitQuaternion::identity(),
        }
    }

    fn latest(&self, target: &str, source: &str) -> Result<(Iso3, Time), TfError> {
        self.tf.lookup_latest(target, source)
    }

    /// Lowest corner of each foot (in world orientation) and the resulting support state
    fn detect_support_foot(&self, imu_rotation: &UnitQuaternion<f64>) -> (Option<String>, Option<String>, i32) {
        let c = &self.config;
        let lowest = |corners: [&String; 4]| {
            let mut best: Option<(String, f64)> = None;
            for corner in corners {
                match self.latest(&c.imu_frame, corner) {
                    Ok((t, _)) => {
                        let z = (imu_rotation * t.translation.vector).z;
                        if best.as_ref().is_none_or(|(_, bz)| z < *bz) {
                            best = Some((corner.clone(), z));
                        }
                    }
                    Err(e) => tracing::warn!("{e}"),
                }
            }
            best
        };
        let right = lowest([
            &c.r_front_left_corner_frame,
            &c.r_front_right_corner_frame,
            &c.r_back_left_corner_frame,
            &c.r_back_right_corner_frame,
        ]);
        let left = lowest([
            &c.l_front_left_corner_frame,
            &c.l_front_right_corner_frame,
            &c.l_back_left_corner_frame,
            &c.l_back_right_corner_frame,
        ]);
        let z_left = left.as_ref().map_or(f64::MAX, |(_, z)| *z);
        let z_right = right.as_ref().map_or(f64::MAX, |(_, z)| *z);
        let state = if z_left < z_right { LEFT_STANCE } else { RIGHT_STANCE };
        (left.map(|(n, _)| n), right.map(|(n, _)| n), state)
    }

    /// Rotation of the sole around its contact corner so that it lies flat on the ground
    fn foot_contact_model(&self, imu: &UnitQuaternion<f64>, sole: &str, corner: &str) -> Result<Iso3, TfError> {
        let (t_sole_corner, _) = self.latest(sole, corner)?;
        let (t_imu_sole, _) = self.latest(&self.config.imu_frame, sole)?;
        let t_world_imu = Iso3::from_parts(Translation3::identity(), *imu);
        let rot_at_corner = t_world_imu * t_imu_sole * t_sole_corner;
        let rot_at_corner = Iso3::from_parts(Translation3::identity(), no_euler_yaw(&rot_at_corner.rotation));
        Ok(t_sole_corner * rot_at_corner.inverse() * t_sole_corner.inverse())
    }

    fn step(&mut self, imu: &Imu) -> Option<Step> {
        let c = self.config.clone();
        let mut target_time = imu.header.as_ref().and_then(|h| h.stamp.as_ref()).map_or(Time::ZERO, Time::from_msg);
        let imu_rotation = quat_from_msg(&imu.orientation.unwrap_or_default());
        let (lowest_l, lowest_r, support_state) = self.detect_support_foot(&imu_rotation);
        let (Some(lowest_l), Some(lowest_r)) = (lowest_l, lowest_r) else {
            tracing::error!("Could not detect support foot");
            return None;
        };
        let mut result = Step { support_state, imu_stamp: target_time, odometry: None };

        // Support foot changed: advance the odometry by the step between the feet
        let switched = (support_state == LEFT_STANCE && self.previous_support_state == RIGHT_STANCE)
            || (support_state == RIGHT_STANCE && self.previous_support_state == LEFT_STANCE);
        if switched {
            let (previous_link, previous_corner, current_link, current_corner) =
                if self.previous_support_state == LEFT_STANCE {
                    (&c.l_sole_frame, &lowest_l, &c.r_sole_frame, &lowest_r)
                } else {
                    (&c.r_sole_frame, &lowest_r, &c.l_sole_frame, &lowest_l)
                };
            let step = (|| -> Result<Iso3, TfError> {
                let (previous_to_current, _) = self.latest(previous_link, current_link)?;
                Ok(self.foot_contact_model(&imu_rotation, previous_link, previous_corner)?.inverse()
                    * previous_to_current
                    * self.foot_contact_model(&imu_rotation, current_link, current_corner)?)
            })();
            match step {
                Ok(mut previous_to_current) => {
                    previous_to_current.translation.vector.z = 0.0;
                    self.odometry_to_support_foot *= previous_to_current;
                }
                Err(e) => {
                    tracing::warn!("Could not get transform between support feet: {e}");
                    return Some(result);
                }
            }
            if support_state != DOUBLE_STANCE {
                self.previous_support_state = support_state;
            }
        }

        let (current_link, current_corner) =
            if support_state == LEFT_STANCE { (&c.l_sole_frame, &lowest_l) } else { (&c.r_sole_frame, &lowest_r) };
        let update = (|| -> Result<Time, TfError> {
            let (current_support_to_base, stamp) = self.latest(current_link, &c.base_link_frame)?;
            let current_support_to_base =
                self.foot_contact_model(&imu_rotation, current_link, current_corner)?.inverse()
                    * current_support_to_base;
            let odom_to_base_link_internal = self.odometry_to_support_foot * current_support_to_base;
            let (rotation_point_in_base_link, _) = self.latest(&c.base_link_frame, current_corner)?;
            let imu_mounting_offset = match self.latest(&c.imu_frame, &c.base_link_frame) {
                Ok((t, _)) => t,
                Err(e) => {
                    tracing::error!("Not able to fuse IMU data with odometry due to a tf problem: {e}");
                    Iso3::identity()
                }
            };
            let imu_orientation_in_base_link = imu_rotation * imu_mounting_offset.rotation;
            let translation = ((self.previous_odom_to_base_link_internal * rotation_point_in_base_link).inverse()
                * (odom_to_base_link_internal * rotation_point_in_base_link))
                .translation;
            let previous_to_current = Iso3::from_parts(
                translation,
                self.previous_imu_orientation_in_base_link.inverse() * imu_orientation_in_base_link,
            );
            let odom_to_rotation_point = self.odom_to_base_link * rotation_point_in_base_link * previous_to_current;
            self.odom_to_base_link = odom_to_rotation_point * rotation_point_in_base_link.inverse();
            self.odom_to_base_link.rotation = imu_orientation_in_base_link;
            self.previous_imu_orientation_in_base_link = imu_orientation_in_base_link;
            self.previous_odom_to_base_link_internal = odom_to_base_link_internal;
            Ok(stamp)
        })();
        match update {
            Ok(stamp) => {
                target_time = stamp;
                result.odometry = Some((self.odom_to_base_link, target_time));
                Some(result)
            }
            Err(e) => {
                tracing::warn!("{e}");
                None
            }
        }
    }
}

async fn run(node: Node) -> Result<()> {
    let config = node.params::<Config>()?.get().as_ref().clone();
    let tf = node.tf().await?;
    let broadcaster = node.tf_broadcaster().await?;
    let odometry_pub = node.publisher::<Odometry>("motion_odometry", Qos::default().depth(1)).await?;
    let support_pub = node.publisher::<Phase>("walk_support_state", Qos::default().depth(1)).await?;
    let imu_sub = node.subscriber::<Imu>("imu/data", Qos::sensor()).await?;
    let mut odometry = MotionOdometry::new(config.clone(), tf);
    let mut imu: Option<Imu> = None;
    let mut timer = node.clock().rate(200.0);
    loop {
        tokio::select! {
            msg = imu_sub.recv() => imu = Some(msg),
            _ = timer.tick() => {
                let Some(imu) = &imu else {
                    tracing::warn!("No IMU data received");
                    continue;
                };
                match odometry.step(imu) {
                    Some(step) => {
                        let mut phase = Phase::new();
                        phase.header = Some(step.imu_stamp.header(""));
                        phase.phase = step.support_state;
                        support_pub.publish(&phase)?;
                        if let Some((iso, stamp)) = step.odometry {
                            broadcaster.send(&config.odom_frame, &config.base_link_frame, &iso, stamp)?;
                            let mut msg = Odometry::new();
                            msg.header = Some(stamp.header(&config.odom_frame));
                            msg.child_frame_id = config.base_link_frame.clone();
                            msg.pose = Some(geometry_msgs::PoseWithCovariance {
                                pose: Some(iso_to_pose(&iso)),
                                ..geometry_msgs::PoseWithCovariance::new()
                            });
                            odometry_pub.publish(&msg)?;
                        }
                    }
                    // A tf problem: wait a moment like the original node
                    None => node.clock().sleep(std::time::Duration::from_secs(1)).await,
                }
            }
        }
    }
}

fn main() -> Result<()> {
    bitbots_core::run("motion_odometry", run)
}

#[cfg(test)]
mod tests {
    use bitbots_core::{Clock, geometry, msgs::foxglove};

    use super::*;

    /// Robot standing upright: feet below base_link, sole corners around the soles
    fn standing_robot(left_x: f64) -> TfBuffer {
        let clock = Clock::sim();
        clock.set_sim_time(Time::from_secs_f64(1.0));
        let tf = TfBuffer::new(clock);
        let joints = vec![
            geometry::frame_transform(
                "base_link",
                "r_sole",
                &Iso3::translation(0.0, -0.1, -0.5),
                Time::from_secs_f64(1.0),
            ),
            geometry::frame_transform(
                "base_link",
                "l_sole",
                &Iso3::translation(left_x, 0.1, -0.49),
                Time::from_secs_f64(1.0),
            ),
        ];
        tf.ingest(&foxglove::FrameTransforms { transforms: joints }, false);
        let mut transforms = vec![geometry::frame_transform("base_link", "imu_frame", &Iso3::identity(), Time::ZERO)];
        for side in ["r", "l"] {
            for (name, x, y) in [
                ("front_left", 0.1, 0.05),
                ("front_right", 0.1, -0.05),
                ("back_left", -0.1, 0.05),
                ("back_right", -0.1, -0.05),
            ] {
                transforms.push(geometry::frame_transform(
                    &format!("{side}_sole"),
                    &format!("{side}_sole_{name}"),
                    &Iso3::translation(x, y, 0.0),
                    Time::ZERO,
                ));
            }
        }
        tf.ingest(&foxglove::FrameTransforms { transforms }, true);
        tf
    }

    #[test]
    fn support_foot_and_step() {
        let config = <Config as bitbots_core::params::Params>::defaults();
        let tf = standing_robot(0.2);
        let mut odom = MotionOdometry::new(config, tf);
        let mut imu = Imu::new();
        imu.orientation = Some(geometry_msgs::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 });
        imu.header = Some(Time::from_secs_f64(1.0).header("imu_frame"));
        // Right foot is lower: right stance; coming from the initial left stance this is a step
        let step = odom.step(&imu).unwrap();
        assert_eq!(step.support_state, RIGHT_STANCE);
        let (iso, _) = step.odometry.unwrap();
        // Step from the left to the right foot moved the odometry backwards by the foot offset
        assert!((iso.translation.x + 0.2).abs() < 1e-6, "{iso:?}");
        assert!(iso.rotation.angle() < 1e-9);
        // Standing still on the same foot does not move the odometry
        let again = odom.step(&imu).unwrap().odometry.unwrap().0;
        assert!((again.translation.vector - iso.translation.vector).norm() < 1e-9);
    }
}
