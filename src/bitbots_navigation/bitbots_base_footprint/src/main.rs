//! Publishes `base_footprint`: the point on the ground between the feet, oriented like the robot's heading
//! (port of `humanoid_base_footprint`).
//!
//! The support foot is the lower foot. The support state topics of the original node were never received
//! (the subscriptions were not kept alive), so they are only used if `use_support_state` is enabled.

use anyhow::Result;
use bitbots_core::{
    Params, Qos, Time,
    geometry::{Iso3, fused_yaw},
    msgs::biped_interfaces::{self, Phase},
    tf::TfBuffer,
};
use nalgebra::{Translation3, UnitQuaternion};

#[derive(Params, Clone, Debug)]
struct Config {
    #[param(default = "base_link", read_only)]
    base_link_frame: String,
    #[param(default = "base_footprint", read_only)]
    base_footprint_frame: String,
    #[param(default = "r_sole", read_only)]
    r_sole_frame: String,
    #[param(default = "l_sole", read_only)]
    l_sole_frame: String,
    #[param(default = "odom", read_only)]
    odom_frame: String,
    /// Topics with the support foot (`biped_interfaces.Phase`)
    #[param(default = vec!["walk_support_state".to_string()], read_only)]
    support_state_topics: Vec<String>,
    /// Use the support state topics instead of always taking the lower foot as support foot
    #[param(default = false)]
    use_support_state: bool,
    /// Publishing frequency in Hz
    #[param(default = 30.0, min = 1.0, read_only)]
    publish_frequency: f64,
}

/// The base footprint in `base_link` (or `None` if transforms are missing)
fn compute(tf: &TfBuffer, c: &Config, left_support: Option<bool>) -> Option<(Iso3, Time)> {
    let latest = |source: &str| tf.lookup_latest(&c.base_link_frame, source).ok();
    let (_, t_right) = latest(&c.r_sole_frame)?;
    let (_, t_left) = latest(&c.l_sole_frame)?;
    let (_, t_odom) = latest(&c.odom_frame)?;
    let stamp = t_right.min(t_left).min(t_odom);
    let at = |source: &str| tf.lookup(&c.base_link_frame, source, stamp).ok();
    let right = at(&c.r_sole_frame)?;
    let left = at(&c.l_sole_frame)?;
    let odom = at(&c.odom_frame)?;

    let left_is_support = left_support.unwrap_or(right.translation.z >= left.translation.z);
    let (support, non_support) =
        if left_is_support { (&c.l_sole_frame, &c.r_sole_frame) } else { (&c.r_sole_frame, &c.l_sole_frame) };
    let non_support_in_support = tf.lookup(support, non_support, stamp).ok()?;
    let support_to_base_link = tf.lookup(&c.base_link_frame, support, stamp).ok()?;

    // Halfway between the feet on the ground, oriented like base_link without its heading relative to odom
    let yaw = fused_yaw(&odom.rotation);
    let orientation = odom.rotation * UnitQuaternion::from_euler_angles(0.0, 0.0, yaw).inverse();
    let position = nalgebra::Point3::new(
        non_support_in_support.translation.x / 2.0,
        non_support_in_support.translation.y / 2.0,
        0.0,
    );
    let in_base_link = support_to_base_link * position;
    // Like the original, the orientation is used as is (not rotated into base_link)
    Some((Iso3::from_parts(Translation3::new(in_base_link.x, in_base_link.y, in_base_link.z), orientation), stamp))
}

fn main() -> Result<()> {
    bitbots_core::run("base_footprint", |node| async move {
        let config = node.params::<Config>()?.get();
        let tf = node.tf().await?;
        let broadcaster = node.tf_broadcaster().await?;
        let (tx, mut support) = tokio::sync::watch::channel(None::<bool>);
        if config.use_support_state {
            for topic in &config.support_state_topics {
                let sub = node.subscriber::<Phase>(topic, Qos::default().depth(1)).await?;
                let tx = tx.clone();
                tokio::spawn(async move {
                    loop {
                        let msg = sub.recv().await;
                        tx.send_replace(Some(msg.phase == biped_interfaces::Phase::LEFT_STANCE));
                    }
                });
            }
        }
        let mut timer = node.clock().rate(config.publish_frequency);
        let mut last = Time::ZERO;
        loop {
            timer.tick().await;
            let left_support = *support.borrow_and_update();
            if let Some((iso, stamp)) = compute(&tf, &config, left_support)
                && stamp != last
            {
                last = stamp;
                broadcaster.send(&config.base_link_frame, &config.base_footprint_frame, &iso, stamp)?;
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use bitbots_core::{Clock, geometry, msgs::foxglove};

    use super::*;

    #[test]
    fn footprint_between_the_feet() {
        let clock = Clock::sim();
        clock.set_sim_time(Time::from_secs_f64(1.0));
        let tf = TfBuffer::new(clock);
        let t = Time::from_secs_f64(1.0);
        let send = |parent: &str, child: &str, iso: Iso3| {
            tf.ingest(
                &foxglove::FrameTransforms { transforms: vec![geometry::frame_transform(parent, child, &iso, t)] },
                false,
            );
        };
        send("base_link", "r_sole", geometry::iso_2d(0.0, -0.1, 0.0) * Iso3::translation(0.0, 0.0, -0.4));
        send("base_link", "l_sole", geometry::iso_2d(0.1, 0.1, 0.0) * Iso3::translation(0.0, 0.0, -0.38));
        send("odom", "base_link", geometry::iso_2d(1.0, 2.0, 0.7));
        let config = <Config as bitbots_core::params::Params>::defaults();
        let (footprint, stamp) = compute(&tf, &config, None).unwrap();
        assert_eq!(stamp, t);
        // Right foot is lower, so it is the support foot; the footprint is halfway to the left foot
        assert!((footprint.translation.x - 0.05).abs() < 1e-9);
        assert!((footprint.translation.y - 0.0).abs() < 1e-9);
        assert!((footprint.translation.z + 0.4).abs() < 1e-9);
        // No tilt: base_footprint is aligned with base_link
        assert!(footprint.rotation.angle() < 1e-9);
    }
}
