//! Robot state publisher (replaces the ROS `robot_state_publisher`).
//!
//! - Fixed joints of the URDF are published once on the latched `/tf_static`.
//! - Moving joints (revolute, continuous, prismatic, including mimic joints) are published on `/tf` for every
//!   joint state message, stamped with its header stamp.
//! - The URDF itself is published on the latched `robot_description` topic (e.g. for the visualization).

use std::collections::HashMap;

use anyhow::{Context as _, Result};
use bitbots_core::{
    Params, Qos, Time,
    geometry::{Iso3, frame_transform},
    msgs::{foxglove, sensor_msgs, std_msgs},
};
use nalgebra::{Translation3, Unit, UnitQuaternion, Vector3};

#[derive(Params, Clone, Debug)]
struct Config {
    /// URDF file of the robot (empty: the default robot model)
    #[param(default = "", read_only)]
    urdf_file: String,
    /// Joint state input topic
    #[param(default = "joint_states", read_only)]
    joint_states_topic: String,
    /// Prefix of all frame names (e.g. for several robots in one simulation)
    #[param(default = "", read_only)]
    frame_prefix: String,
}

/// A movable joint with everything needed to compute its transform
#[derive(Debug, Clone)]
struct MovingJoint {
    parent: String,
    child: String,
    origin: Iso3,
    axis: Unit<Vector3<f64>>,
    prismatic: bool,
    /// (source joint, multiplier, offset)
    mimic: Option<(String, f64, f64)>,
}

fn origin(pose: &urdf_rs::Pose) -> Iso3 {
    let [x, y, z] = *pose.xyz;
    let [roll, pitch, yaw] = *pose.rpy;
    // URDF rpy are fixed axis XYZ angles, like tf2 setRPY
    Iso3::from_parts(Translation3::new(x, y, z), UnitQuaternion::from_euler_angles(roll, pitch, yaw))
}

impl MovingJoint {
    fn transform(&self, position: f64) -> Iso3 {
        let motion = if self.prismatic {
            Iso3::from_parts(Translation3::from(self.axis.into_inner() * position), UnitQuaternion::identity())
        } else {
            Iso3::from_parts(Translation3::identity(), UnitQuaternion::from_axis_angle(&self.axis, position))
        };
        self.origin * motion
    }
}

struct Model {
    fixed: Vec<(String, String, Iso3)>,
    moving: HashMap<String, MovingJoint>,
}

/// The model of the robot, frame names with `frame_prefix`
fn load_model(robot: &urdf_rs::Robot, frame_prefix: &str) -> Model {
    let mut fixed = Vec::new();
    let mut moving = HashMap::new();
    for joint in &robot.joints {
        let (parent, child) =
            (format!("{frame_prefix}{}", joint.parent.link), format!("{frame_prefix}{}", joint.child.link));
        match joint.joint_type {
            urdf_rs::JointType::Fixed => fixed.push((parent, child, origin(&joint.origin))),
            urdf_rs::JointType::Revolute | urdf_rs::JointType::Continuous | urdf_rs::JointType::Prismatic => {
                let axis = Vector3::from(*joint.axis.xyz);
                moving.insert(
                    joint.name.clone(),
                    MovingJoint {
                        parent,
                        child,
                        origin: origin(&joint.origin),
                        axis: Unit::try_new(axis, 1e-9).unwrap_or(Vector3::x_axis()),
                        prismatic: joint.joint_type == urdf_rs::JointType::Prismatic,
                        mimic: joint
                            .mimic
                            .as_ref()
                            .map(|m| (m.joint.clone(), m.multiplier.unwrap_or(1.0), m.offset.unwrap_or(0.0))),
                    },
                );
            }
            ref other => tracing::warn!("Joint {} of type {other:?} is not supported and ignored", joint.name),
        }
    }
    Model { fixed, moving }
}

/// Transforms of all moving joints for the given joint positions (mimic joints follow their source)
fn joint_transforms<'a>(model: &'a Model, positions: &HashMap<String, f64>) -> Vec<(&'a str, &'a str, Iso3)> {
    let mut out = Vec::with_capacity(model.moving.len());
    for (name, joint) in &model.moving {
        let position = match &joint.mimic {
            Some((source, multiplier, offset)) => positions.get(source).map(|p| p * multiplier + offset),
            None => positions.get(name).copied(),
        };
        if let Some(p) = position {
            out.push((joint.parent.as_str(), joint.child.as_str(), joint.transform(p)));
        }
    }
    out
}

fn main() -> Result<()> {
    bitbots_core::run("robot_state_publisher", |node| async move {
        let config = node.params::<Config>()?.get();
        let urdf_file = if config.urdf_file.is_empty() {
            bitbots_launch::find_package("piplus_description")?.join("urdf/pi_plus_22dof.urdf.xacro")
        } else {
            config.urdf_file.clone().into()
        };
        let text =
            std::fs::read_to_string(&urdf_file).with_context(|| format!("Cannot read {}", urdf_file.display()))?;
        let robot =
            urdf_rs::read_from_string(&text).with_context(|| format!("Invalid URDF {}", urdf_file.display()))?;
        let model = load_model(&robot, &config.frame_prefix);
        tracing::info!("Loaded {}: {} fixed and {} moving joints", robot.name, model.fixed.len(), model.moving.len());

        let description = node.publisher::<std_msgs::String>("robot_description", Qos::latched()).await?;
        description.publish(&std_msgs::String { data: text })?;
        let statics = node.static_tf_broadcaster().await?;
        statics.send_many(
            model.fixed.iter().map(|(parent, child, iso)| frame_transform(parent, child, iso, Time::ZERO)).collect(),
        )?;

        let tf = node.tf_broadcaster().await?;
        let joint_states =
            node.subscriber::<sensor_msgs::JointState>(&config.joint_states_topic, Qos::sensor().depth(10)).await?;
        let mut positions: HashMap<String, f64> = HashMap::new();
        loop {
            let msg = joint_states.recv().await;
            for (name, position) in msg.name.iter().zip(&msg.position) {
                match positions.get_mut(name) {
                    Some(p) => *p = *position,
                    None => {
                        positions.insert(name.clone(), *position);
                    }
                }
            }
            let stamp =
                msg.header.as_ref().and_then(|h| h.stamp.as_ref()).map_or_else(|| node.clock().now(), Time::from_msg);
            let stamp = if stamp.is_zero() { node.clock().now() } else { stamp };
            let transforms: Vec<foxglove::FrameTransform> = joint_transforms(&model, &positions)
                .iter()
                .map(|(parent, child, iso)| frame_transform(parent, child, iso, stamp))
                .collect();
            if !transforms.is_empty() {
                tf.send_many(transforms)?;
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const URDF: &str = r#"<robot name="test">
      <link name="base"/><link name="arm"/><link name="hand"/><link name="slider"/><link name="cam"/>
      <joint name="shoulder" type="revolute"><parent link="base"/><child link="arm"/>
        <origin xyz="0 0 1" rpy="0 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>
      <joint name="wrist" type="revolute"><parent link="arm"/><child link="hand"/>
        <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1"/>
        <mimic joint="shoulder" multiplier="2" offset="0.1"/></joint>
      <joint name="slide" type="prismatic"><parent link="base"/><child link="slider"/>
        <axis xyz="1 0 0"/><limit lower="0" upper="1" effort="1" velocity="1"/></joint>
      <joint name="camera" type="fixed"><parent link="arm"/><child link="cam"/><origin xyz="0 0 0.5" rpy="0 0 1.5707963"/></joint>
    </robot>"#;

    #[test]
    fn joint_kinematics() {
        let model = load_model(&urdf_rs::read_from_string(URDF).unwrap(), "");
        assert_eq!(model.fixed.len(), 1);
        let positions = HashMap::from([("shoulder".to_string(), 0.5), ("slide".to_string(), 0.3)]);
        let tfs: HashMap<&str, Iso3> =
            joint_transforms(&model, &positions).into_iter().map(|(_, c, t)| (c, t)).collect();
        let arm = tfs["arm"];
        assert!((arm.translation.z - 1.0).abs() < 1e-12);
        assert!((arm.rotation.euler_angles().2 - 0.5).abs() < 1e-12);
        assert!((tfs["hand"].rotation.euler_angles().2 - 1.1).abs() < 1e-12, "mimic: 2 * 0.5 + 0.1");
        assert!((tfs["slider"].translation.x - 0.3).abs() < 1e-12);
        assert!((model.fixed[0].2.rotation.euler_angles().2 - std::f64::consts::FRAC_PI_2).abs() < 1e-6);
    }

    #[test]
    fn robot_model_loads() {
        let path = bitbots_launch::find_package("piplus_description").unwrap().join("urdf/pi_plus_22dof.urdf.xacro");
        let model = load_model(&urdf_rs::read_file(path).unwrap(), "r1/");
        assert!(!model.moving.is_empty() && !model.fixed.is_empty());
        assert!(model.moving.values().all(|j| j.parent.starts_with("r1/") && j.child.starts_with("r1/")));
        assert!(model.fixed.iter().all(|(p, c, _)| p.starts_with("r1/") && c.starts_with("r1/")));
    }
}
