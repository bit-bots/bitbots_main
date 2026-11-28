//! Interface definitions of the Bit-Bots stack.
//!
//! All types are generated from the protobuf schemas in `proto/`. Every message implements [`Msg`],
//! services implement [`Service`] and actions implement [`Action`]. The [`descriptor_pool`] contains
//! the runtime reflection information of all types, which is used for dynamic tools (echo, recording, web UI).

#![allow(clippy::all, clippy::pedantic, missing_docs)]

use std::sync::OnceLock;

use prost_reflect::DescriptorPool;

/// A message that can be sent over the middleware
pub trait Msg: prost::Message + Default + Clone + Send + Sync + 'static {
    /// Fully qualified protobuf name (e.g. `geometry_msgs.PoseStamped`)
    const TYPE_NAME: &'static str;

    /// Stamp of the header (or Foxglove `timestamp`) in nanoseconds, if the message has one.
    /// Used to measure the age of data along the pipeline.
    #[inline]
    fn stamp_ns(&self) -> Option<i64> {
        None
    }

    /// Creates a message with the default values declared in the interface definition
    /// (`bitbots.default_value` / `bitbots.fixed_len`). Prefer this over `Default::default()`.
    fn new() -> Self {
        Self::default()
    }
}

/// A request/response interface
pub trait Service: 'static {
    const TYPE_NAME: &'static str;
    type Request: Msg;
    type Response: Msg;
}

/// A long-running goal with feedback and a final result
pub trait Action: 'static {
    const TYPE_NAME: &'static str;
    type Goal: Msg;
    type Result: Msg;
    type Feedback: Msg;
}

// Generated message modules (one per protobuf package)
include!(concat!(env!("OUT_DIR"), "/_includes.rs"));
// Generated trait implementations and constants
include!(concat!(env!("OUT_DIR"), "/_impls.rs"));

/// Serialized `FileDescriptorSet` of all interfaces (including custom options and source info)
pub const FILE_DESCRIPTOR_SET: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/bitbots_msgs.fds"));

/// Reflection information of all interfaces
pub fn descriptor_pool() -> &'static DescriptorPool {
    static POOL: OnceLock<DescriptorPool> = OnceLock::new();
    POOL.get_or_init(|| DescriptorPool::decode(FILE_DESCRIPTOR_SET).expect("Invalid embedded descriptor set"))
}

#[cfg(feature = "python")]
pub mod py;

pub use prost;

/// Well known protobuf types (e.g. `Timestamp`), at the path matching their protobuf package
pub mod google {
    pub mod protobuf {
        pub use prost_types::*;
    }
}

impl Msg for prost_types::Timestamp {
    const TYPE_NAME: &'static str = "google.protobuf.Timestamp";
}

impl Msg for prost_types::Duration {
    const TYPE_NAME: &'static str = "google.protobuf.Duration";
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constants_and_defaults() {
        assert_eq!(bitbots_msgs::RobotControlState::FALLEN, 2);
        let goal = bitbots_msgs::kick::Goal::new();
        assert_eq!(goal.timeout, -1.0);
        let pose = geometry_msgs::PoseWithCovariance::new();
        assert_eq!(pose.covariance.len(), 36);
    }

    #[test]
    fn stamps() {
        let mut msg = geometry_msgs::PoseStamped::default();
        assert_eq!(msg.stamp_ns(), None);
        msg.header = Some(std_msgs::Header {
            stamp: Some(builtin_interfaces::Time { sec: 2, nanosec: 5 }),
            frame_id: "map".into(),
        });
        assert_eq!(msg.stamp_ns(), Some(2_000_000_005));
    }

    #[test]
    fn reflection() {
        let pool = descriptor_pool();
        assert!(pool.get_message_by_name("foxglove.FrameTransforms").is_some());
        assert_eq!(<bitbots_localization::ResetFilter as Service>::TYPE_NAME, "bitbots_localization.ResetFilter");
        assert_eq!(<bitbots_msgs::PlayAnimation as Action>::TYPE_NAME, "bitbots_msgs.PlayAnimation");
    }
}
