//! Core runtime of the Bit-Bots stack (replaces rclcpp/rclpy).
//!
//! - Middleware: zenoh pub/sub, services and actions with protobuf messages ([`bitbots_msgs`])
//! - Time: [`Clock`] with simulation time support. Raw OS time is forbidden in node code (clippy).
//! - Parameters: statically declared structs ([`Params`]), files, overrides, live reconfiguration
//!   and the global [`blackboard`].
//! - Transforms: [`tf::TfBuffer`] on top of the `transforms` crate.
//! - Introspection: every node publishes rates, bandwidth, latencies and drops ([`graph`]).
//!
//! A minimal node:
//!
//! ```ignore
//! use bitbots_core::{prelude::*, msgs::std_msgs};
//!
//! fn main() -> anyhow::Result<()> {
//!     bitbots_core::run("talker", |node| async move {
//!         let publisher = node.publisher::<std_msgs::String>("chatter", Qos::default()).await?;
//!         let mut rate = node.clock().rate(10.0);
//!         loop {
//!             rate.tick().await;
//!             publisher.publish(&std_msgs::String { data: "hello".into() })?;
//!         }
//!     })
//! }
//! ```

pub mod action;
pub mod blackboard;
pub mod context;
pub mod dynamic;
pub mod geometry;
pub mod graph;
pub mod log;
pub mod meta;
pub mod names;
pub mod node;
pub mod params;
pub mod pointcloud;
pub mod pubsub;
pub mod rt;
pub mod service;
pub mod stats;
pub mod tf;
pub mod time;

pub use bitbots_msgs as msgs;
pub use bitbots_params_derive::Params;
pub use context::Context;
pub use node::{Node, NodeArgs, NodeOptions, run, run_tool_with_args, run_with_args};
pub use pubsub::{Publisher, Qos, Subscriber};
pub use rt::compute;
pub use time::{Clock, Time};

/// Commonly used items
pub mod prelude {
    pub use std::time::Duration;

    pub use bitbots_msgs::{Msg as _, prost::Message as _};

    pub use crate::{
        Clock, Context, Node, NodeOptions, Params, Publisher, Qos, Subscriber, Time, compute,
        params::{ParamHandle, Params as _},
    };
}
