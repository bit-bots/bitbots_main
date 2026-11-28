//! Global parameter blackboard.
//!
//! Holds the global configuration loaded from the given parameter files (`--params-file`, ROS 2 style or
//! plain YAML) and overrides (`-p`), and serves it with the standard parameter protocol. Unlike regular
//! nodes it accepts values that are not declared, so any node, tool or the web UI can read and change
//! them at runtime (see `bitbots_core::blackboard`).

use anyhow::Result;
use clap::Parser;

#[derive(Parser)]
struct Args {
    #[command(flatten)]
    node: bitbots_core::NodeArgs,
}

fn main() -> Result<()> {
    let mut args = Args::parse().node;
    args.allow_undeclared_params = true;
    bitbots_core::run_with_args("parameter_blackboard", args, |node| async move {
        let values = node.param_store().descriptors().len();
        tracing::info!("Blackboard {} serves {values} values", node.fqn());
        node.wait_for_shutdown().await;
        Ok(())
    })
}
