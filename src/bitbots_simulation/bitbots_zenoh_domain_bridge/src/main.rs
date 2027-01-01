mod bridge;
mod config;
mod liveliness;

use std::path::PathBuf;

use anyhow::Result;
use clap::Parser;
use tracing_subscriber::EnvFilter;

use crate::bridge::ZenohDomainBridge;
use crate::config::BridgeConfig;

#[derive(Debug, Parser)]
#[command(
    name = "zenoh_domain_bridge",
    about = "Zero-deserialization Zenoh-level ROS 2 domain bridge with liveliness mirroring"
)]
struct Cli {
    /// Path to YAML bridge routing configuration file
    config: PathBuf,

    /// Optional Zenoh router endpoint override (e.g. tcp/localhost:7447)
    #[arg(long)]
    connect: Option<String>,

    /// Zenoh session mode ("peer" or "client")
    #[arg(long)]
    mode: Option<String>,

    /// Set Zenoh express flag on forwarded volatile publications (bypasses TX batching)
    #[arg(long)]
    express: Option<bool>,

    /// Enable Zenoh shared memory transport for zero-copy forwarding of SHM payloads
    #[arg(long)]
    shm: Option<bool>,

    /// Log every observed @ros2_lv liveliness token (useful for debugging)
    #[arg(long, default_value_t = false)]
    dump_liveliness: bool,
}

#[tokio::main(flavor = "multi_thread", worker_threads = 4)]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new("info")),
        )
        .init();

    // Ignore ROS 2 launch trailing `--ros-args ...` if invoked via launch_ros Node
    let raw_args: Vec<String> = std::env::args().take_while(|a| a != "--ros-args").collect();
    let cli = Cli::parse_from(raw_args);

    let mut cfg = BridgeConfig::from_file(&cli.config)?;
    if let Some(ep) = cli.connect {
        cfg.zenoh_connect = Some(ep);
    }
    if let Some(mode) = cli.mode {
        cfg.zenoh_mode = mode;
    }
    if let Some(express) = cli.express {
        cfg.express = express;
    }
    if let Some(shm) = cli.shm {
        cfg.shm = shm;
    }

    let mut bridge = ZenohDomainBridge::new(cfg).await?;
    bridge.run(cli.dump_liveliness).await
}
