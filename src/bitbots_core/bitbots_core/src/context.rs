//! Process wide middleware context: zenoh session, domain, clock and shared resources.
//!
//! Several nodes can run in one process (and one context). Communication between them goes through the
//! same zenoh session, which delivers samples locally without serialization over the network stack.

use std::sync::Arc;

use anyhow::{Context as _, Result};
use bitbots_msgs::{Msg, rosgraph_msgs};
use parking_lot::Mutex;
use prost::Message as _;
use zenoh::{Session, Wait};

use crate::{
    names::Keys,
    time::{Clock, Time},
};

/// Environment variables understood by the runtime
pub mod env {
    /// Domain id isolating independent systems on one network (falls back to `ROS_DOMAIN_ID`)
    pub const DOMAIN_ID: &str = "BB_DOMAIN_ID";
    /// Path to a zenoh JSON5 configuration file (must enable `timestamping` for latched topics)
    pub const ZENOH_CONFIG: &str = "BB_ZENOH_CONFIG";
    /// Comma separated zenoh endpoints to connect to (default: the local router). Empty: no router (in-process only).
    pub const ZENOH_CONNECT: &str = "BB_ZENOH_CONNECT";
    /// `1`/`true` to use simulation time from `/clock`
    pub const USE_SIM_TIME: &str = "BB_USE_SIM_TIME";
    /// Log filter (tracing `EnvFilter` syntax), e.g. `info,bitbots_localization=debug`
    pub const LOG: &str = "BB_LOG";
}

/// Default router endpoint (`bb router`)
pub const DEFAULT_ROUTER: &str = "tcp/127.0.0.1:7447";

/// Options of a context
#[derive(Debug, Clone, Default)]
pub struct ContextOptions {
    pub domain: Option<u32>,
    pub use_sim_time: Option<bool>,
    /// Zenoh config to use instead of the default/env configuration
    pub zenoh_config: Option<zenoh::Config>,
    /// Observing tool (CLI, web UI): connects as zenoh client through the router instead of joining the peer
    /// mesh. Graph queries of a new peer miss entities until its direct connections are established, a client
    /// gets complete answers from the router right away. Ignored without a router.
    pub tool: bool,
}

pub(crate) struct ContextInner {
    pub session: Session,
    pub keys: Keys,
    pub domain: u32,
    pub clock: Clock,
    _clock_sub: Mutex<Option<zenoh::pubsub::Subscriber<()>>>,
    pub(crate) tf: tokio::sync::OnceCell<crate::tf::TfBuffer>,
}

/// Process wide middleware context. Cheap to clone.
#[derive(Clone)]
pub struct Context(pub(crate) Arc<ContextInner>);

fn env_flag(name: &str) -> Option<bool> {
    std::env::var(name).ok().map(|v| matches!(v.to_ascii_lowercase().as_str(), "1" | "true" | "yes" | "on"))
}

/// Whether a zenoh endpoint (e.g. `tcp/172.20.1.15:7447`) is on this host: a loopback address or an address of one of
/// the host's interfaces (checked by binding a socket to it)
fn endpoint_is_local(endpoint: &str) -> bool {
    use std::net::{ToSocketAddrs, UdpSocket};
    let address = endpoint.split_once('/').map_or(endpoint, |(_, a)| a);
    let address = address.split('#').next().unwrap_or(address);
    let Ok(resolved) = address.to_socket_addrs() else {
        // Unresolvable: assume local, so the default topology is kept
        return true;
    };
    resolved.into_iter().any(|a| a.ip().is_loopback() || UdpSocket::bind((a.ip(), 0)).is_ok())
}

/// Builds the zenoh configuration from the environment (`tool`: see [`ContextOptions::tool`])
pub fn zenoh_config_from_env(tool: bool) -> Result<zenoh::Config> {
    if let Ok(path) = std::env::var(env::ZENOH_CONFIG) {
        return zenoh::Config::from_file(&path).map_err(|e| anyhow::anyhow!("Invalid zenoh config {path}: {e}"));
    }
    let mut config = zenoh::Config::default();
    let endpoints: Vec<String> = std::env::var(env::ZENOH_CONNECT)
        .map(|v| v.split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect())
        .unwrap_or_else(|_| vec![DEFAULT_ROUTER.to_string()]);
    let set = |config: &mut zenoh::Config, key: &str, value: String| {
        config.insert_json5(key, &value).map_err(|e| anyhow::anyhow!("Invalid zenoh config {key}={value}: {e}"))
    };
    if tool && !endpoints.is_empty() {
        set(&mut config, "mode", "\"client\"".into())?;
        set(&mut config, "connect/endpoints", serde_json::to_string(&endpoints)?)?;
        set(&mut config, "scouting/multicast/enabled", "false".into())?;
        set(&mut config, "timestamping/enabled", "{ router: true, peer: true, client: true }".into())?;
        return Ok(config);
    }
    // A process whose router runs on another host (e.g. a developer machine bound to a robot) cannot be reached
    // directly by the peers there (they only listen on the loopback interface), so it joins as a client and
    // communicates through the router. As a peer, its loopback address would be gossiped to the peers of the
    // other host, which would try to connect to it forever.
    if !endpoints.is_empty() && !endpoints.iter().any(|e| endpoint_is_local(e)) {
        set(&mut config, "mode", "\"client\"".into())?;
        set(&mut config, "connect/endpoints", serde_json::to_string(&endpoints)?)?;
        set(&mut config, "scouting/multicast/enabled", "false".into())?;
        set(&mut config, "connect/timeout_ms", "{ router: -1, peer: -1, client: -1 }".into())?;
        set(&mut config, "connect/exit_on_failure", "{ router: false, peer: false, client: false }".into())?;
        set(&mut config, "timestamping/enabled", "{ router: true, peer: true, client: true }".into())?;
        return Ok(config);
    }
    // Same topology as rmw_zenoh: peers find each other through the router (gossip) and connect directly
    // on the same host. The router forwards between peers that are not directly connected (e.g. other
    // hosts). Multicast scouting is disabled to avoid cross-talk between robots.
    set(&mut config, "mode", "\"peer\"".into())?;
    set(&mut config, "connect/endpoints", serde_json::to_string(&endpoints)?)?;
    set(&mut config, "listen/endpoints", "[\"tcp/127.0.0.1:0\"]".into())?;
    set(&mut config, "scouting/multicast/enabled", "false".into())?;
    set(&mut config, "scouting/gossip/enabled", "true".into())?;
    set(
        &mut config,
        "scouting/gossip/target",
        "{ router: [\"router\", \"peer\"], peer: [\"router\", \"peer\"] }".into(),
    )?;
    set(&mut config, "scouting/gossip/autoconnect", "{ router: [], peer: [\"router\", \"peer\"] }".into())?;
    // Keep retrying to connect to the router in the background instead of failing at startup
    set(&mut config, "connect/timeout_ms", "{ router: -1, peer: -1, client: 0 }".into())?;
    set(&mut config, "connect/exit_on_failure", "{ router: false, peer: false, client: true }".into())?;
    // Needed by latched topics (zenoh-ext advanced publishers)
    set(&mut config, "timestamping/enabled", "{ router: true, peer: true, client: true }".into())?;
    // Large messages (images) are sent through shared memory between processes on the same host
    set(&mut config, "transport/shared_memory/enabled", "true".into())?;
    Ok(config)
}

/// Waits until the session is connected to a router (like rmw_zenoh), so discovery works from the start
#[allow(clippy::disallowed_methods)] // Connection checks run in wall time
async fn wait_for_router(session: &Session) {
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(3);
    loop {
        if session.info().routers_zid().await.next().is_some() {
            // Give the router a moment to forward the existing declarations
            tokio::time::sleep(std::time::Duration::from_millis(50)).await;
            return;
        }
        if std::time::Instant::now() >= deadline {
            tracing::warn!(
                "Not connected to a zenoh router, other processes will not be discovered. Start one with `bb router`."
            );
            return;
        }
        tokio::time::sleep(std::time::Duration::from_millis(20)).await;
    }
}

impl Context {
    pub async fn new(options: ContextOptions) -> Result<Self> {
        let domain = options
            .domain
            .or_else(|| std::env::var(env::DOMAIN_ID).ok().and_then(|v| v.parse().ok()))
            .or_else(|| std::env::var("ROS_DOMAIN_ID").ok().and_then(|v| v.parse().ok()))
            .unwrap_or(0);
        let use_sim_time = options.use_sim_time.or_else(|| env_flag(env::USE_SIM_TIME)).unwrap_or(false);
        let custom_config = options.zenoh_config.is_some();
        let config = match options.zenoh_config {
            Some(c) => c,
            None => zenoh_config_from_env(options.tool)?,
        };
        let session = zenoh::open(config).await.map_err(|e| anyhow::anyhow!("Failed to open zenoh session: {e}"))?;
        let standalone = std::env::var(env::ZENOH_CONNECT).is_ok_and(|v| v.trim().is_empty());
        if !custom_config && !standalone {
            wait_for_router(&session).await;
        }
        let keys = Keys::new(domain);
        let clock = if use_sim_time { Clock::sim() } else { Clock::system() };

        let clock_sub = if use_sim_time {
            let c = clock.clone();
            let sub = session
                .declare_subscriber(keys.topic("/clock"))
                .callback(move |sample| {
                    let bytes = sample.payload().to_bytes();
                    if let Ok(msg) = rosgraph_msgs::Clock::decode(bytes.as_ref())
                        && let Some(t) = msg.clock.as_ref()
                    {
                        c.set_sim_time(Time::from_msg(t));
                    }
                })
                .wait()
                .map_err(|e| anyhow::anyhow!("{e}"))?;
            Some(sub)
        } else {
            None
        };

        Ok(Self(Arc::new(ContextInner {
            session,
            keys,
            domain,
            clock,
            _clock_sub: Mutex::new(clock_sub),
            tf: tokio::sync::OnceCell::new(),
        })))
    }

    /// Context with options from the environment
    pub async fn from_env() -> Result<Self> {
        Self::new(ContextOptions::default()).await
    }

    /// In-process context for tests (no network, system or simulation time)
    pub async fn local(use_sim_time: bool) -> Result<Self> {
        let mut config = zenoh::Config::default();
        config.insert_json5("mode", "\"peer\"").map_err(|e| anyhow::anyhow!("{e}"))?;
        config.insert_json5("scouting/multicast/enabled", "false").map_err(|e| anyhow::anyhow!("{e}"))?;
        config.insert_json5("listen/endpoints", "[]").map_err(|e| anyhow::anyhow!("{e}"))?;
        config.insert_json5("connect/endpoints", "[]").map_err(|e| anyhow::anyhow!("{e}"))?;
        config
            .insert_json5("timestamping/enabled", "{ router: true, peer: true, client: true }")
            .map_err(|e| anyhow::anyhow!("{e}"))?;
        // Unique domain so parallel tests do not interfere
        let domain = 1_000_000 + (std::process::id() % 1_000_000);
        Self::new(ContextOptions {
            domain: Some(domain),
            use_sim_time: Some(use_sim_time),
            zenoh_config: Some(config),
            tool: false,
        })
        .await
        .context("Failed to create local context")
    }

    pub fn session(&self) -> &Session {
        &self.0.session
    }

    pub fn keys(&self) -> &Keys {
        &self.0.keys
    }

    pub fn domain(&self) -> u32 {
        self.0.domain
    }

    pub fn clock(&self) -> &Clock {
        &self.0.clock
    }

    /// Publishes a simulation time (used by simulators and the player)
    pub fn publish_clock(&self, time: Time) -> Result<()> {
        let msg = rosgraph_msgs::Clock { clock: Some(time.to_msg()) };
        self.0
            .session
            .put(self.0.keys.topic("/clock"), msg.encode_to_vec())
            .encoding(zenoh::bytes::Encoding::APPLICATION_PROTOBUF.with_schema(rosgraph_msgs::Clock::TYPE_NAME))
            .wait()
            .map_err(|e| anyhow::anyhow!("{e}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn local_and_remote_endpoints() {
        assert!(endpoint_is_local("tcp/127.0.0.1:7447"));
        assert!(endpoint_is_local("tcp/localhost:7447"));
        assert!(endpoint_is_local("tcp/[::1]:7447"));
        // Documentation address range (RFC 5737), never assigned to an interface
        assert!(!endpoint_is_local("tcp/192.0.2.1:7447"));
    }
}
