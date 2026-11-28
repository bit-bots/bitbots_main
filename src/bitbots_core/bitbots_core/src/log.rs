//! Logging: `tracing` events are printed to stderr and published as `foxglove.Log` on `/log`, so they show
//! up in recordings (Foxglove/Lichtblick log panel) and in the web UI.

use std::sync::OnceLock;

use bitbots_msgs::foxglove;
use tokio::sync::mpsc;
use tracing::{Event, Level, Subscriber};
use tracing_subscriber::{EnvFilter, Layer, layer::Context as LayerContext, prelude::*};

use crate::{Node, Time, pubsub::Qos};

pub const LOG_TOPIC: &str = "/log";

struct LogRecord {
    level: Level,
    name: String,
    message: String,
    file: String,
    line: u32,
    stamp: Time,
}

static SENDER: OnceLock<mpsc::UnboundedSender<LogRecord>> = OnceLock::new();
static CLOCK: OnceLock<crate::Clock> = OnceLock::new();
static NODE_NAME: OnceLock<String> = OnceLock::new();

struct PublishLayer;

#[derive(Default)]
struct MessageVisitor(String);

impl tracing::field::Visit for MessageVisitor {
    fn record_debug(&mut self, field: &tracing::field::Field, value: &dyn std::fmt::Debug) {
        use std::fmt::Write;
        if field.name() == "message" {
            let _ = write!(self.0, "{value:?}");
        } else {
            let _ = write!(self.0, " {}={value:?}", field.name());
        }
    }

    fn record_str(&mut self, field: &tracing::field::Field, value: &str) {
        if field.name() == "message" {
            self.0.push_str(value);
        } else {
            self.0.push_str(&format!(" {}={value}", field.name()));
        }
    }
}

impl<S: Subscriber> Layer<S> for PublishLayer {
    fn on_event(&self, event: &Event<'_>, _ctx: LayerContext<'_, S>) {
        let meta = event.metadata();
        // Middleware internals would cause feedback loops and noise
        if meta.target().starts_with("zenoh") || meta.target().starts_with("bitbots_core::log") {
            return;
        }
        let Some(tx) = SENDER.get() else { return };
        let mut visitor = MessageVisitor::default();
        event.record(&mut visitor);
        let stamp = CLOCK.get().map_or(Time::ZERO, crate::Clock::now);
        let _ = tx.send(LogRecord {
            level: *meta.level(),
            name: NODE_NAME.get().cloned().unwrap_or_default(),
            message: visitor.0,
            file: meta.file().unwrap_or_default().to_string(),
            line: meta.line().unwrap_or_default(),
            stamp,
        });
    }
}

fn level_to_foxglove(level: Level) -> i32 {
    match level {
        Level::TRACE | Level::DEBUG => foxglove::log::Level::Debug as i32,
        Level::INFO => foxglove::log::Level::Info as i32,
        Level::WARN => foxglove::log::Level::Warning as i32,
        Level::ERROR => foxglove::log::Level::Error as i32,
    }
}

/// Initializes logging for the process (only the first call has an effect)
pub fn init(node: &Node, level: Option<&str>) {
    let filter = level
        .map(str::to_string)
        .or_else(|| std::env::var(crate::context::env::LOG).ok())
        .unwrap_or_else(|| "info".into());
    let filter =
        EnvFilter::try_new(format!("{filter},zenoh=warn,zenoh_ext=warn")).unwrap_or_else(|_| EnvFilter::new("info"));
    let fmt = tracing_subscriber::fmt::layer().with_target(false).with_writer(std::io::stderr).compact();
    if tracing_subscriber::registry().with(filter).with(fmt).with(PublishLayer).try_init().is_err() {
        return;
    }
    let _ = CLOCK.set(node.clock().clone());
    let _ = NODE_NAME.set(node.fqn().to_string());
    let (tx, mut rx) = mpsc::unbounded_channel::<LogRecord>();
    let _ = SENDER.set(tx);
    let node = node.clone();
    tokio::spawn(async move {
        let Ok(publisher) = node.publisher::<foxglove::Log>(LOG_TOPIC, Qos::default().depth(1000)).await else {
            return;
        };
        while let Some(r) = rx.recv().await {
            let _ = publisher.publish(&foxglove::Log {
                timestamp: Some(r.stamp.to_timestamp()),
                level: level_to_foxglove(r.level),
                message: r.message,
                name: r.name,
                file: r.file,
                line: r.line,
            });
        }
    });
}

/// Initializes logging without a node (tools)
pub fn init_stderr(level: &str) {
    let filter =
        EnvFilter::try_new(format!("{level},zenoh=warn,zenoh_ext=warn")).unwrap_or_else(|_| EnvFilter::new("info"));
    let _ = tracing_subscriber::fmt()
        .with_env_filter(filter)
        .with_target(false)
        .with_writer(std::io::stderr)
        .compact()
        .try_init();
}

/// Emits a log record from another language binding (e.g. Python) with its own node name and location
pub fn emit(level: Level, node: &str, message: &str, file: &str, line: u32) {
    match level {
        Level::ERROR => tracing::error!("[{node}] {message}"),
        Level::WARN => tracing::warn!("[{node}] {message}"),
        Level::INFO => tracing::info!("[{node}] {message}"),
        Level::DEBUG => tracing::debug!("[{node}] {message}"),
        Level::TRACE => tracing::trace!("[{node}] {message}"),
    }
    let _ = (file, line);
}

/// Gives the log publisher a moment to send pending records before exit
pub fn flush() {
    std::thread::yield_now();
}
