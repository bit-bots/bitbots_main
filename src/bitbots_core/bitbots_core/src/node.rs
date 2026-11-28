//! Nodes: the unit of computation with a name, parameters, clock and communication endpoints.

use std::{
    collections::BTreeMap,
    path::PathBuf,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    time::Duration,
};

use anyhow::{Context as _, Result, anyhow};
use bitbots_msgs::{Action, Msg, Service};
use parking_lot::Mutex;
use zenoh::{Wait, liveliness::LivelinessToken};

use crate::{
    action::{ActionClient, ActionServer},
    blackboard::Blackboard,
    context::{Context, ContextOptions},
    names::Resolver,
    params::{ParamHandle, ParamStore, Params, Value, load_param_file, parse_override_value},
    pubsub::{Publisher, Qos, RawPublisher, RawSubscriber, Subscriber},
    service::{ServiceClient, ServiceRequest, ServiceServer},
    stats::NodeStatsRegistry,
    time::Clock,
};

/// Topic on which all nodes publish their introspection statistics
pub const STATS_TOPIC: &str = "/introspection/stats";
/// Statistics window
pub const STATS_PERIOD: Duration = Duration::from_secs(1);

/// Command line arguments of a node (used by the launch system)
#[derive(Debug, Clone, Default, clap::Args)]
pub struct NodeArgs {
    /// Node name (overrides the default name of the executable)
    #[arg(long = "name")]
    pub name: Option<String>,
    /// Namespace of the node
    #[arg(long = "namespace", default_value = "/")]
    pub namespace: String,
    /// Parameter file (YAML), may be given multiple times. Later files override earlier ones.
    #[arg(long = "params-file")]
    pub params_files: Vec<PathBuf>,
    /// Parameter override `name:=value` (value is parsed as YAML), may be given multiple times
    #[arg(short = 'p', long = "param", value_parser = parse_key_value)]
    pub params: Vec<(String, String)>,
    /// Name remapping `from:=to`, may be given multiple times
    #[arg(short = 'r', long = "remap", value_parser = parse_key_value)]
    pub remaps: Vec<(String, String)>,
    /// Use simulation time from /clock
    #[arg(long = "use-sim-time")]
    pub use_sim_time: Option<bool>,
    /// Log filter (e.g. `info` or `warn,bitbots_localization=debug`)
    #[arg(long = "log-level")]
    pub log_level: Option<String>,
    /// Real-time (SCHED_FIFO) priority of the runtime threads (1-99), requires privileges
    #[arg(long = "rt-priority")]
    pub rt_priority: Option<i32>,
    /// CPU cores the node is pinned to, e.g. `2,3`
    #[arg(long = "cpus", value_delimiter = ',')]
    pub cpus: Vec<usize>,
    /// Number of tokio worker threads
    #[arg(long = "worker-threads")]
    pub worker_threads: Option<usize>,
    /// Accept parameters without declaration (used by the blackboard)
    #[arg(long = "allow-undeclared-params", hide = true)]
    pub allow_undeclared_params: bool,
}

fn parse_key_value(s: &str) -> std::result::Result<(String, String), String> {
    s.split_once(":=")
        .map(|(k, v)| (k.trim().to_string(), v.to_string()))
        .ok_or_else(|| format!("expected name:=value, got '{s}'"))
}

/// Options to create a node
#[derive(Debug, Clone, Default)]
pub struct NodeOptions {
    pub name: String,
    pub namespace: String,
    pub params_files: Vec<PathBuf>,
    pub params: Vec<(String, Value)>,
    pub remaps: Vec<(String, String)>,
    /// Implementation language shown in introspection
    pub language: &'static str,
    /// Accept parameters without declaration (used by the blackboard)
    pub allow_undeclared_params: bool,
}

impl NodeOptions {
    pub fn new(name: &str) -> Self {
        Self { name: name.to_string(), namespace: "/".into(), language: "rust", ..Default::default() }
    }

    pub fn from_args(default_name: &str, args: &NodeArgs) -> Self {
        Self {
            name: args.name.clone().unwrap_or_else(|| default_name.to_string()),
            namespace: args.namespace.clone(),
            params_files: args.params_files.clone(),
            params: args.params.iter().map(|(k, v)| (k.clone(), parse_override_value(v))).collect(),
            remaps: args.remaps.clone(),
            language: "rust",
            allow_undeclared_params: args.allow_undeclared_params,
        }
    }

    pub fn param(mut self, name: &str, value: impl Into<Value>) -> Self {
        self.params.push((name.to_string(), value.into()));
        self
    }

    pub fn namespace(mut self, namespace: &str) -> Self {
        self.namespace = namespace.to_string();
        self
    }
}

pub(crate) struct NodeInner {
    ctx: Context,
    resolver: Resolver,
    fqn: String,
    stats: Arc<NodeStatsRegistry>,
    params: Arc<ParamStore>,
    counter: AtomicU64,
    language: &'static str,
    tokens: Mutex<Vec<LivelinessToken>>,
    queryables: Mutex<Vec<zenoh::query::Queryable<()>>>,
    shutdown: tokio_util_shutdown::Shutdown,
}

/// Minimal cancellation token (avoids an extra dependency)
mod tokio_util_shutdown {
    use tokio::sync::watch;

    pub struct Shutdown(watch::Sender<bool>);

    impl Default for Shutdown {
        fn default() -> Self {
            Self(watch::Sender::new(false))
        }
    }

    impl Shutdown {
        pub fn trigger(&self) {
            self.0.send_replace(true);
        }

        pub async fn wait(&self) {
            let mut rx = self.0.subscribe();
            let _ = rx.wait_for(|v| *v).await;
        }
    }
}

/// A node. Cheap to clone (all clones refer to the same node).
#[derive(Clone)]
pub struct Node(pub(crate) Arc<NodeInner>);

impl Node {
    /// Creates a node in the given context. Must be called within a tokio runtime.
    pub async fn new(ctx: &Context, options: NodeOptions) -> Result<Self> {
        let resolver = Resolver::new(&options.namespace, &options.name, &options.remaps)?;
        let fqn = resolver.node_fqn();

        // Startup parameter values: files, then overrides
        let mut startup = BTreeMap::new();
        for file in &options.params_files {
            startup.extend(load_param_file(file, &options.name, &fqn)?);
        }
        for (k, v) in &options.params {
            startup.insert(k.clone(), v.clone());
        }
        startup.remove("use_sim_time");
        let params = ParamStore::new(startup, options.allow_undeclared_params);

        let node = Self(Arc::new(NodeInner {
            ctx: ctx.clone(),
            resolver,
            fqn: fqn.clone(),
            stats: Arc::default(),
            params,
            counter: AtomicU64::new(0),
            language: if options.language.is_empty() { "rust" } else { options.language },
            tokens: Mutex::default(),
            queryables: Mutex::default(),
            shutdown: Default::default(),
        }));
        let token = node.declare_token("node", &fqn, node.0.language, None).await?;
        node.0.tokens.lock().push(token);
        node.serve_params().await?;
        node.spawn_stats();
        Ok(node)
    }

    /// Creates a node with its own context (from the environment)
    pub async fn standalone(name: &str) -> Result<Self> {
        let ctx = Context::from_env().await?;
        Self::new(&ctx, NodeOptions::new(name)).await
    }

    pub fn name(&self) -> &str {
        &self.0.resolver.node_name
    }

    pub fn namespace(&self) -> &str {
        &self.0.resolver.namespace
    }

    /// Fully qualified name (`/namespace/name`)
    pub fn fqn(&self) -> &str {
        &self.0.fqn
    }

    pub fn context(&self) -> &Context {
        &self.0.ctx
    }

    /// The clock of this node (simulation time if enabled). Use it for all time related logic.
    pub fn clock(&self) -> &Clock {
        self.0.ctx.clock()
    }

    /// Resolves a topic/service name relative to this node (namespace, `~/` private names, remaps)
    pub fn resolve(&self, name: &str) -> Result<String> {
        self.0.resolver.resolve(name)
    }

    pub(crate) fn stats(&self) -> &NodeStatsRegistry {
        &self.0.stats
    }

    pub(crate) fn next_entity_counter(&self) -> u64 {
        self.0.counter.fetch_add(1, Ordering::Relaxed)
    }

    pub(crate) async fn declare_token(
        &self,
        kind: &str,
        name: &str,
        type_name: &str,
        id: Option<u64>,
    ) -> Result<LivelinessToken> {
        let key = self.0.ctx.keys().token(kind, &self.0.fqn, name, type_name, id);
        self.0
            .ctx
            .session()
            .liveliness()
            .declare_token(key)
            .await
            .map_err(|e| anyhow!("Failed to declare graph token: {e}"))
    }

    /// Declares a graph token (for language bindings implementing their own endpoints)
    pub async fn declare_graph_token(&self, kind: &str, name: &str, type_name: &str) -> Result<LivelinessToken> {
        self.declare_token(kind, name, type_name, None).await
    }

    /// Whether the graph contains an entity of `kind` (`pub`, `sub`, `srv`, `act`, `node`) with `name`
    pub async fn graph_contains(&self, kind: &str, name: &str) -> bool {
        self.graph_has(kind, name).await
    }

    /// Waits (wall time) until the graph contains an entity
    pub async fn wait_for_graph_entity(&self, kind: &str, name: &str, timeout: Duration) -> bool {
        self.wait_for_graph(kind, name, timeout).await
    }

    /// Whether the graph contains an entity of `kind` with `name`
    pub(crate) async fn graph_has(&self, kind: &str, name: &str) -> bool {
        let keys = self.0.ctx.keys();
        let selector = format!("{}/@/{kind}/*/{}/**", keys.prefix(), crate::names::encode_chunk(name));
        match self.0.ctx.session().liveliness().get(selector).timeout(Duration::from_millis(500)).await {
            Ok(replies) => replies.recv_async().await.is_ok_and(|r| r.result().is_ok()),
            Err(_) => false,
        }
    }

    /// Waits (wall time, these are availability checks) until an entity is in the graph
    #[allow(clippy::disallowed_methods)]
    pub(crate) async fn wait_for_graph(&self, kind: &str, name: &str, timeout: Duration) -> bool {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            if self.graph_has(kind, name).await {
                return true;
            }
            if std::time::Instant::now() >= deadline {
                return false;
            }
            tokio::time::sleep(Duration::from_millis(100)).await;
        }
    }

    // ------------------------------------------------------------------ topics

    pub async fn publisher<T: Msg>(&self, topic: &str, qos: Qos) -> Result<Publisher<T>> {
        Publisher::declare(self, topic, qos).await
    }

    pub async fn subscriber<T: Msg>(&self, topic: &str, qos: Qos) -> Result<Subscriber<T>> {
        Subscriber::declare(self, topic, qos).await
    }

    /// Untyped publisher (tools, Python bindings)
    pub async fn raw_publisher(&self, topic: &str, type_name: &str, qos: Qos) -> Result<RawPublisher> {
        RawPublisher::declare(self, topic, type_name, qos).await
    }

    /// Untyped subscriber (tools, Python bindings). `type_name` `None` accepts any type and wildcards.
    pub async fn raw_subscriber(&self, topic: &str, type_name: Option<&str>, qos: Qos) -> Result<RawSubscriber> {
        RawSubscriber::declare(self, topic, type_name, qos).await
    }

    // ------------------------------------------------------------------ services and actions

    pub async fn service<S: Service>(&self, name: &str) -> Result<ServiceServer<S>> {
        ServiceServer::declare(self, name).await
    }

    /// Serves a service with an async handler in a background task
    pub async fn serve<S, F, Fut>(&self, name: &str, handler: F) -> Result<()>
    where
        S: Service,
        F: Fn(S::Request) -> Fut + Send + Sync + 'static,
        Fut: std::future::Future<Output = Result<S::Response>> + Send,
    {
        let mut server = self.service::<S>(name).await?;
        let node = self.clone();
        tokio::spawn(async move {
            loop {
                tokio::select! {
                    req = server.recv() => {
                        let Some(req): Option<ServiceRequest<S>> = req else { break };
                        match handler(req.request.clone()).await {
                            Ok(resp) => { let _ = req.respond(&resp); }
                            Err(e) => { let _ = req.error(&e.to_string()); }
                        }
                    }
                    () = node.0.shutdown.wait() => break,
                }
            }
        });
        Ok(())
    }

    pub fn client<S: Service>(&self, name: &str) -> Result<ServiceClient<S>> {
        ServiceClient::new(self, name)
    }

    pub async fn action_server<A: Action>(&self, name: &str) -> Result<ActionServer<A>> {
        ActionServer::declare(self, name).await
    }

    pub fn action_client<A: Action>(&self, name: &str) -> Result<ActionClient<A>> {
        ActionClient::new(self, name)
    }

    // ------------------------------------------------------------------ parameters

    /// Declares the parameters of this node as struct `P` (see [`crate::params`])
    pub fn params<P: Params>(&self) -> Result<ParamHandle<P>> {
        self.params_at("")
    }

    /// Declares a parameter struct below a prefix (e.g. for reusable components)
    pub fn params_at<P: Params>(&self, prefix: &str) -> Result<ParamHandle<P>> {
        let handle = ParamHandle::declare(&self.0.params, prefix)?;
        for unknown in self.0.params.unknown_startup_values() {
            tracing::warn!("Parameter '{unknown}' of {} is set but not declared (yet)", self.fqn());
        }
        self.0.params.mark_initialized();
        Ok(handle)
    }

    /// Untyped parameter store (Python bindings, tools)
    pub fn param_store(&self) -> &Arc<ParamStore> {
        &self.0.params
    }

    /// Client for the global parameter blackboard
    pub fn blackboard(&self) -> Blackboard {
        Blackboard::new(self)
    }

    /// Client for the parameters of another node
    pub fn remote_params(&self, node_fqn: &str) -> Blackboard {
        Blackboard::for_node(self, node_fqn)
    }

    async fn serve_params(&self) -> Result<()> {
        let keys = self.0.ctx.keys().clone();
        let session = self.0.ctx.session().clone();
        let mut queryables = Vec::new();
        for op in ["list", "get", "set"] {
            let store = self.0.params.clone();
            let q = session
                .declare_queryable(keys.params(&self.0.fqn, op))
                .callback(move |query| {
                    let request: Value =
                        query.payload().and_then(|p| serde_json::from_slice(&p.to_bytes()).ok()).unwrap_or(Value::Null);
                    let response = match op {
                        "list" => serde_json::json!({"descriptors": store.descriptors(), "values": store.values()}),
                        "get" => {
                            let paths: Vec<String> = request
                                .get("paths")
                                .and_then(|p| serde_json::from_value(p.clone()).ok())
                                .unwrap_or_default();
                            let values: BTreeMap<String, Value> =
                                paths.into_iter().filter_map(|p| store.get(&p).map(|v| (p, v))).collect();
                            serde_json::json!({ "values": values })
                        }
                        _ => {
                            let updates: BTreeMap<String, Value> = request
                                .get("values")
                                .and_then(|p| serde_json::from_value(p.clone()).ok())
                                .unwrap_or_default();
                            serde_json::json!({ "results": store.set(updates) })
                        }
                    };
                    let _ =
                        query.reply(query.key_expr().clone(), serde_json::to_vec(&response).unwrap_or_default()).wait();
                })
                .await
                .map_err(|e| anyhow!("Failed to declare parameter service: {e}"))?;
            queryables.push(q);
        }
        *self.0.queryables.lock() = queryables;

        // Change events
        let mut events = self.0.params.subscribe_events();
        let key = keys.param_events(&self.0.fqn);
        let node = self.clone();
        tokio::spawn(async move {
            loop {
                tokio::select! {
                    changed = events.changed() => {
                        if changed.is_err() { break; }
                        let values = events.borrow_and_update().clone();
                        let payload = serde_json::to_vec(&serde_json::json!({ "values": values })).unwrap_or_default();
                        let _ = session.put(&key, payload).wait();
                    }
                    () = node.0.shutdown.wait() => break,
                }
            }
        });
        Ok(())
    }

    #[allow(clippy::disallowed_methods)]
    fn spawn_stats(&self) {
        let weak = Arc::downgrade(&self.0);
        tokio::spawn(async move {
            let Some(inner) = weak.upgrade() else { return };
            let node = Node(inner);
            let Ok(publisher) =
                node.publisher::<bitbots_msgs::bitbots_core::NodeStats>(STATS_TOPIC, Qos::default().depth(100)).await
            else {
                return;
            };
            drop(node);
            // Statistics describe the real system performance, so they use wall time windows
            let mut interval = tokio::time::interval(STATS_PERIOD);
            interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            interval.tick().await;
            let mut last = std::time::Instant::now();
            loop {
                interval.tick().await;
                let Some(inner) = weak.upgrade() else { return };
                let window = last.elapsed().as_secs_f64();
                last = std::time::Instant::now();
                let stats = inner.stats.snapshot(&inner.fqn, inner.language, window, inner.ctx.clock().now());
                let _ = publisher.publish(&stats);
            }
        });
    }

    /// Stops background tasks of this node
    pub fn shutdown(&self) {
        self.0.shutdown.trigger();
    }

    /// Completes when [`Node::shutdown`] was called
    pub async fn wait_for_shutdown(&self) {
        self.0.shutdown.wait().await;
    }
}

/// Command line of a node executable
#[derive(Debug, clap::Parser)]
struct NodeCli {
    #[command(flatten)]
    node: NodeArgs,
}

/// Runs a node: parses the command line, sets up logging, the tokio runtime (optionally with real-time
/// priority and CPU pinning), the middleware context and the node, then runs `main` until it returns
/// or the process receives SIGINT/SIGTERM.
pub fn run<F, Fut>(default_name: &str, main: F) -> Result<()>
where
    F: FnOnce(Node) -> Fut,
    Fut: std::future::Future<Output = Result<()>>,
{
    let cli = <NodeCli as clap::Parser>::parse();
    run_with_args(default_name, cli.node, main)
}

/// Like [`run`] with already parsed arguments (for executables with additional own arguments)
pub fn run_with_args<F, Fut>(default_name: &str, args: NodeArgs, main: F) -> Result<()>
where
    F: FnOnce(Node) -> Fut,
    Fut: std::future::Future<Output = Result<()>>,
{
    run_impl(default_name, args, false, main)
}

/// Like [`run_with_args`] for observing tools such as the web UI (see [`ContextOptions::tool`])
pub fn run_tool_with_args<F, Fut>(default_name: &str, args: NodeArgs, main: F) -> Result<()>
where
    F: FnOnce(Node) -> Fut,
    Fut: std::future::Future<Output = Result<()>>,
{
    run_impl(default_name, args, true, main)
}

fn run_impl<F, Fut>(default_name: &str, args: NodeArgs, tool: bool, main: F) -> Result<()>
where
    F: FnOnce(Node) -> Fut,
    Fut: std::future::Future<Output = Result<()>>,
{
    let options = NodeOptions::from_args(default_name, &args);
    let runtime = crate::rt::build_runtime(&options.name, args.worker_threads, args.rt_priority, &args.cpus)?;
    runtime.block_on(async move {
        let ctx = Context::new(ContextOptions { use_sim_time: args.use_sim_time, tool, ..Default::default() }).await?;
        let node = Node::new(&ctx, options).await.context("Failed to create node")?;
        crate::log::init(&node, args.log_level.as_deref());
        tracing::info!("Started {} (domain {}, {:?})", node.fqn(), ctx.domain(), ctx.clock());
        let result = tokio::select! {
            r = main(node.clone()) => r,
            () = crate::rt::shutdown_signal() => {
                tracing::info!("Shutting down {}", node.fqn());
                Ok(())
            }
        };
        node.shutdown();
        if let Err(e) = &result {
            tracing::error!("{} failed: {e:#}", node.fqn());
        }
        crate::log::flush();
        result
    })
}
