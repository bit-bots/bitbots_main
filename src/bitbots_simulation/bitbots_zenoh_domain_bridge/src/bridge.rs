use std::collections::{HashMap, HashSet, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::{Context, Result};
use tokio::sync::{mpsc, Notify};
use tokio::task::JoinHandle;
use tracing::{debug, info, warn};
use zenoh::liveliness::LivelinessToken;
use zenoh::pubsub::{Publisher, Subscriber};
use zenoh::qos::{CongestionControl, Reliability};
use zenoh::query::{ConsolidationMode, QueryTarget};
use zenoh::sample::{Sample, SampleKind};
use zenoh::{Session, Wait};
use zenoh_ext::{
    AdvancedPublisherBuilderExt, AdvancedSubscriberBuilderExt, CacheConfig, HistoryConfig,
    MissDetectionConfig, RecoveryConfig,
};

use crate::config::{BridgeConfig, RouteTarget};
use crate::liveliness::{
    data_keyexpr, format_entity_token, format_node_token, parse_entity_liveliness, DurabilityKind,
    EntityKind, EntityLiveliness, ReliabilityKind,
};

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct TopicKey {
    src_domain: u32,
    src_topic: String,
    type_name: String,
    type_hash: String,
    durability: DurabilityKind,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct ServiceKey {
    src_domain: u32,
    src_service: String,
    type_name: String,
    type_hash: String,
}

/// Bounded non-blocking drop-oldest queue decoupling Zenoh RX callbacks from async TX tasks.
///
/// Calling `put().wait()` with `CongestionControl::Block` inside a Zenoh subscriber callback
/// blocks Zenoh's transport RX thread; if the router simultaneously blocks writing back to this
/// session (e.g. under multi-robot RGB/mask Image traffic), both sides deadlock. Pushing into
/// this O(1) non-blocking queue ensures the RX thread always drains incoming frames while the
/// consumer receives the freshest samples without unbounded memory growth.
struct DropOldestQueue<T> {
    buf: Mutex<VecDeque<T>>,
    capacity: usize,
    notify: Notify,
    closed: AtomicBool,
    dropped: AtomicU64,
}

impl<T> DropOldestQueue<T> {
    fn new(capacity: usize) -> Self {
        let cap = capacity.max(1);
        Self {
            buf: Mutex::new(VecDeque::with_capacity(cap)),
            capacity: cap,
            notify: Notify::new(),
            closed: AtomicBool::new(false),
            dropped: AtomicU64::new(0),
        }
    }

    /// Push a sample without blocking. Returns `Some(total_dropped)` if an older sample was evicted.
    fn push(&self, item: T) -> Option<u64> {
        if self.closed.load(Ordering::Acquire) {
            return None;
        }
        let mut evicted = None;
        {
            let mut guard = self.buf.lock().unwrap_or_else(|e| e.into_inner());
            if guard.len() >= self.capacity {
                guard.pop_front();
                let count = self.dropped.fetch_add(1, Ordering::Relaxed) + 1;
                evicted = Some(count);
            }
            guard.push_back(item);
        }
        self.notify.notify_one();
        evicted
    }

    async fn pop(&self) -> Option<T> {
        loop {
            let notified = self.notify.notified();
            tokio::pin!(notified);
            notified.as_mut().enable();
            {
                let mut guard = self.buf.lock().unwrap_or_else(|e| e.into_inner());
                if let Some(item) = guard.pop_front() {
                    return Some(item);
                }
            }
            if self.closed.load(Ordering::Acquire) {
                return None;
            }
            notified.await;
        }
    }

    fn close(&self) {
        self.closed.store(true, Ordering::Release);
        self.notify.notify_waiters();
    }
}

enum TopicForwarder {
    /// Direct callback-driven volatile subscriber for BestEffort (non-blocking Drop) topics.
    #[allow(dead_code)]
    VolatileCallback(Subscriber<()>),
    /// Non-blocking callback + async Tokio forwarding task for Reliable volatile topics.
    VolatileAsyncTask {
        _sub: Subscriber<()>,
        queue: Arc<DropOldestQueue<Sample>>,
        handle: JoinHandle<()>,
    },
    /// Async task for TRANSIENT_LOCAL advanced pub/sub with history recovery.
    TransientLocalTask(JoinHandle<()>),
}

struct ActiveTopicBridge {
    sources: HashSet<String>,
    _tokens: Vec<LivelinessToken>,
    forwarder: TopicForwarder,
}

impl ActiveTopicBridge {
    fn stop(self) {
        match self.forwarder {
            TopicForwarder::VolatileCallback(_sub) => {
                // Subscriber undeclares on drop.
            }
            TopicForwarder::VolatileAsyncTask {
                _sub,
                queue,
                handle,
            } => {
                drop(_sub);
                queue.close();
                handle.abort();
            }
            TopicForwarder::TransientLocalTask(handle) => {
                handle.abort();
            }
        }
        // Liveliness tokens undeclare on drop.
    }
}

struct ActiveServiceBridge {
    sources: HashSet<String>,
    _tokens: Vec<LivelinessToken>,
    _tasks: Vec<JoinHandle<()>>,
}

pub fn build_zenoh_config(
    connect_override: Option<&str>,
    mode: &str,
    shm: bool,
) -> Result<zenoh::Config> {
    if let Ok(uri) = std::env::var("ZENOH_SESSION_CONFIG_URI") {
        if !uri.trim().is_empty() {
            info!("Loading Zenoh session config from ZENOH_SESSION_CONFIG_URI={uri}");
            return zenoh::Config::from_file(&uri)
                .map_err(|e| anyhow::anyhow!("Failed to load Zenoh config '{uri}': {e}"));
        }
    }

    let endpoint = connect_override.unwrap_or("tcp/localhost:7447");
    let mut cfg = zenoh::Config::default();
    cfg.insert_json5("mode", &format!(r#""{mode}""#))
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    cfg.insert_json5("connect/endpoints", &format!(r#"["{endpoint}"]"#))
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    if mode == "peer" {
        cfg.insert_json5("listen/endpoints", r#"["tcp/localhost:0"]"#)
            .map_err(|e| anyhow::anyhow!("{e}"))?;
        // Match rmw_zenoh_cpp's peer gossip policy so peers discover each other through the
        // router and use deterministic single-direction connections instead of racing duplicates.
        cfg.insert_json5("scouting/gossip/target", r#"{ peer: ["router"] }"#)
            .map_err(|e| anyhow::anyhow!("{e}"))?;
        cfg.insert_json5(
            "scouting/gossip/autoconnect_strategy",
            r#"{ peer: { to_router: "always", to_peer: "greater-zid" } }"#,
        )
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    }
    cfg.insert_json5("scouting/multicast/enabled", "false")
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    // Match rmw_zenoh_cpp's unicast transport, QoS, and lease settings so multi-robot startup
    // bursts do not drop or desync peer links, and provide enough TX/RX buffering for fragmented
    // multi-robot camera and segmentation-mask frames.
    cfg.insert_json5("transport/unicast/open_timeout", "60000")
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    cfg.insert_json5("transport/unicast/accept_timeout", "60000")
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    cfg.insert_json5("transport/unicast/accept_pending", "10000")
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    cfg.insert_json5("transport/unicast/max_sessions", "10000")
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    cfg.insert_json5("transport/unicast/qos/enabled", "true")
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    cfg.insert_json5("transport/link/tx/lease", "60000")
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    cfg.insert_json5("transport/link/tx/keep_alive", "2")
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    cfg.insert_json5("transport/link/tx/queue/allocation/mode", r#""lazy""#)
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    cfg.insert_json5("transport/link/tx/queue/size/data", "16")
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    cfg.insert_json5("transport/link/rx/buffer_size", "1048576")
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    cfg.insert_json5(
        "transport/link/tx/queue/congestion_control/block/wait_before_close",
        "60000000",
    )
    .map_err(|e| anyhow::anyhow!("{e}"))?;
    if shm {
        // Enable SHM transport so incoming SHM payloads (e.g. camera images) can be
        // forwarded zero-copy across domains without allocating an implicit bridge SHM pool.
        cfg.insert_json5("transport/shared_memory/enabled", "true")
            .map_err(|e| anyhow::anyhow!("{e}"))?;
        cfg.insert_json5("transport/shared_memory/mode", r#""lazy""#)
            .map_err(|e| anyhow::anyhow!("{e}"))?;
        cfg.insert_json5(
            "transport/shared_memory/transport_optimization/enabled",
            "false",
        )
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    } else {
        cfg.insert_json5("transport/shared_memory/enabled", "false")
            .map_err(|e| anyhow::anyhow!("{e}"))?;
    }
    Ok(cfg)
}

pub struct ZenohDomainBridge {
    config: BridgeConfig,
    session: Session,
    zid: String,
    next_entity_id: AtomicU32,
    _node_tokens: Vec<LivelinessToken>,
    topic_bridges: HashMap<TopicKey, ActiveTopicBridge>,
    service_bridges: HashMap<ServiceKey, ActiveServiceBridge>,
}

impl ZenohDomainBridge {
    pub async fn new(config: BridgeConfig) -> Result<Self> {
        let zcfg = build_zenoh_config(
            config.zenoh_connect.as_deref(),
            &config.zenoh_mode,
            config.shm,
        )?;
        let session = zenoh::open(zcfg)
            .await
            .map_err(|e| anyhow::anyhow!("Failed to open Zenoh session: {e}"))?;
        let zid = session.zid().to_string();
        info!(
            "Opened Zenoh domain bridge session zid={zid}, mode={}, express={}, shm={}, domains={:?}, rules={}",
            config.zenoh_mode,
            config.express,
            config.shm,
            config.all_domains(),
            config.rules.len()
        );

        let next_entity_id = AtomicU32::new(1);
        let mut node_tokens = Vec::new();
        for domain in config.all_domains() {
            let eid = next_entity_id.fetch_add(1, Ordering::Relaxed);
            let token_ke = format_node_token(domain, &zid, 0, eid, &config.node_name);
            let tok = session
                .liveliness()
                .declare_token(&token_ke)
                .await
                .map_err(|e| anyhow::anyhow!("Failed to declare NN token '{token_ke}': {e}"))?;
            debug!("Declared node liveliness token: {token_ke}");
            node_tokens.push(tok);
        }

        Ok(Self {
            config,
            session,
            zid,
            next_entity_id,
            _node_tokens: node_tokens,
            topic_bridges: HashMap::new(),
            service_bridges: HashMap::new(),
        })
    }

    pub async fn run(&mut self, dump_liveliness: bool) -> Result<()> {
        // Use a non-blocking callback into an unbounded Tokio channel instead of Zenoh's
        // bounded default FifoChannel. Declaring mirrored tokens inside the consumer loop
        // emits new `@ros2_lv/**` events back to our own subscriber; a bounded channel
        // self-deadlocks once >256 tokens arrive in a startup burst (e.g. 7v7 in-process fakers).
        let (lv_tx, mut lv_rx) = mpsc::unbounded_channel::<(SampleKind, String)>();
        let own_zid_segment = format!("/{}/", self.zid);
        let _liveliness_sub = self
            .session
            .liveliness()
            .declare_subscriber("@ros2_lv/**")
            .history(true)
            .callback(move |sample| {
                let ke = sample.key_expr().as_str();
                if ke.contains(&own_zid_segment) {
                    return;
                }
                let _ = lv_tx.send((sample.kind(), ke.to_string()));
            })
            .await
            .map_err(|e| anyhow::anyhow!("Failed to subscribe to @ros2_lv/**: {e}"))?;

        info!("Zenoh domain bridge running (watching @ros2_lv/**)");

        loop {
            tokio::select! {
                _ = tokio::signal::ctrl_c() => {
                    info!("Received Ctrl-C, shutting down Zenoh domain bridge");
                    break;
                }
                res = lv_rx.recv() => {
                    match res {
                        Some((kind, ke)) => {
                            if dump_liveliness {
                                info!("[liveliness {:?}] {ke}", kind);
                            }
                            if let Err(err) = self.handle_liveliness_sample(kind, &ke).await {
                                warn!("Error handling liveliness token '{ke}': {err:#}");
                            }
                        }
                        None => {
                            warn!("Liveliness channel closed");
                            break;
                        }
                    }
                }
            }
        }

        for (_, bridge) in self.topic_bridges.drain() {
            bridge.stop();
        }
        self.service_bridges.clear();
        Ok(())
    }

    async fn handle_liveliness_sample(&mut self, kind: SampleKind, keyexpr: &str) -> Result<()> {
        let Some(entity) = parse_entity_liveliness(keyexpr) else {
            return Ok(());
        };
        // Ignore our own mirrored liveliness tokens to prevent bridging loops.
        if entity.zid == self.zid {
            return Ok(());
        }

        match entity.kind {
            EntityKind::Publisher => match kind {
                SampleKind::Put => self.on_publisher_put(keyexpr, entity).await?,
                SampleKind::Delete => self.on_publisher_delete(keyexpr, entity),
            },
            EntityKind::ServiceServer => match kind {
                SampleKind::Put => self.on_service_put(keyexpr, entity).await?,
                SampleKind::Delete => self.on_service_delete(keyexpr, entity),
            },
            _ => {}
        }
        Ok(())
    }

    async fn on_publisher_put(
        &mut self,
        source_token: &str,
        entity: EntityLiveliness,
    ) -> Result<()> {
        let targets = self.config.match_targets(entity.domain_id, &entity.topic);
        if targets.is_empty() {
            return Ok(());
        }

        let key = TopicKey {
            src_domain: entity.domain_id,
            src_topic: entity.topic.clone(),
            type_name: entity.type_name.clone(),
            type_hash: entity.type_hash.clone(),
            durability: entity.qos.durability,
        };

        if let Some(existing) = self.topic_bridges.get_mut(&key) {
            existing.sources.insert(source_token.to_string());
            return Ok(());
        }

        let bridge = self
            .spawn_topic_bridge(source_token, &entity, &targets)
            .await
            .with_context(|| {
                format!(
                    "Failed to start topic bridge {}:{} -> {:?}",
                    entity.domain_id, entity.topic, targets
                )
            })?;
        info!(
            "Bridging topic {}:{} ({}, {:?}) -> {} target(s)",
            entity.domain_id,
            entity.topic,
            entity.type_name,
            entity.qos.durability,
            targets.len()
        );
        self.topic_bridges.insert(key, bridge);
        Ok(())
    }

    fn on_publisher_delete(&mut self, source_token: &str, entity: EntityLiveliness) {
        let key = TopicKey {
            src_domain: entity.domain_id,
            src_topic: entity.topic,
            type_name: entity.type_name,
            type_hash: entity.type_hash,
            durability: entity.qos.durability,
        };
        let should_remove = if let Some(existing) = self.topic_bridges.get_mut(&key) {
            existing.sources.remove(source_token);
            existing.sources.is_empty()
        } else {
            false
        };
        if should_remove {
            if let Some(bridge) = self.topic_bridges.remove(&key) {
                bridge.stop();
                info!("Stopped topic bridge {}:{}", key.src_domain, key.src_topic);
            }
        }
    }

    async fn spawn_topic_bridge(
        &self,
        source_token: &str,
        entity: &EntityLiveliness,
        targets: &[RouteTarget],
    ) -> Result<ActiveTopicBridge> {
        let mut tokens = Vec::with_capacity(targets.len() + 1);
        let (congestion, reliability) = match entity.qos.reliability {
            ReliabilityKind::BestEffort => (CongestionControl::Drop, Reliability::BestEffort),
            ReliabilityKind::Reliable => (CongestionControl::Block, Reliability::Reliable),
        };

        // Declare mirrored MP tokens on every target domain
        for target in targets {
            let eid = self.next_entity_id.fetch_add(1, Ordering::Relaxed);
            let mp_ke = format_entity_token(
                target.domain,
                &self.zid,
                0,
                eid,
                EntityKind::Publisher,
                &self.config.node_name,
                &target.topic,
                &entity.type_name,
                &entity.type_hash,
                &entity.qos.raw,
            );
            let tok = self
                .session
                .liveliness()
                .declare_token(&mp_ke)
                .await
                .map_err(|e| anyhow::anyhow!("{e}"))?;
            tokens.push(tok);
        }

        // Declare MS liveliness token on source domain so publisher sees subscription count > 0
        let ms_eid = self.next_entity_id.fetch_add(1, Ordering::Relaxed);
        let ms_ke = format_entity_token(
            entity.domain_id,
            &self.zid,
            0,
            ms_eid,
            EntityKind::Subscriber,
            &self.config.node_name,
            &entity.topic,
            &entity.type_name,
            &entity.type_hash,
            &entity.qos.raw,
        );
        let ms_tok = self
            .session
            .liveliness()
            .declare_token(&ms_ke)
            .await
            .map_err(|e| anyhow::anyhow!("{e}"))?;
        tokens.push(ms_tok);

        let src_ke = data_keyexpr(
            entity.domain_id,
            &entity.topic,
            &entity.type_name,
            &entity.type_hash,
        );

        let forwarder = match entity.qos.durability {
            DurabilityKind::Volatile => {
                let mut pubs: Vec<Publisher<'static>> = Vec::with_capacity(targets.len());
                for target in targets {
                    let dst_ke = data_keyexpr(
                        target.domain,
                        &target.topic,
                        &entity.type_name,
                        &entity.type_hash,
                    );
                    let p = self
                        .session
                        .declare_publisher(dst_ke)
                        .congestion_control(congestion)
                        .reliability(reliability)
                        .express(self.config.express)
                        .await
                        .map_err(|e| anyhow::anyhow!("{e}"))?;
                    pubs.push(p);
                }

                if entity.qos.reliability == ReliabilityKind::BestEffort {
                    // BestEffort uses CongestionControl::Drop, so put().wait() never blocks the
                    // Zenoh RX thread — keep the zero-hop callback fast path (e.g. for /clock).
                    let sub = self
                        .session
                        .declare_subscriber(&src_ke)
                        .callback(move |sample| {
                            let payload = sample.payload();
                            let att = sample.attachment();
                            for p in &pubs {
                                let mut put = p.put(payload.clone());
                                if let Some(a) = att {
                                    put = put.attachment(a.clone());
                                }
                                if let Err(err) = put.wait() {
                                    debug!("Topic forward put error: {err}");
                                }
                            }
                        })
                        .await
                        .map_err(|e| anyhow::anyhow!("{e}"))?;
                    TopicForwarder::VolatileCallback(sub)
                } else {
                    // Reliable uses CongestionControl::Block: decouple Zenoh's RX callback from
                    // TX backpressure via a bounded drop-oldest queue + async task to prevent
                    // circular RX/TX deadlocks under high-bandwidth topics (e.g. multi-robot images).
                    let queue_cap = entity.qos.history_depth.clamp(8, 32);
                    let queue = Arc::new(DropOldestQueue::new(queue_cap));
                    let q_tx = queue.clone();
                    let topic_label = format!("{}:{}", entity.domain_id, entity.topic);
                    let sub = self
                        .session
                        .declare_subscriber(&src_ke)
                        .callback(move |sample| {
                            if let Some(dropped) = q_tx.push(sample) {
                                if dropped == 1 || dropped % 100 == 0 {
                                    warn!(
                                        "Bridge queue full for {topic_label} (cap={queue_cap}); \
                                         dropped oldest sample (total dropped={dropped})"
                                    );
                                }
                            }
                        })
                        .await
                        .map_err(|e| anyhow::anyhow!("{e}"))?;

                    let q_rx = queue.clone();
                    let handle = tokio::spawn(async move {
                        while let Some(sample) = q_rx.pop().await {
                            let payload = sample.payload();
                            let att = sample.attachment();
                            for p in &pubs {
                                let mut put = p.put(payload.clone());
                                if let Some(a) = att {
                                    put = put.attachment(a.clone());
                                }
                                if let Err(err) = put.await {
                                    debug!("Reliable volatile topic forward put error: {err}");
                                }
                            }
                        }
                    });
                    TopicForwarder::VolatileAsyncTask {
                        _sub: sub,
                        queue,
                        handle,
                    }
                }
            }
            DurabilityKind::TransientLocal => {
                let mut adv_pubs = Vec::with_capacity(targets.len());
                for target in targets {
                    let dst_ke = data_keyexpr(
                        target.domain,
                        &target.topic,
                        &entity.type_name,
                        &entity.type_hash,
                    );
                    let p = self
                        .session
                        .declare_publisher(dst_ke)
                        .congestion_control(congestion)
                        .reliability(reliability)
                        .cache(CacheConfig::default().max_samples(entity.qos.history_depth))
                        .sample_miss_detection(
                            MissDetectionConfig::default().heartbeat(Duration::from_millis(500)),
                        )
                        .publisher_detection()
                        .await
                        .map_err(|e| anyhow::anyhow!("{e}"))?;
                    adv_pubs.push(p);
                }

                let session = self.session.clone();
                let task = tokio::spawn(async move {
                    let Ok(sub) = session
                        .declare_subscriber(&src_ke)
                        .history(HistoryConfig::default().detect_late_publishers())
                        .recovery(RecoveryConfig::default().heartbeat())
                        .subscriber_detection()
                        .await
                    else {
                        warn!("Failed to declare advanced subscriber for {src_ke}");
                        return;
                    };
                    while let Ok(sample) = sub.recv_async().await {
                        let payload = sample.payload();
                        let att = sample.attachment();
                        for p in &adv_pubs {
                            let mut put = p.put(payload.clone());
                            if let Some(a) = att {
                                put = put.attachment(a.clone());
                            }
                            if let Err(err) = put.await {
                                debug!("TransientLocal forward put error: {err}");
                            }
                        }
                    }
                });
                TopicForwarder::TransientLocalTask(task)
            }
        };

        let mut sources = HashSet::new();
        sources.insert(source_token.to_string());

        Ok(ActiveTopicBridge {
            sources,
            _tokens: tokens,
            forwarder,
        })
    }

    async fn on_service_put(&mut self, source_token: &str, entity: EntityLiveliness) -> Result<()> {
        let targets = self.config.match_targets(entity.domain_id, &entity.topic);
        if targets.is_empty() {
            return Ok(());
        }

        let key = ServiceKey {
            src_domain: entity.domain_id,
            src_service: entity.topic.clone(),
            type_name: entity.type_name.clone(),
            type_hash: entity.type_hash.clone(),
        };

        if let Some(existing) = self.service_bridges.get_mut(&key) {
            existing.sources.insert(source_token.to_string());
            return Ok(());
        }

        let bridge = self
            .spawn_service_bridge(source_token, &entity, &targets)
            .await
            .with_context(|| {
                format!(
                    "Failed to start service bridge {}:{} -> {:?}",
                    entity.domain_id, entity.topic, targets
                )
            })?;
        info!(
            "Bridging service {}:{} ({}) -> {} target(s)",
            entity.domain_id,
            entity.topic,
            entity.type_name,
            targets.len()
        );
        self.service_bridges.insert(key, bridge);
        Ok(())
    }

    fn on_service_delete(&mut self, source_token: &str, entity: EntityLiveliness) {
        let key = ServiceKey {
            src_domain: entity.domain_id,
            src_service: entity.topic,
            type_name: entity.type_name,
            type_hash: entity.type_hash,
        };
        let should_remove = if let Some(existing) = self.service_bridges.get_mut(&key) {
            existing.sources.remove(source_token);
            existing.sources.is_empty()
        } else {
            false
        };
        if should_remove {
            if let Some(bridge) = self.service_bridges.remove(&key) {
                for t in bridge._tasks {
                    t.abort();
                }
                info!(
                    "Stopped service bridge {}:{}",
                    key.src_domain, key.src_service
                );
            }
        }
    }

    async fn spawn_service_bridge(
        &self,
        source_token: &str,
        entity: &EntityLiveliness,
        targets: &[RouteTarget],
    ) -> Result<ActiveServiceBridge> {
        let mut tokens = Vec::with_capacity(targets.len() + 1);
        let mut tasks = Vec::with_capacity(targets.len());

        let src_ke = data_keyexpr(
            entity.domain_id,
            &entity.topic,
            &entity.type_name,
            &entity.type_hash,
        );
        let timeout = Duration::from_millis(self.config.service_timeout_ms);

        // Declare SC liveliness token on source domain
        let sc_eid = self.next_entity_id.fetch_add(1, Ordering::Relaxed);
        let sc_ke = format_entity_token(
            entity.domain_id,
            &self.zid,
            0,
            sc_eid,
            EntityKind::ServiceClient,
            &self.config.node_name,
            &entity.topic,
            &entity.type_name,
            &entity.type_hash,
            &entity.qos.raw,
        );
        let sc_tok = self
            .session
            .liveliness()
            .declare_token(&sc_ke)
            .await
            .map_err(|e| anyhow::anyhow!("{e}"))?;
        tokens.push(sc_tok);

        for target in targets {
            let dst_ke = data_keyexpr(
                target.domain,
                &target.topic,
                &entity.type_name,
                &entity.type_hash,
            );
            let ss_eid = self.next_entity_id.fetch_add(1, Ordering::Relaxed);
            let ss_ke = format_entity_token(
                target.domain,
                &self.zid,
                0,
                ss_eid,
                EntityKind::ServiceServer,
                &self.config.node_name,
                &target.topic,
                &entity.type_name,
                &entity.type_hash,
                &entity.qos.raw,
            );
            let ss_tok = self
                .session
                .liveliness()
                .declare_token(&ss_ke)
                .await
                .map_err(|e| anyhow::anyhow!("{e}"))?;
            tokens.push(ss_tok);

            let session = self.session.clone();
            let src_ke_clone = src_ke.clone();
            let task = tokio::spawn(async move {
                let Ok(queryable) = session.declare_queryable(&dst_ke).complete(true).await else {
                    warn!("Failed to declare queryable for {dst_ke}");
                    return;
                };
                while let Ok(query) = queryable.recv_async().await {
                    let sess = session.clone();
                    let target_ke = src_ke_clone.clone();
                    // Handle each query concurrently so long-running action get_result calls never block.
                    tokio::spawn(async move {
                        let mut get_builder = sess
                            .get(&target_ke)
                            .target(QueryTarget::AllComplete)
                            .consolidation(ConsolidationMode::None)
                            .timeout(timeout);
                        if let Some(payload) = query.payload() {
                            get_builder = get_builder.payload(payload.clone());
                        }
                        if let Some(att) = query.attachment() {
                            get_builder = get_builder.attachment(att.clone());
                        }
                        let Ok(replies) = get_builder.await else {
                            warn!("Service forward z_get failed for {target_ke}");
                            return;
                        };
                        while let Ok(reply) = replies.recv_async().await {
                            match reply.result() {
                                Ok(sample) => {
                                    let mut r = query
                                        .reply(query.key_expr().clone(), sample.payload().clone());
                                    if let Some(att) = sample.attachment() {
                                        r = r.attachment(att.clone());
                                    }
                                    if let Err(err) = r.await {
                                        debug!("Service reply forward failed: {err}");
                                    }
                                }
                                Err(err_val) => {
                                    let _ = query.reply_err(err_val.payload().clone()).await;
                                }
                            }
                        }
                    });
                }
            });
            tasks.push(task);
        }

        let mut sources = HashSet::new();
        sources.insert(source_token.to_string());

        Ok(ActiveServiceBridge {
            sources,
            _tokens: tokens,
            _tasks: tasks,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::{build_zenoh_config, DropOldestQueue};
    use std::sync::Arc;

    #[test]
    fn build_zenoh_config_accepts_peer_and_client_modes() {
        build_zenoh_config(Some("tcp/localhost:7447"), "peer", false).expect("valid peer config");
        build_zenoh_config(Some("tcp/localhost:7447"), "peer", true)
            .expect("valid peer shm config");
        build_zenoh_config(Some("tcp/localhost:7447"), "client", false)
            .expect("valid client config");
    }

    #[tokio::test]
    async fn drop_oldest_queue_preserves_fifo_within_capacity() {
        let q = DropOldestQueue::new(3);
        assert_eq!(q.push(1), None);
        assert_eq!(q.push(2), None);
        assert_eq!(q.push(3), None);
        assert_eq!(q.pop().await, Some(1));
        assert_eq!(q.pop().await, Some(2));
        assert_eq!(q.pop().await, Some(3));
    }

    #[tokio::test]
    async fn drop_oldest_queue_evicts_oldest_on_overflow() {
        let q = DropOldestQueue::new(2);
        assert_eq!(q.push(10), None);
        assert_eq!(q.push(20), None);
        assert_eq!(q.push(30), Some(1));
        assert_eq!(q.push(40), Some(2));
        assert_eq!(q.pop().await, Some(30));
        assert_eq!(q.pop().await, Some(40));
    }

    #[tokio::test]
    async fn drop_oldest_queue_wakes_and_terminates_on_close() {
        let q = Arc::new(DropOldestQueue::<u32>::new(4));
        let q_waiter = q.clone();
        let waiter = tokio::spawn(async move { q_waiter.pop().await });
        tokio::task::yield_now().await;
        q.close();
        assert_eq!(waiter.await.unwrap(), None);
        // Pushing after close is ignored
        assert_eq!(q.push(99), None);
        assert_eq!(q.pop().await, None);
    }
}
