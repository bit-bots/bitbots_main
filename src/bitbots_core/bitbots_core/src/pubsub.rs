//! Topics: publishers and subscribers.
//!
//! Subscribers buffer samples in a bounded queue (dropping the oldest sample when full, like ROS
//! "keep last" QoS) and decode them only when the node takes them, so the zenoh receive threads stay
//! short. Every received sample updates the introspection statistics.

use std::{
    collections::VecDeque,
    marker::PhantomData,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
};

use anyhow::{Result, anyhow};
use bitbots_msgs::Msg;
use parking_lot::Mutex;
use tokio::sync::Notify;
use zenoh::{
    Wait,
    bytes::{Encoding, ZBytes},
    liveliness::LivelinessToken,
    qos::{CongestionControl, Priority, Reliability},
};
use zenoh_ext::{AdvancedPublisherBuilderExt, AdvancedSubscriberBuilderExt, CacheConfig, HistoryConfig};

use crate::{
    Node,
    meta::{self, SampleMeta},
    stats::{PublisherStats, SubscriberStats},
    time::{Clock, Time, wall_now},
};

/// Received payloads up to this size are copied out of the receive buffer of zenoh (see the subscriber callback)
const COPY_PAYLOAD_MAX: usize = 64 * 1024;

/// Quality of service of a publisher or subscriber
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Qos {
    /// Queue depth of subscribers (older samples are dropped when the node does not keep up)
    pub depth: usize,
    /// Reliable transport (retransmission on loss). Best effort is preferable for high rate sensor data.
    pub reliable: bool,
    /// Transport priority (lower latency under load for higher priorities)
    pub priority: Priority,
    /// Send immediately without batching (lower latency, more overhead)
    pub express: bool,
    /// Late subscribers receive the last sample (like ROS transient local)
    pub latched: bool,
    /// Block the publisher instead of dropping samples when the network is congested
    pub block_when_congested: bool,
}

impl Default for Qos {
    fn default() -> Self {
        Self {
            depth: 10,
            reliable: true,
            priority: Priority::Data,
            express: false,
            latched: false,
            block_when_congested: false,
        }
    }
}

impl Qos {
    /// High rate sensor data: only the newest sample matters
    pub fn sensor() -> Self {
        Self { depth: 1, reliable: false, express: true, ..Default::default() }
    }

    /// Commands for the control loop: lowest latency, highest priority
    pub fn control() -> Self {
        Self { depth: 1, priority: Priority::RealTime, express: true, ..Default::default() }
    }

    /// State that late joiners need (maps, robot description, static transforms)
    pub fn latched() -> Self {
        Self { depth: 1, latched: true, block_when_congested: true, ..Default::default() }
    }

    pub fn depth(mut self, depth: usize) -> Self {
        self.depth = depth.max(1);
        self
    }

    pub fn reliable(mut self, reliable: bool) -> Self {
        self.reliable = reliable;
        self
    }

    pub fn priority(mut self, priority: Priority) -> Self {
        self.priority = priority;
        self
    }

    pub fn express(mut self, express: bool) -> Self {
        self.express = express;
        self
    }

    pub fn latched_flag(mut self, latched: bool) -> Self {
        self.latched = latched;
        self
    }
}

/// Encoding announcing the protobuf type of the payload
pub fn encoding_for(type_name: &str) -> Encoding {
    Encoding::APPLICATION_PROTOBUF.with_schema(type_name.to_string())
}

/// Protobuf type name from a sample encoding
pub fn type_from_encoding(encoding: &Encoding) -> Option<String> {
    let s = encoding.to_string();
    s.split_once(';').map(|(_, schema)| schema.to_string())
}

enum ZPublisher {
    Plain(zenoh::pubsub::Publisher<'static>),
    Latched(zenoh_ext::AdvancedPublisher<'static>),
}

struct RawPublisherInner {
    zpub: ZPublisher,
    seq: AtomicU64,
    id: u64,
    topic: String,
    type_name: String,
    stats: Arc<PublisherStats>,
    _token: LivelinessToken,
}

/// Untyped publisher of encoded messages
#[derive(Clone)]
pub struct RawPublisher(Arc<RawPublisherInner>);

impl RawPublisher {
    pub(crate) async fn declare(node: &Node, topic: &str, type_name: &str, qos: Qos) -> Result<Self> {
        let topic = node.resolve(topic)?;
        let ctx = node.context();
        let session = ctx.session();
        let key = ctx.keys().topic(&topic);
        let id = meta::publisher_id(node.fqn(), &topic, node.next_entity_counter());
        let builder = session
            .declare_publisher(key)
            .encoding(encoding_for(type_name))
            .priority(qos.priority)
            .express(qos.express)
            .reliability(if qos.reliable { Reliability::Reliable } else { Reliability::BestEffort })
            .congestion_control(if qos.block_when_congested {
                CongestionControl::Block
            } else {
                CongestionControl::Drop
            });
        let zpub = if qos.latched {
            ZPublisher::Latched(
                builder
                    .cache(CacheConfig::default().max_samples(qos.depth))
                    .publisher_detection()
                    .await
                    .map_err(|e| anyhow!("Failed to declare publisher on {topic}: {e}"))?,
            )
        } else {
            ZPublisher::Plain(builder.await.map_err(|e| anyhow!("Failed to declare publisher on {topic}: {e}"))?)
        };
        let token = node.declare_token("pub", &topic, type_name, Some(id)).await?;
        let stats = Arc::new(PublisherStats::new(&topic, type_name, id));
        node.stats().add_publisher(stats.clone());
        Ok(Self(Arc::new(RawPublisherInner {
            zpub,
            seq: AtomicU64::new(0),
            id,
            topic,
            type_name: type_name.to_string(),
            stats,
            _token: token,
        })))
    }

    /// Publishes an encoded message. `stamp_ns` is the header stamp (for latency measurements).
    /// Does not block unless the QoS requests blocking on congestion.
    pub fn publish_bytes(&self, payload: impl Into<ZBytes>, stamp_ns: Option<i64>) -> Result<()> {
        let payload: ZBytes = payload.into();
        let len = payload.len();
        let meta = SampleMeta {
            seq: self.0.seq.fetch_add(1, Ordering::Relaxed),
            send_wall_ns: wall_now().as_nanos(),
            stamp_ns,
            publisher_id: self.0.id,
        };
        let attachment = ZBytes::from(meta.encode().to_vec());
        let result = match &self.0.zpub {
            ZPublisher::Plain(p) => p.put(payload).attachment(attachment).wait(),
            ZPublisher::Latched(p) => p.put(payload).attachment(attachment).wait(),
        };
        result.map_err(|e| anyhow!("Publishing on {} failed: {e}", self.0.topic))?;
        self.0.stats.record(len);
        Ok(())
    }

    pub fn topic(&self) -> &str {
        &self.0.topic
    }

    pub fn type_name(&self) -> &str {
        &self.0.type_name
    }

    pub fn id(&self) -> u64 {
        self.0.id
    }

    /// Whether any subscriber currently matches this publisher (e.g. to skip expensive debug messages)
    pub fn has_subscribers(&self) -> bool {
        let status = match &self.0.zpub {
            ZPublisher::Plain(p) => p.matching_status().wait(),
            ZPublisher::Latched(p) => p.matching_status().wait(),
        };
        status.map(|s| s.matching()).unwrap_or(true)
    }
}

/// Typed publisher
pub struct Publisher<T> {
    raw: RawPublisher,
    _type: PhantomData<fn(T)>,
}

impl<T> Clone for Publisher<T> {
    fn clone(&self) -> Self {
        Self { raw: self.raw.clone(), _type: PhantomData }
    }
}

impl<T: Msg> Publisher<T> {
    /// Whether any subscriber currently matches this publisher
    pub fn has_subscribers(&self) -> bool {
        self.raw.has_subscribers()
    }

    pub(crate) async fn declare(node: &Node, topic: &str, qos: Qos) -> Result<Self> {
        Ok(Self { raw: RawPublisher::declare(node, topic, T::TYPE_NAME, qos).await?, _type: PhantomData })
    }

    /// Encodes and publishes a message
    pub fn publish(&self, msg: &T) -> Result<()> {
        self.raw.publish_bytes(msg.encode_to_vec(), msg.stamp_ns())
    }

    pub fn topic(&self) -> &str {
        self.raw.topic()
    }

    pub fn raw(&self) -> &RawPublisher {
        &self.raw
    }
}

/// A received, not yet decoded sample
#[derive(Clone)]
pub struct RawSample {
    pub topic: String,
    pub payload: ZBytes,
    pub type_name: Option<String>,
    pub meta: Option<SampleMeta>,
    /// Wall clock time of reception
    pub recv_wall: Time,
    /// Node clock time of reception
    pub recv_time: Time,
}

impl RawSample {
    pub fn bytes(&self) -> std::borrow::Cow<'_, [u8]> {
        self.payload.to_bytes()
    }

    /// Wall clock latency between sending and receiving
    pub fn transport_latency_ns(&self) -> Option<i64> {
        self.meta.map(|m| self.recv_wall.as_nanos() - m.send_wall_ns)
    }

    /// Clock time between the header stamp and reception
    pub fn age_ns(&self) -> Option<i64> {
        self.meta.and_then(|m| m.stamp_ns).map(|s| self.recv_time.as_nanos() - s)
    }
}

/// Metadata of a received message
#[derive(Debug, Clone)]
pub struct MsgInfo {
    pub meta: Option<SampleMeta>,
    pub recv_time: Time,
    pub recv_wall: Time,
}

struct Queue {
    items: Mutex<VecDeque<RawSample>>,
    notify: Notify,
    depth: usize,
    stats: Arc<SubscriberStats>,
}

impl Queue {
    fn push(&self, sample: RawSample) {
        {
            let mut items = self.items.lock();
            if items.len() >= self.depth {
                items.pop_front();
                self.stats.record_drop();
            }
            items.push_back(sample);
        }
        self.notify.notify_one();
    }

    fn pop(&self) -> Option<RawSample> {
        let sample = self.items.lock().pop_front()?;
        self.stats.record_queueing(wall_now().as_nanos() - sample.recv_wall.as_nanos());
        Some(sample)
    }
}

enum ZSubscriber {
    Plain(#[allow(dead_code)] zenoh::pubsub::Subscriber<()>),
    Latched(#[allow(dead_code)] zenoh_ext::AdvancedSubscriber<()>),
}

/// Untyped subscriber
pub struct RawSubscriber {
    queue: Arc<Queue>,
    topic: String,
    _sub: ZSubscriber,
    _token: Option<LivelinessToken>,
}

impl RawSubscriber {
    /// Declares a subscriber. `topic` may contain zenoh wildcards (`**`) for tools.
    /// `type_name` is `None` for tools that accept any type.
    pub(crate) async fn declare(node: &Node, topic: &str, type_name: Option<&str>, qos: Qos) -> Result<Self> {
        let topic = if topic.contains('*') { topic.to_string() } else { node.resolve(topic)? };
        let ctx = node.context();
        let key = ctx.keys().topic(&topic);
        let stats = Arc::new(SubscriberStats::new(&topic, type_name.unwrap_or("*"), qos.depth));
        node.stats().add_subscriber(stats.clone());
        let queue =
            Arc::new(Queue { items: Mutex::new(VecDeque::new()), notify: Notify::new(), depth: qos.depth, stats });
        let keys = ctx.keys().clone();
        let clock: Clock = ctx.clock().clone();
        let q = queue.clone();
        let expected = type_name.map(str::to_string);
        let warned = std::sync::atomic::AtomicBool::new(false);
        let callback = move |sample: zenoh::sample::Sample| {
            let recv_wall = wall_now();
            let recv_time = clock.now();
            let sample_type = type_from_encoding(sample.encoding());
            if let (Some(expected), Some(actual)) = (&expected, &sample_type)
                && expected != actual
            {
                if !warned.swap(true, Ordering::Relaxed) {
                    tracing::error!(
                        "Ignoring samples on {} of type {actual}, expected {expected}",
                        sample.key_expr().as_str()
                    );
                }
                return;
            }
            let meta = sample.attachment().and_then(|a| SampleMeta::decode(&a.to_bytes()));
            let topic = keys.topic_from_key(sample.key_expr().as_str()).unwrap_or_default().to_string();
            // Small payloads are views into the receive batch buffer of zenoh. Keeping them in the queue would keep
            // the whole buffer alive, so the receive task would allocate (and zero) a new one for the next batch.
            // Copying them out lets the buffer be reused. Large payloads are fragmented and have their own buffer.
            let payload = match sample.payload().to_bytes() {
                bytes if bytes.len() <= COPY_PAYLOAD_MAX => ZBytes::from(bytes.into_owned()),
                _ => sample.payload().clone(),
            };
            let raw = RawSample { topic, payload, type_name: sample_type, meta, recv_wall, recv_time };
            q.stats.record(
                meta.map_or(0, |m| m.publisher_id),
                meta.map(|m| m.seq),
                raw.payload.len(),
                raw.transport_latency_ns(),
                raw.age_ns(),
            );
            q.push(raw);
        };
        let session = ctx.session();
        let zsub = if qos.latched {
            ZSubscriber::Latched(
                session
                    .declare_subscriber(key)
                    .history(HistoryConfig::default().detect_late_publishers())
                    .callback(callback)
                    .await
                    .map_err(|e| anyhow!("Failed to subscribe to {topic}: {e}"))?,
            )
        } else {
            ZSubscriber::Plain(
                session
                    .declare_subscriber(key)
                    .callback(callback)
                    .await
                    .map_err(|e| anyhow!("Failed to subscribe to {topic}: {e}"))?,
            )
        };
        let token = match type_name {
            Some(t) => Some(node.declare_token("sub", &topic, t, None).await?),
            None => None,
        };
        Ok(Self { queue, topic, _sub: zsub, _token: token })
    }

    /// Waits for the next sample
    pub async fn recv(&self) -> RawSample {
        loop {
            if let Some(sample) = self.queue.pop() {
                return sample;
            }
            self.queue.notify.notified().await;
        }
    }

    /// Waits until a new sample was pushed into the queue (does not take it).
    /// Used by executors that take samples on another thread (Python bindings).
    pub async fn wait_push(&self) {
        if !self.is_empty() {
            return;
        }
        self.queue.notify.notified().await;
    }

    /// Takes the next sample if available
    pub fn try_recv(&self) -> Option<RawSample> {
        self.queue.pop()
    }

    /// Takes the newest sample and discards older queued ones
    pub fn latest(&self) -> Option<RawSample> {
        let mut last = None;
        while let Some(s) = self.queue.pop() {
            last = Some(s);
        }
        last
    }

    pub fn topic(&self) -> &str {
        &self.topic
    }

    /// Number of queued samples
    pub fn len(&self) -> usize {
        self.queue.items.lock().len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// Typed subscriber
pub struct Subscriber<T> {
    raw: RawSubscriber,
    _type: PhantomData<fn() -> T>,
}

fn decode<T: Msg>(sample: &RawSample) -> Result<T> {
    T::decode(sample.bytes().as_ref()).map_err(|e| anyhow!("Invalid {} on {}: {e}", T::TYPE_NAME, sample.topic))
}

impl<T: Msg> Subscriber<T> {
    pub(crate) async fn declare(node: &Node, topic: &str, qos: Qos) -> Result<Self> {
        Ok(Self { raw: RawSubscriber::declare(node, topic, Some(T::TYPE_NAME), qos).await?, _type: PhantomData })
    }

    /// Waits for and decodes the next message. Undecodable messages are logged and skipped.
    pub async fn recv(&self) -> T {
        self.recv_with_info().await.0
    }

    /// Like [`Subscriber::recv`], with reception metadata
    pub async fn recv_with_info(&self) -> (T, MsgInfo) {
        loop {
            let sample = self.raw.recv().await;
            match decode(&sample) {
                Ok(msg) => {
                    return (
                        msg,
                        MsgInfo { meta: sample.meta, recv_time: sample.recv_time, recv_wall: sample.recv_wall },
                    );
                }
                Err(e) => tracing::warn!("{e}"),
            }
        }
    }

    /// Next message if one is queued
    pub fn try_recv(&self) -> Option<T> {
        while let Some(sample) = self.raw.try_recv() {
            match decode(&sample) {
                Ok(msg) => return Some(msg),
                Err(e) => tracing::warn!("{e}"),
            }
        }
        None
    }

    /// Newest queued message (older ones are discarded)
    pub fn latest(&self) -> Option<T> {
        self.raw.latest().and_then(|s| decode(&s).map_err(|e| tracing::warn!("{e}")).ok())
    }

    pub fn topic(&self) -> &str {
        self.raw.topic()
    }

    pub fn raw(&self) -> &RawSubscriber {
        &self.raw
    }
}
