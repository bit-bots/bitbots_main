//! Collection of introspection statistics (rates, bandwidth, latencies, drops) for publishers and subscribers.
//!
//! Counters are updated lock-free or with short uncontended locks on the hot path. Every statistics
//! window, the node aggregates them into a `bitbots_core.NodeStats` message.

use std::{
    collections::HashMap,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
};

use bitbots_msgs::bitbots_core as proto;
use parking_lot::Mutex;

#[derive(Default, Clone, Copy)]
struct Latency {
    sum_ns: i128,
    min_ns: i64,
    max_ns: i64,
    count: u64,
}

impl Latency {
    fn add(&mut self, ns: i64) {
        if self.count == 0 {
            self.min_ns = ns;
            self.max_ns = ns;
        } else {
            self.min_ns = self.min_ns.min(ns);
            self.max_ns = self.max_ns.max(ns);
        }
        self.sum_ns += i128::from(ns);
        self.count += 1;
    }

    fn take(&mut self) -> Option<proto::LatencyStats> {
        let l = std::mem::take(self);
        (l.count > 0).then(|| proto::LatencyStats {
            mean_ms: (l.sum_ns as f64 / l.count as f64) * 1e-6,
            min_ms: l.min_ns as f64 * 1e-6,
            max_ms: l.max_ns as f64 * 1e-6,
            samples: l.count,
        })
    }
}

#[derive(Default)]
pub struct PublisherStats {
    pub topic: String,
    pub type_name: String,
    pub publisher_id: u64,
    messages: AtomicU64,
    bytes: AtomicU64,
    last: Mutex<(u64, u64)>,
}

impl PublisherStats {
    pub fn new(topic: &str, type_name: &str, publisher_id: u64) -> Self {
        Self { topic: topic.into(), type_name: type_name.into(), publisher_id, ..Default::default() }
    }

    #[inline]
    pub fn record(&self, bytes: usize) {
        self.messages.fetch_add(1, Ordering::Relaxed);
        self.bytes.fetch_add(bytes as u64, Ordering::Relaxed);
    }

    fn snapshot(&self, window_s: f64) -> proto::PublisherStats {
        let messages = self.messages.load(Ordering::Relaxed);
        let bytes = self.bytes.load(Ordering::Relaxed);
        let mut last = self.last.lock();
        let (dm, db) = (messages - last.0, bytes - last.1);
        *last = (messages, bytes);
        proto::PublisherStats {
            topic: self.topic.clone(),
            type_name: self.type_name.clone(),
            publisher_id: self.publisher_id,
            messages,
            bytes,
            rate_hz: dm as f64 / window_s,
            bandwidth_bps: db as f64 / window_s,
        }
    }
}

#[derive(Default)]
struct Source {
    messages: u64,
    bytes: u64,
    window_messages: u64,
    window_bytes: u64,
    transport: Latency,
    age: Latency,
    last_seq: Option<u64>,
    lost: u64,
    idle_windows: u32,
}

/// Sources without samples for this many windows are forgotten (publisher gone)
const MAX_IDLE_WINDOWS: u32 = 10;

#[derive(Default)]
struct SubscriberInner {
    sources: HashMap<u64, Source>,
    dropped: u64,
    queueing: Latency,
}

pub struct SubscriberStats {
    pub topic: String,
    pub type_name: String,
    pub queue_depth: usize,
    inner: Mutex<SubscriberInner>,
}

impl SubscriberStats {
    pub fn new(topic: &str, type_name: &str, queue_depth: usize) -> Self {
        Self { topic: topic.into(), type_name: type_name.into(), queue_depth, inner: Mutex::default() }
    }

    /// Records a received sample.
    /// `transport_ns`: wall clock latency, `age_ns`: clock time since the header stamp.
    pub fn record(
        &self,
        publisher_id: u64,
        seq: Option<u64>,
        bytes: usize,
        transport_ns: Option<i64>,
        age_ns: Option<i64>,
    ) {
        let mut inner = self.inner.lock();
        let s = inner.sources.entry(publisher_id).or_default();
        s.messages += 1;
        s.bytes += bytes as u64;
        s.window_messages += 1;
        s.window_bytes += bytes as u64;
        if let Some(t) = transport_ns {
            s.transport.add(t);
        }
        if let Some(a) = age_ns {
            s.age.add(a);
        }
        if let Some(seq) = seq {
            if let Some(last) = s.last_seq
                && seq > last + 1
            {
                s.lost += seq - last - 1;
            }
            // A restarted publisher starts again at 0
            s.last_seq = Some(seq);
        }
    }

    pub fn record_drop(&self) {
        self.inner.lock().dropped += 1;
    }

    pub fn record_queueing(&self, ns: i64) {
        self.inner.lock().queueing.add(ns);
    }

    fn snapshot(&self, window_s: f64) -> proto::SubscriberStats {
        let mut inner = self.inner.lock();
        for s in inner.sources.values_mut() {
            s.idle_windows = if s.window_messages == 0 { s.idle_windows + 1 } else { 0 };
        }
        inner.sources.retain(|_, s| s.idle_windows < MAX_IDLE_WINDOWS);
        let sources = inner
            .sources
            .iter_mut()
            .map(|(id, s)| {
                let out = proto::SourceStats {
                    publisher_id: *id,
                    messages: s.messages,
                    bytes: s.bytes,
                    rate_hz: s.window_messages as f64 / window_s,
                    bandwidth_bps: s.window_bytes as f64 / window_s,
                    transport: s.transport.take(),
                    age: s.age.take(),
                    lost: s.lost,
                };
                s.window_messages = 0;
                s.window_bytes = 0;
                out
            })
            .collect();
        proto::SubscriberStats {
            topic: self.topic.clone(),
            type_name: self.type_name.clone(),
            sources,
            dropped: inner.dropped,
            queue_depth: self.queue_depth as u32,
            queueing: inner.queueing.take(),
        }
    }
}

/// All statistics of a node
#[derive(Default)]
pub struct NodeStatsRegistry {
    publishers: Mutex<Vec<Arc<PublisherStats>>>,
    subscribers: Mutex<Vec<Arc<SubscriberStats>>>,
}

impl NodeStatsRegistry {
    pub fn add_publisher(&self, stats: Arc<PublisherStats>) {
        self.publishers.lock().push(stats);
    }

    pub fn add_subscriber(&self, stats: Arc<SubscriberStats>) {
        self.subscribers.lock().push(stats);
    }

    /// Removes statistics of dropped publishers/subscribers
    fn prune(&self) {
        self.publishers.lock().retain(|p| Arc::strong_count(p) > 1);
        self.subscribers.lock().retain(|s| Arc::strong_count(s) > 1);
    }

    pub fn snapshot(&self, node: &str, language: &str, window_s: f64, stamp: crate::Time) -> proto::NodeStats {
        self.prune();
        proto::NodeStats {
            timestamp: Some(stamp.to_timestamp()),
            node: node.into(),
            pid: std::process::id(),
            language: language.into(),
            window_s,
            publishers: self.publishers.lock().iter().map(|p| p.snapshot(window_s)).collect(),
            subscribers: self.subscribers.lock().iter().map(|s| s.snapshot(window_s)).collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn subscriber_stats() {
        let s = SubscriberStats::new("/a", "T", 1);
        for seq in [0, 1, 4] {
            s.record(9, Some(seq), 10, Some(1_000_000), Some(3_000_000));
        }
        s.record_drop();
        let snap = s.snapshot(1.0);
        assert_eq!(snap.dropped, 1);
        let src = &snap.sources[0];
        assert_eq!((src.messages, src.lost, src.bytes), (3, 2, 30));
        assert!((src.transport.unwrap().mean_ms - 1.0).abs() < 1e-9);
        assert!((src.age.unwrap().max_ms - 3.0).abs() < 1e-9);
        assert_eq!(s.snapshot(1.0).sources[0].rate_hz, 0.0);
    }
}
