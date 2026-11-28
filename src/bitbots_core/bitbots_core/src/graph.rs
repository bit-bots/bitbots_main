//! Discovery of the communication graph (nodes, publishers, subscribers, services, actions) and
//! aggregation of introspection statistics into a data flow graph with rates, bandwidth and latencies.

use std::{
    collections::{BTreeMap, HashMap},
    time::Duration,
};

use anyhow::{Result, anyhow};
use bitbots_msgs::bitbots_core::NodeStats;
use serde::Serialize;

use crate::{Context, names::GraphEntity};

/// All entities currently alive
pub async fn snapshot(ctx: &Context) -> Result<Vec<GraphEntity>> {
    let replies = ctx
        .session()
        .liveliness()
        .get(ctx.keys().all_tokens())
        .timeout(Duration::from_millis(1000))
        .await
        .map_err(|e| anyhow!("Graph query failed: {e}"))?;
    let mut out = Vec::new();
    while let Ok(reply) = replies.recv_async().await {
        if let Ok(sample) = reply.result()
            && let Some(entity) = ctx.keys().parse_token(sample.key_expr().as_str())
        {
            out.push(entity);
        }
    }
    out.sort_by(|a, b| (&a.kind, &a.name, &a.node).cmp(&(&b.kind, &b.name, &b.node)));
    out.dedup();
    Ok(out)
}

/// Topics with their types and the nodes publishing/subscribing
#[derive(Debug, Clone, Default, Serialize)]
pub struct TopicInfo {
    pub name: String,
    pub types: Vec<String>,
    pub publishers: Vec<String>,
    pub subscribers: Vec<String>,
}

pub fn topics(entities: &[GraphEntity]) -> Vec<TopicInfo> {
    let mut topics: BTreeMap<String, TopicInfo> = BTreeMap::new();
    for e in entities.iter().filter(|e| e.kind == "pub" || e.kind == "sub") {
        let t =
            topics.entry(e.name.clone()).or_insert_with(|| TopicInfo { name: e.name.clone(), ..Default::default() });
        if !t.types.contains(&e.type_name) {
            t.types.push(e.type_name.clone());
        }
        let list = if e.kind == "pub" { &mut t.publishers } else { &mut t.subscribers };
        if !list.contains(&e.node) {
            list.push(e.node.clone());
        }
    }
    topics.into_values().collect()
}

/// An edge of the data flow graph: samples of `topic` flowing from `publisher_node` to `subscriber_node`
#[derive(Debug, Clone, Serialize)]
pub struct Edge {
    pub topic: String,
    pub type_name: String,
    pub publisher_node: String,
    pub subscriber_node: String,
    pub rate_hz: f64,
    pub bandwidth_bps: f64,
    pub transport_ms: Option<f64>,
    pub transport_max_ms: Option<f64>,
    /// Latency since header creation
    pub age_ms: Option<f64>,
    pub age_max_ms: Option<f64>,
    pub lost: u64,
    pub dropped: u64,
    pub queueing_ms: Option<f64>,
}

/// Data flow graph built from graph entities and the latest statistics of all nodes
#[derive(Debug, Clone, Default, Serialize)]
pub struct DataFlow {
    pub nodes: Vec<String>,
    pub edges: Vec<Edge>,
    /// Publishers without any receiving subscriber: (node, topic, rate)
    pub unconsumed: Vec<(String, String, f64)>,
}

pub fn data_flow(entities: &[GraphEntity], stats: &HashMap<String, NodeStats>) -> DataFlow {
    let publisher_nodes: HashMap<u64, String> =
        entities.iter().filter(|e| e.kind == "pub").filter_map(|e| e.id.map(|id| (id, e.node.clone()))).collect();
    let mut nodes: Vec<String> = entities.iter().filter(|e| e.kind == "node").map(|e| e.node.clone()).collect();
    nodes.sort();
    nodes.dedup();
    let mut edges = Vec::new();
    let mut consumed = std::collections::HashSet::new();
    for node_stats in stats.values() {
        for sub in &node_stats.subscribers {
            if sub.topic.starts_with("/introspection") {
                continue;
            }
            for src in &sub.sources {
                consumed.insert(src.publisher_id);
                edges.push(Edge {
                    topic: sub.topic.clone(),
                    type_name: sub.type_name.clone(),
                    publisher_node: publisher_nodes
                        .get(&src.publisher_id)
                        .cloned()
                        .unwrap_or_else(|| format!("<{:016x}>", src.publisher_id)),
                    subscriber_node: node_stats.node.clone(),
                    rate_hz: src.rate_hz,
                    bandwidth_bps: src.bandwidth_bps,
                    transport_ms: src.transport.as_ref().map(|l| l.mean_ms),
                    transport_max_ms: src.transport.as_ref().map(|l| l.max_ms),
                    age_ms: src.age.as_ref().map(|l| l.mean_ms),
                    age_max_ms: src.age.as_ref().map(|l| l.max_ms),
                    lost: src.lost,
                    dropped: sub.dropped,
                    queueing_ms: sub.queueing.as_ref().map(|l| l.mean_ms),
                });
            }
        }
    }
    let mut unconsumed = Vec::new();
    for node_stats in stats.values() {
        for p in &node_stats.publishers {
            if !consumed.contains(&p.publisher_id) && !p.topic.starts_with("/introspection") {
                unconsumed.push((node_stats.node.clone(), p.topic.clone(), p.rate_hz));
            }
        }
    }
    edges.sort_by(|a, b| {
        (&a.topic, &a.publisher_node, &a.subscriber_node).cmp(&(&b.topic, &b.publisher_node, &b.subscriber_node))
    });
    DataFlow { nodes, edges, unconsumed }
}
