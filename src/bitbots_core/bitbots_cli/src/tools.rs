//! Topic, node, graph, parameter and service tools.

#![allow(clippy::disallowed_methods)] // Tools measure and print in wall time

use std::{collections::HashMap, time::Duration};

use anyhow::{Result, anyhow, bail};
use bitbots_core::{Node, Qos, graph, pubsub::RawSample};
use bitbots_msgs::bitbots_core::NodeStats;
use prost::Message as _;

use bitbots_core::dynamic;

fn stats_line(label: &str, values: &[f64]) -> String {
    if values.is_empty() {
        return format!("{label}: no data");
    }
    let n = values.len() as f64;
    let mean = values.iter().sum::<f64>() / n;
    let min = values.iter().copied().fold(f64::INFINITY, f64::min);
    let max = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let std = (values.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / n).sqrt();
    format!("{label}: mean {mean:.3}  min {min:.3}  max {max:.3}  std {std:.3}  (n={})", values.len())
}

pub async fn topic_list(node: &Node, verbose: bool) -> Result<()> {
    let entities = graph::snapshot(node.context()).await?;
    for t in graph::topics(&entities) {
        if verbose {
            println!("{}  [{}]", t.name, t.types.join(", "));
            println!("    publishers:  {}", t.publishers.join(", "));
            println!("    subscribers: {}", t.subscribers.join(", "));
        } else {
            println!("{:<50} {}", t.name, t.types.join(", "));
        }
    }
    Ok(())
}

pub async fn topic_info(node: &Node, topic: &str) -> Result<()> {
    let topic = node.resolve(topic)?;
    let entities = graph::snapshot(node.context()).await?;
    let info = graph::topics(&entities)
        .into_iter()
        .find(|t| t.name == topic)
        .ok_or_else(|| anyhow!("Topic {topic} not found"))?;
    println!("Topic:       {}", info.name);
    println!("Type:        {}", info.types.join(", "));
    println!("Publishers:  {}", info.publishers.join(", "));
    println!("Subscribers: {}", info.subscribers.join(", "));
    Ok(())
}

pub async fn echo(
    node: &Node,
    topic: &str,
    once: bool,
    field: Option<&str>,
    max_array: usize,
    json: bool,
) -> Result<()> {
    let sub = node.raw_subscriber(topic, None, Qos::latched().depth(100)).await?;
    loop {
        let sample = tokio::select! {
            s = sub.recv() => s,
            () = bitbots_core::rt::shutdown_signal() => return Ok(()),
        };
        let type_name = sample.type_name.clone().ok_or_else(|| anyhow!("Sample without type information"))?;
        let mut value = dynamic::to_json(&type_name, &sample.bytes())?;
        if let Some(field) = field {
            value = dynamic::select(&value, field).ok_or_else(|| anyhow!("Field '{field}' not found"))?;
        }
        if max_array > 0 {
            dynamic::truncate_arrays(&mut value, max_array);
        }
        if json {
            println!("{}", serde_json::to_string(&value)?);
        } else {
            print!("{}", serde_yaml_ng::to_string(&value)?);
            println!("---");
        }
        if once {
            return Ok(());
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub async fn publish(
    node: &Node,
    topic: &str,
    type_name: &str,
    data: &str,
    rate: Option<f64>,
    times: Option<usize>,
    latched: bool,
    stamp: bool,
) -> Result<()> {
    let mut value = dynamic::parse_yaml(data)?;
    let payload = dynamic::from_json(type_name, value.clone())?;
    let qos = if latched { Qos::latched() } else { Qos::default() };
    let publisher = node.raw_publisher(topic, type_name, qos).await?;
    // Give subscribers time to discover the publisher
    tokio::time::sleep(Duration::from_millis(300)).await;
    let mut sent = 0;
    let mut interval = tokio::time::interval(Duration::from_secs_f64(1.0 / rate.unwrap_or(1.0)));
    loop {
        interval.tick().await;
        if stamp && value.get("header").is_some() {
            let t = node.clock().now().to_msg();
            value["header"]["stamp"] = serde_json::json!({ "sec": t.sec, "nanosec": t.nanosec });
            let payload = dynamic::from_json(type_name, value.clone())?;
            publisher.publish_bytes(payload, Some(node.clock().now().as_nanos()))?;
        } else {
            publisher.publish_bytes(payload.clone(), None)?;
        }
        sent += 1;
        if times.is_some_and(|t| sent >= t) || (rate.is_none() && times.is_none()) {
            break;
        }
    }
    if latched {
        eprintln!("Published latched sample, keeping it available (Ctrl+C to stop)");
        bitbots_core::rt::shutdown_signal().await;
    }
    tokio::time::sleep(Duration::from_millis(100)).await;
    Ok(())
}

/// Kind of measurement of the `hz`, `bw` and `latency` tools
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Measure {
    Rate,
    Bandwidth,
    Latency,
}

pub async fn measure(node: &Node, topic: &str, kind: Measure, window: usize) -> Result<()> {
    let sub = node.raw_subscriber(topic, None, Qos::default().depth(10_000)).await?;
    let mut samples: std::collections::VecDeque<RawSample> = std::collections::VecDeque::new();
    let mut printed = std::time::Instant::now();
    loop {
        let sample = tokio::select! {
            s = sub.recv() => s,
            () = bitbots_core::rt::shutdown_signal() => return Ok(()),
        };
        samples.push_back(sample);
        while samples.len() > window {
            samples.pop_front();
        }
        if printed.elapsed() < Duration::from_secs(1) || samples.len() < 2 {
            continue;
        }
        printed = std::time::Instant::now();
        let first = samples.front().unwrap().recv_wall;
        let last = samples.back().unwrap().recv_wall;
        let span = last.secs_since(first).max(1e-9);
        match kind {
            Measure::Rate => {
                let intervals: Vec<f64> = samples
                    .iter()
                    .zip(samples.iter().skip(1))
                    .map(|(a, b)| b.recv_wall.secs_since(a.recv_wall) * 1e3)
                    .collect();
                let rate = (samples.len() - 1) as f64 / span;
                println!("rate: {rate:.2} Hz   {}", stats_line("interval [ms]", &intervals));
            }
            Measure::Bandwidth => {
                let bytes: usize = samples.iter().map(|s| s.payload.len()).sum();
                let sizes: Vec<f64> = samples.iter().map(|s| s.payload.len() as f64).collect();
                println!("bandwidth: {:.3} MB/s   {}", bytes as f64 / span / 1e6, stats_line("size [B]", &sizes));
            }
            Measure::Latency => {
                let transport: Vec<f64> =
                    samples.iter().filter_map(RawSample::transport_latency_ns).map(|ns| ns as f64 * 1e-6).collect();
                let age: Vec<f64> = samples.iter().filter_map(RawSample::age_ns).map(|ns| ns as f64 * 1e-6).collect();
                println!("{}", stats_line("transport [ms]", &transport));
                println!("{}", stats_line("since header stamp [ms]", &age));
            }
        }
    }
}

pub async fn node_list(node: &Node) -> Result<()> {
    let entities = graph::snapshot(node.context()).await?;
    for e in entities.iter().filter(|e| e.kind == "node") {
        println!("{:<40} {}", e.node, e.type_name);
    }
    Ok(())
}

pub async fn node_info(node: &Node, name: &str) -> Result<()> {
    let entities = graph::snapshot(node.context()).await?;
    let mine: Vec<_> = entities.iter().filter(|e| e.node == name).collect();
    if mine.is_empty() {
        bail!("Node {name} not found");
    }
    for (kind, title) in [("pub", "Publishers"), ("sub", "Subscribers"), ("srv", "Services"), ("act", "Actions")] {
        println!("{title}:");
        for e in mine.iter().filter(|e| e.kind == kind) {
            println!("    {:<45} {}", e.name, e.type_name);
        }
    }
    Ok(())
}

/// Collects the statistics of all nodes during one statistics window
pub async fn collect_stats(node: &Node) -> Result<HashMap<String, NodeStats>> {
    let sub = node.raw_subscriber(bitbots_core::node::STATS_TOPIC, None, Qos::default().depth(1000)).await?;
    let mut stats = HashMap::new();
    let deadline = tokio::time::Instant::now() + bitbots_core::node::STATS_PERIOD + Duration::from_millis(300);
    while let Ok(sample) = tokio::time::timeout_at(deadline, sub.recv()).await {
        if let Ok(s) = NodeStats::decode(sample.bytes().as_ref()) {
            stats.insert(s.node.clone(), s);
        }
    }
    Ok(stats)
}

pub async fn graph_cmd(node: &Node, json: bool, watch: bool) -> Result<()> {
    loop {
        let stats = collect_stats(node).await?;
        let entities = graph::snapshot(node.context()).await?;
        let flow = graph::data_flow(&entities, &stats);
        if json {
            println!("{}", serde_json::to_string(&flow)?);
        } else {
            print_flow(&flow);
        }
        if !watch {
            return Ok(());
        }
    }
}

fn fmt_opt(v: Option<f64>) -> String {
    v.map_or_else(|| "-".into(), |v| format!("{v:.2}"))
}

fn print_flow(flow: &graph::DataFlow) {
    println!("Nodes: {}", flow.nodes.join(", "));
    println!(
        "{:<32} {:<26} {:<26} {:>8} {:>10} {:>9} {:>9} {:>9} {:>6} {:>6}",
        "Topic", "From", "To", "Hz", "kB/s", "transp", "age", "queue", "lost", "drop"
    );
    for e in &flow.edges {
        println!(
            "{:<32} {:<26} {:<26} {:>8.1} {:>10.1} {:>9} {:>9} {:>9} {:>6} {:>6}",
            e.topic,
            e.publisher_node,
            e.subscriber_node,
            e.rate_hz,
            e.bandwidth_bps / 1e3,
            fmt_opt(e.transport_ms),
            fmt_opt(e.age_ms),
            fmt_opt(e.queueing_ms),
            e.lost,
            e.dropped
        );
    }
    if !flow.unconsumed.is_empty() {
        println!("Published without subscribers:");
        for (node, topic, rate) in &flow.unconsumed {
            println!("    {topic:<40} {node:<30} {rate:.1} Hz");
        }
    }
    println!(
        "(latencies in ms: transport = send to receive, age = header stamp to receive, queue = waiting in the subscriber queue)"
    );
}

pub async fn param_list(node: &Node, target: &str) -> Result<()> {
    let (descriptors, values) = node.remote_params(target).list().await?;
    for d in descriptors {
        let value = bitbots_core::params::tree_get(&values, &d.path).cloned().unwrap_or_default();
        let mut extra = Vec::new();
        if let Some(min) = d.min {
            extra.push(format!("min {min}"));
        }
        if let Some(max) = d.max {
            extra.push(format!("max {max}"));
        }
        if d.read_only {
            extra.push("read only".into());
        }
        println!("{:<45} = {:<20} {:?} {} {}", d.path, value.to_string(), d.kind, extra.join(", "), d.description);
    }
    Ok(())
}

pub async fn param_get(node: &Node, target: &str, path: &str) -> Result<()> {
    let value = node.remote_params(target).get_value(path).await?;
    print!("{}", serde_yaml_ng::to_string(&value)?);
    Ok(())
}

pub async fn param_set(node: &Node, target: &str, path: &str, value: &str) -> Result<()> {
    let value = bitbots_core::params::parse_override_value(value);
    node.remote_params(target).set(path, value).await?;
    println!("Set {path}");
    Ok(())
}

pub async fn param_dump(node: &Node, target: &str) -> Result<()> {
    let values = node.remote_params(target).tree().await?;
    let name = target.trim_start_matches('/');
    let doc = serde_json::json!({ name: { "ros__parameters": values } });
    print!("{}", serde_yaml_ng::to_string(&doc)?);
    Ok(())
}

pub async fn service_call(node: &Node, name: &str, type_name: &str, data: &str, timeout: f64) -> Result<()> {
    let name = node.resolve(name)?;
    let request = dynamic::from_json(&format!("{type_name}.Request"), dynamic::parse_yaml(data)?)?;
    let ctx = node.context();
    let replies = ctx
        .session()
        .get(ctx.keys().service(&name))
        .payload(request)
        .timeout(Duration::from_secs_f64(timeout))
        .await
        .map_err(|e| anyhow!("{e}"))?;
    let reply = replies.recv_async().await.map_err(|_| anyhow!("Service {name} is not available"))?;
    match reply.result() {
        Ok(sample) => {
            let value = dynamic::to_json(&format!("{type_name}.Response"), &sample.payload().to_bytes())?;
            print!("{}", serde_yaml_ng::to_string(&value)?);
            Ok(())
        }
        Err(e) => bail!("Service failed: {}", String::from_utf8_lossy(&e.payload().to_bytes())),
    }
}

pub async fn service_list(node: &Node) -> Result<()> {
    let entities = graph::snapshot(node.context()).await?;
    for e in entities.iter().filter(|e| e.kind == "srv" || e.kind == "act") {
        println!(
            "{:<45} {:<45} {} ({})",
            e.name,
            e.type_name,
            e.node,
            if e.kind == "srv" { "service" } else { "action" }
        );
    }
    Ok(())
}

pub fn interface_list(filter: Option<&str>) {
    let mut names: Vec<String> = bitbots_msgs::descriptor_pool()
        .all_messages()
        .map(|m| m.full_name().to_string())
        .filter(|n| !n.starts_with("google.protobuf.") || n.ends_with("Timestamp") || n.ends_with("Duration"))
        .filter(|n| filter.is_none_or(|f| n.contains(f)))
        .collect();
    names.sort();
    for n in names {
        println!("{n}");
    }
}

pub async fn router(listen: Vec<String>) -> Result<()> {
    let mut config = zenoh::Config::default();
    let set =
        |config: &mut zenoh::Config, k: &str, v: String| config.insert_json5(k, &v).map_err(|e| anyhow!("{k}: {e}"));
    set(&mut config, "mode", "\"router\"".into())?;
    let listen = if listen.is_empty() { vec!["tcp/[::]:7447".to_string()] } else { listen };
    set(&mut config, "listen/endpoints", serde_json::to_string(&listen)?)?;
    set(&mut config, "scouting/multicast/enabled", "false".into())?;
    set(&mut config, "timestamping/enabled", "{ router: true, peer: true, client: true }".into())?;
    // Route between peers that are not (yet) directly connected (same as rmw_zenohd)
    set(&mut config, "routing/router/peers_failover_brokering", "true".into())?;
    let _session = zenoh::open(config).await.map_err(|e| anyhow!("Failed to start router: {e}"))?;
    eprintln!("Zenoh router listening on {} (Ctrl+C to stop)", listen.join(", "));
    bitbots_core::rt::shutdown_signal().await;
    Ok(())
}
