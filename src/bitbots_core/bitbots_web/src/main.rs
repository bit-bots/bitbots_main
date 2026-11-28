//! `bb-web`: web based introspection and tooling (replaces rqt).
//!
//! Serves a single page application and a JSON/WebSocket API:
//! - `GET  /api/graph`                     data flow (nodes, edges with rate, bandwidth, latencies, drops)
//! - `GET  /api/entities`                  all graph entities (publishers, subscribers, services, actions)
//! - `GET  /api/params?node=`              parameter descriptors and values of a node
//! - `POST /api/params`                    `{node, path, value}` sets a parameter
//! - `POST /api/publish`                   `{topic, type, data}` publishes a message given as JSON
//! - `POST /api/service`                   `{name, type, request}` calls a service
//! - `GET  /api/interface?type=`           fields of a message type
//! - `WS   /api/echo?topic=&rate=`         decoded messages of a topic as JSON (throttled)
//! - `WS   /api/logs`                      log records of all nodes

#![allow(clippy::disallowed_methods)] // Tool timing (throttling, statistics windows) uses wall time

use std::{collections::HashMap, net::SocketAddr, sync::Arc, time::Duration};

use anyhow::Result;
use axum::{
    Json, Router,
    extract::{
        Query, State,
        ws::{Message, WebSocket, WebSocketUpgrade},
    },
    http::{StatusCode, header},
    response::{Html, IntoResponse, Response},
    routing::{get, post},
};
use bitbots_core::{Node, Qos, dynamic, graph};
use bitbots_msgs::bitbots_core::NodeStats;
use clap::Parser;
use parking_lot::Mutex;
use prost::Message as _;
use serde::Deserialize;
use serde_json::{Value, json};

#[derive(Parser)]
#[command(about = "Web based introspection and tooling of the Bit-Bots stack")]
struct Args {
    /// Address to listen on
    #[arg(long, default_value = "0.0.0.0:8090")]
    listen: SocketAddr,
    #[command(flatten)]
    node: bitbots_core::NodeArgs,
}

struct AppState {
    node: Node,
    /// Latest statistics of every node
    stats: Mutex<HashMap<String, (NodeStats, std::time::Instant)>>,
}

type Shared = Arc<AppState>;

fn error(status: StatusCode, e: impl std::fmt::Display) -> Response {
    (status, Json(json!({ "error": e.to_string() }))).into_response()
}

async fn index() -> Html<&'static str> {
    Html(include_str!("../static/index.html"))
}

async fn api_entities(State(s): State<Shared>) -> Response {
    match graph::snapshot(s.node.context()).await {
        Ok(entities) => Json(entities).into_response(),
        Err(e) => error(StatusCode::INTERNAL_SERVER_ERROR, e),
    }
}

async fn api_graph(State(s): State<Shared>) -> Response {
    let entities = match graph::snapshot(s.node.context()).await {
        Ok(e) => e,
        Err(e) => return error(StatusCode::INTERNAL_SERVER_ERROR, e),
    };
    let stats: HashMap<String, NodeStats> = {
        let mut map = s.stats.lock();
        // Forget nodes that stopped publishing statistics
        map.retain(|_, (_, t)| t.elapsed() < Duration::from_secs(5));
        map.iter().map(|(k, (v, _))| (k.clone(), v.clone())).collect()
    };
    let flow = graph::data_flow(&entities, &stats);
    let topics = graph::topics(&entities);
    let publishers: Vec<Value> = stats
        .values()
        .flat_map(|n| n.publishers.iter().map(move |p| json!({"node": n.node, "topic": p.topic, "type": p.type_name, "rate_hz": p.rate_hz, "bandwidth_bps": p.bandwidth_bps})))
        .collect();
    Json(json!({ "flow": flow, "topics": topics, "publishers": publishers, "languages": stats.values().map(|n| (n.node.clone(), n.language.clone())).collect::<HashMap<_, _>>() }))
        .into_response()
}

#[derive(Deserialize)]
struct NodeQuery {
    node: String,
}

async fn api_params(State(s): State<Shared>, Query(q): Query<NodeQuery>) -> Response {
    match s.node.remote_params(&q.node).list().await {
        Ok((descriptors, values)) => Json(json!({ "descriptors": descriptors, "values": values })).into_response(),
        Err(e) => error(StatusCode::BAD_GATEWAY, e),
    }
}

#[derive(Deserialize)]
struct SetParam {
    node: String,
    path: String,
    value: Value,
}

async fn api_set_param(State(s): State<Shared>, Json(req): Json<SetParam>) -> Response {
    match s.node.remote_params(&req.node).set(&req.path, req.value).await {
        Ok(()) => Json(json!({ "ok": true })).into_response(),
        Err(e) => error(StatusCode::BAD_REQUEST, e),
    }
}

#[derive(Deserialize)]
struct Publish {
    topic: String,
    #[serde(rename = "type")]
    type_name: String,
    data: Value,
}

async fn api_publish(State(s): State<Shared>, Json(req): Json<Publish>) -> Response {
    let payload = match dynamic::from_json(&req.type_name, req.data) {
        Ok(p) => p,
        Err(e) => return error(StatusCode::BAD_REQUEST, e),
    };
    match s.node.raw_publisher(&req.topic, &req.type_name, Qos::default()).await {
        Ok(publisher) => {
            // Short discovery delay so that subscribers receive the sample
            tokio::time::sleep(Duration::from_millis(200)).await;
            match publisher.publish_bytes(payload, None) {
                Ok(()) => Json(json!({ "ok": true })).into_response(),
                Err(e) => error(StatusCode::INTERNAL_SERVER_ERROR, e),
            }
        }
        Err(e) => error(StatusCode::BAD_REQUEST, e),
    }
}

#[derive(Deserialize)]
struct CallService {
    name: String,
    #[serde(rename = "type")]
    type_name: String,
    request: Value,
}

async fn api_service(State(s): State<Shared>, Json(req): Json<CallService>) -> Response {
    let payload = match dynamic::from_json(&format!("{}.Request", req.type_name), req.request) {
        Ok(p) => p,
        Err(e) => return error(StatusCode::BAD_REQUEST, e),
    };
    let ctx = s.node.context();
    let replies = match ctx
        .session()
        .get(ctx.keys().service(&req.name))
        .payload(payload)
        .timeout(Duration::from_secs(10))
        .await
    {
        Ok(r) => r,
        Err(e) => return error(StatusCode::BAD_GATEWAY, e),
    };
    let Ok(reply) = replies.recv_async().await else {
        return error(StatusCode::GATEWAY_TIMEOUT, "Service not available");
    };
    match reply.result() {
        Ok(sample) => match dynamic::to_json(&format!("{}.Response", req.type_name), &sample.payload().to_bytes()) {
            Ok(v) => Json(v).into_response(),
            Err(e) => error(StatusCode::INTERNAL_SERVER_ERROR, e),
        },
        Err(e) => error(StatusCode::BAD_GATEWAY, String::from_utf8_lossy(&e.payload().to_bytes())),
    }
}

#[derive(Deserialize)]
struct TypeQuery {
    #[serde(rename = "type")]
    type_name: String,
}

async fn api_interface(Query(q): Query<TypeQuery>) -> Response {
    match dynamic::template(&q.type_name) {
        Ok(template) => {
            Json(json!({ "description": dynamic::describe(&q.type_name).unwrap_or_default(), "template": template }))
                .into_response()
        }
        Err(e) => error(StatusCode::NOT_FOUND, e),
    }
}

#[derive(Deserialize)]
struct EchoQuery {
    topic: String,
    /// Maximum messages per second sent to the browser
    #[serde(default = "default_rate")]
    rate: f64,
}

fn default_rate() -> f64 {
    10.0
}

async fn ws_echo(State(s): State<Shared>, Query(q): Query<EchoQuery>, ws: WebSocketUpgrade) -> Response {
    ws.on_upgrade(move |socket| echo(s, q, socket))
}

async fn echo(s: Shared, q: EchoQuery, mut socket: WebSocket) {
    let sub = match s.node.raw_subscriber(&q.topic, None, Qos::latched().depth(1)).await {
        Ok(sub) => sub,
        Err(e) => {
            let _ = socket.send(Message::Text(json!({ "error": e.to_string() }).to_string().into())).await;
            return;
        }
    };
    let min_interval = Duration::from_secs_f64(1.0 / q.rate.max(0.1));
    let mut last = std::time::Instant::now() - min_interval;
    loop {
        tokio::select! {
            sample = sub.recv() => {
                if last.elapsed() < min_interval {
                    continue;
                }
                last = std::time::Instant::now();
                let Some(type_name) = sample.type_name.clone() else { continue };
                let mut value = match dynamic::to_json(&type_name, &sample.bytes()) {
                    Ok(v) => v,
                    Err(e) => json!({ "error": e.to_string() }),
                };
                dynamic::truncate_arrays(&mut value, 64);
                let msg = json!({
                    "type": type_name,
                    "stamp_ns": sample.recv_time.as_nanos(),
                    "transport_ms": sample.transport_latency_ns().map(|n| n as f64 * 1e-6),
                    "age_ms": sample.age_ns().map(|n| n as f64 * 1e-6),
                    "size": sample.payload.len(),
                    "data": value,
                });
                if socket.send(Message::Text(msg.to_string().into())).await.is_err() {
                    return;
                }
            }
            incoming = socket.recv() => {
                if !matches!(incoming, Some(Ok(_))) {
                    return;
                }
            }
        }
    }
}

async fn ws_logs(State(s): State<Shared>, ws: WebSocketUpgrade) -> Response {
    ws.on_upgrade(move |socket| logs(s, socket))
}

async fn logs(s: Shared, mut socket: WebSocket) {
    let Ok(sub) = s
        .node
        .subscriber::<bitbots_msgs::foxglove::Log>(bitbots_core::log::LOG_TOPIC, Qos::default().depth(1000))
        .await
    else {
        return;
    };
    loop {
        tokio::select! {
            log = sub.recv() => {
                let msg = json!({
                    "stamp_ns": log.timestamp.as_ref().map(|t| t.seconds * 1_000_000_000 + i64::from(t.nanos)),
                    "level": log.level,
                    "name": log.name,
                    "message": log.message,
                    "file": log.file,
                    "line": log.line,
                });
                if socket.send(Message::Text(msg.to_string().into())).await.is_err() {
                    return;
                }
            }
            incoming = socket.recv() => {
                if !matches!(incoming, Some(Ok(_))) {
                    return;
                }
            }
        }
    }
}

async fn collect_stats(s: Shared) -> Result<()> {
    let sub = s.node.raw_subscriber(bitbots_core::node::STATS_TOPIC, None, Qos::default().depth(1000)).await?;
    loop {
        let sample = sub.recv().await;
        if let Ok(stats) = NodeStats::decode(sample.bytes().as_ref()) {
            s.stats.lock().insert(stats.node.clone(), (stats, std::time::Instant::now()));
        }
    }
}

fn main() -> Result<()> {
    let args = Args::parse();
    let listen = args.listen;
    bitbots_core::run_with_args("bb_web", args.node, move |node| async move {
        let state = Arc::new(AppState { node, stats: Mutex::default() });
        tokio::spawn(collect_stats(state.clone()));
        let app = Router::new()
            .route("/", get(index))
            .route("/api/entities", get(api_entities))
            .route("/api/graph", get(api_graph))
            .route("/api/params", get(api_params).post(api_set_param))
            .route("/api/publish", post(api_publish))
            .route("/api/service", post(api_service))
            .route("/api/interface", get(api_interface))
            .route("/api/echo", get(ws_echo))
            .route("/api/logs", get(ws_logs))
            .route(
                "/favicon.ico",
                get(|| async {
                    ([(header::CONTENT_TYPE, "image/svg+xml")], "<svg xmlns='http://www.w3.org/2000/svg'/>")
                }),
            )
            .with_state(state);
        let listener = tokio::net::TcpListener::bind(listen).await?;
        tracing::info!("Web UI on http://{listen}");
        axum::serve(listener, app).await?;
        Ok(())
    })
}
