//! Diagnostic aggregator (replaces the ROS `diagnostic_aggregator` with the analyzers of `config/analyzers.yaml`).
//!
//! Collects the statuses of `/diagnostics` and publishes them grouped on `/diagnostics_agg` with `pub_rate`:
//! every analyzer (generic analyzer: `startswith`, `contains`, `name`, `find_and_remove_prefix`, `timeout`) reports
//! its items as `/<path>/<analyzer path>/<name>` and a header `/<path>/<analyzer path>` with the worst level of its
//! items. Stale items (older than the timeout) make the header an error, unless all items are stale. Statuses that
//! match no analyzer are reported under `/<path>/Other`.

use std::{collections::BTreeMap, path::PathBuf, time::Duration};

use anyhow::{Context as _, Result, anyhow};
use bitbots_core::{Params, Qos, msgs::diagnostic_msgs};
use serde_yaml_ng::Value;

type Status = diagnostic_msgs::DiagnosticStatus;
const OK: u32 = 0;
const WARN: u32 = 1;
const ERROR: u32 = 2;
const STALE: u32 = 3;

#[derive(Params, Clone, Debug)]
struct Config {
    /// Analyzer configuration (empty: config/analyzers.yaml of this package)
    #[param(default = "", read_only)]
    analyzers: String,
}

#[derive(Debug, Clone, Default)]
struct Analyzer {
    path: String,
    startswith: Vec<String>,
    contains: Vec<String>,
    names: Vec<String>,
    remove_prefix: Vec<String>,
    /// Seconds after which an item is stale (0: never)
    timeout: f64,
}

impl Analyzer {
    fn matches(&self, name: &str) -> bool {
        self.startswith.iter().any(|p| name.starts_with(p.as_str()))
            || self.contains.iter().any(|p| name.contains(p.as_str()))
            || self.names.iter().any(|n| n == name)
    }

    fn item_name(&self, name: &str) -> String {
        let mut name = name;
        for prefix in &self.remove_prefix {
            if let Some(rest) = name.strip_prefix(prefix.as_str()) {
                name = rest;
                break;
            }
        }
        name.trim_start_matches([' ', ':', '/']).to_string()
    }
}

#[derive(Debug, Clone)]
struct AnalyzerConfig {
    pub_rate: f64,
    path: String,
    analyzers: Vec<Analyzer>,
}

fn strings(v: &Value, key: &str) -> Vec<String> {
    match v.get(key) {
        Some(Value::Sequence(s)) => s.iter().filter_map(|x| x.as_str().map(str::to_string)).collect(),
        Some(Value::String(s)) => vec![s.clone()],
        _ => Vec::new(),
    }
}

impl AnalyzerConfig {
    fn parse(text: &str) -> Result<Self> {
        let root: Value = serde_yaml_ng::from_str(text)?;
        let params = root.as_mapping().and_then(|m| m.values().find_map(|v| v.get("ros__parameters"))).unwrap_or(&root);
        let mut analyzers = Vec::new();
        for (key, v) in params.as_mapping().ok_or_else(|| anyhow!("expected a mapping"))? {
            let Some(kind) = v.get("type").and_then(Value::as_str) else { continue };
            if !kind.ends_with("GenericAnalyzer") {
                tracing::warn!("Analyzer type {kind} is not supported, {key:?} is ignored");
                continue;
            }
            analyzers.push(Analyzer {
                path: v
                    .get("path")
                    .and_then(Value::as_str)
                    .map(str::to_string)
                    .unwrap_or_else(|| key.as_str().unwrap_or("").to_string()),
                startswith: strings(v, "startswith"),
                contains: strings(v, "contains"),
                names: strings(v, "name"),
                remove_prefix: strings(v, "find_and_remove_prefix"),
                timeout: v.get("timeout").and_then(Value::as_f64).unwrap_or(5.0),
            });
        }
        Ok(Self {
            pub_rate: params.get("pub_rate").and_then(Value::as_f64).unwrap_or(1.0),
            path: params.get("path").and_then(Value::as_str).unwrap_or("").trim_matches('/').to_string(),
            analyzers,
        })
    }
}

fn level_message(level: u32, all_stale: bool) -> &'static str {
    match level {
        OK => "OK",
        WARN => "Warning",
        ERROR => "Error",
        _ if all_stale => "All Stale",
        _ => "Stale",
    }
}

/// Header and items of one group
fn report_group(base: &str, items: &[(String, Status, f64)], now: f64, timeout: f64) -> Vec<Status> {
    let mut out = Vec::with_capacity(items.len() + 1);
    let mut header = Status { name: base.to_string(), ..Default::default() };
    let mut all_stale = !items.is_empty();
    for (name, status, received) in items {
        let mut item = status.clone();
        item.name = format!("{base}/{name}");
        if timeout > 0.0 && now - received > timeout {
            item.level = STALE;
        }
        if item.level != STALE {
            all_stale = false;
        }
        header.level = header.level.max(item.level);
        header.values.push(diagnostic_msgs::KeyValue { key: name.clone(), value: item.message.clone() });
        out.push(item);
    }
    if header.level == STALE && !all_stale {
        header.level = ERROR;
    }
    header.message = level_message(header.level, all_stale).to_string();
    out.insert(0, header);
    out
}

/// The aggregated statuses of the latest status of every name
fn aggregate(config: &AnalyzerConfig, latest: &BTreeMap<String, (Status, f64)>, now: f64) -> Vec<Status> {
    let prefix = if config.path.is_empty() { String::new() } else { format!("/{}", config.path) };
    let mut out = Vec::new();
    let mut matched = vec![false; latest.len()];
    for analyzer in &config.analyzers {
        let items: Vec<(String, Status, f64)> = latest
            .iter()
            .enumerate()
            .filter(|(_, (name, _))| analyzer.matches(name))
            .map(|(i, (name, (status, t)))| {
                matched[i] = true;
                (analyzer.item_name(name), status.clone(), *t)
            })
            .collect();
        if !items.is_empty() {
            out.extend(report_group(
                &format!("{prefix}/{}", analyzer.path.trim_matches('/')),
                &items,
                now,
                analyzer.timeout,
            ));
        }
    }
    let other: Vec<(String, Status, f64)> = latest
        .iter()
        .zip(&matched)
        .filter(|(_, m)| !**m)
        .map(|((name, (status, t)), _)| (name.trim_start_matches('/').to_string(), status.clone(), *t))
        .collect();
    if !other.is_empty() {
        out.extend(report_group(&format!("{prefix}/Other"), &other, now, 5.0));
    }
    out
}

fn main() -> Result<()> {
    bitbots_core::run("diagnostic_aggregator", |node| async move {
        let params = node.params::<Config>()?.get();
        let path: PathBuf = if params.analyzers.is_empty() {
            bitbots_launch::find_package("bitbots_diagnostic")?.join("config/analyzers.yaml")
        } else {
            params.analyzers.clone().into()
        };
        let text = std::fs::read_to_string(&path).with_context(|| format!("Cannot read {}", path.display()))?;
        let config = AnalyzerConfig::parse(&text).with_context(|| format!("Invalid analyzers {}", path.display()))?;
        tracing::info!("{} analyzers, publishing with {} Hz", config.analyzers.len(), config.pub_rate);
        let diagnostics =
            node.subscriber::<diagnostic_msgs::DiagnosticArray>("/diagnostics", Qos::default().depth(100)).await?;
        let aggregated = node.publisher::<diagnostic_msgs::DiagnosticArray>("/diagnostics_agg", Qos::default()).await?;
        let toplevel = node.publisher::<Status>("/diagnostics_toplevel_state", Qos::default()).await?;
        let mut latest: BTreeMap<String, (Status, f64)> = BTreeMap::new();
        let mut timer = node.clock().interval(Duration::from_secs_f64(1.0 / config.pub_rate.max(0.01)));
        loop {
            tokio::select! {
                msg = diagnostics.recv() => {
                    let now = node.clock().now().as_secs_f64();
                    for status in msg.status {
                        latest.insert(status.name.clone(), (status, now));
                    }
                }
                now = timer.tick() => {
                    let status = aggregate(&config, &latest, now.as_secs_f64());
                    let level = status.iter().map(|s| s.level).max().unwrap_or(OK);
                    toplevel.publish(&Status { name: "toplevel_state".into(), level, message: level_message(level, false).into(), ..Default::default() })?;
                    aggregated.publish(&diagnostic_msgs::DiagnosticArray { header: Some(now.header("")), status })?;
                }
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn status(name: &str, level: u32, message: &str) -> Status {
        Status { name: name.into(), level, message: message.into(), ..Default::default() }
    }

    #[test]
    fn groups_like_the_hcm_expects() {
        let config = AnalyzerConfig::parse(include_str!("../config/analyzers.yaml")).unwrap();
        assert_eq!(config.path, "Robot");
        assert_eq!(config.analyzers.len(), 3);
        let mut latest = BTreeMap::new();
        latest.insert(
            "robot_node: DS head_pitch_joint".to_string(),
            (status("robot_node: DS head_pitch_joint", OK, "OK"), 10.0),
        );
        latest.insert(
            "robot_node: DS l_elbow_joint".to_string(),
            (status("robot_node: DS l_elbow_joint", ERROR, "Fault 0x01"), 10.0),
        );
        latest.insert("something else".to_string(), (status("something else", WARN, "x"), 10.0));
        let out = aggregate(&config, &latest, 10.5);
        let names: Vec<&str> = out.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "/Robot/Servos",
                "/Robot/Servos/head_pitch_joint",
                "/Robot/Servos/l_elbow_joint",
                "/Robot/Other",
                "/Robot/Other/something else"
            ]
        );
        assert_eq!((out[0].level, out[0].message.as_str()), (ERROR, "Error"));
        // One stale motor (timeout 1 s) makes the servo group an error, all stale makes it stale
        latest.get_mut("robot_node: DS l_elbow_joint").unwrap().0.level = OK;
        latest.get_mut("robot_node: DS l_elbow_joint").unwrap().1 = 8.0;
        assert_eq!(aggregate(&config, &latest, 10.5)[0].level, ERROR);
        assert_eq!(aggregate(&config, &latest, 20.0)[0].level, STALE);
        assert_eq!(aggregate(&config, &latest, 20.0)[0].message, "All Stale");
    }
}
