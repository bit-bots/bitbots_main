use std::collections::BTreeSet;
use std::fs;
use std::path::Path;

use anyhow::{Context, Result};
use serde::Deserialize;

fn default_node_name() -> String {
    "zenoh_domain_bridge".to_string()
}

fn default_service_timeout_ms() -> u64 {
    600_000
}

fn default_zenoh_mode() -> String {
    "peer".to_string()
}

fn default_express() -> bool {
    false
}

fn default_shm() -> bool {
    false
}

#[derive(Debug, Clone, Deserialize)]
pub struct BridgeConfig {
    #[serde(default = "default_node_name")]
    pub node_name: String,
    #[serde(default)]
    pub zenoh_connect: Option<String>,
    #[serde(default = "default_zenoh_mode")]
    pub zenoh_mode: String,
    #[serde(default = "default_express")]
    pub express: bool,
    #[serde(default = "default_shm")]
    pub shm: bool,
    #[serde(default = "default_service_timeout_ms")]
    pub service_timeout_ms: u64,
    #[serde(default)]
    pub rules: Vec<RouteRule>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct RouteRule {
    pub from_domain: u32,
    pub to_domains: Vec<u32>,
    pub from_topic: String,
    pub to_topic: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RouteTarget {
    pub domain: u32,
    pub topic: String,
}

fn normalize_topic(t: &str) -> String {
    let trimmed = t.trim();
    if trimmed.starts_with('/') {
        trimmed.to_string()
    } else {
        format!("/{trimmed}")
    }
}

impl RouteRule {
    /// Match a ROS 2 topic/service name (with leading '/') on `domain`.
    /// Supports exact matches (e.g. `/clock`) and trailing `/*` prefix matches
    /// (e.g. `/robot11/*` -> `/*` or `/fake_motion/*` -> `/robot11/fake_motion/*`).
    pub fn match_and_rewrite(&self, domain: u32, topic: &str) -> Option<Vec<RouteTarget>> {
        if domain != self.from_domain {
            return None;
        }
        let norm_from = normalize_topic(&self.from_topic);
        let norm_to = normalize_topic(&self.to_topic);
        let norm_topic = normalize_topic(topic);

        let rewritten = if let Some(prefix) = norm_from.strip_suffix('*') {
            if !norm_topic.starts_with(prefix) || norm_topic.len() <= prefix.len() {
                return None;
            }
            let suffix = &norm_topic[prefix.len()..];
            let dst_prefix = norm_to.strip_suffix('*').unwrap_or(&norm_to);
            format!("{dst_prefix}{suffix}")
        } else if norm_topic == norm_from {
            norm_to
        } else {
            return None;
        };

        let targets: Vec<RouteTarget> = self
            .to_domains
            .iter()
            .copied()
            .filter(|&d| d != domain || rewritten != norm_topic)
            .map(|d| RouteTarget {
                domain: d,
                topic: rewritten.clone(),
            })
            .collect();

        if targets.is_empty() {
            None
        } else {
            Some(targets)
        }
    }
}

impl BridgeConfig {
    pub fn from_file(path: &Path) -> Result<Self> {
        let raw = fs::read_to_string(path)
            .with_context(|| format!("Failed to read bridge config '{}'", path.display()))?;
        let cfg: Self = serde_yaml::from_str(&raw)
            .with_context(|| format!("Failed to parse YAML bridge config '{}'", path.display()))?;
        Ok(cfg)
    }

    pub fn all_domains(&self) -> BTreeSet<u32> {
        let mut domains = BTreeSet::new();
        for rule in &self.rules {
            domains.insert(rule.from_domain);
            for &d in &rule.to_domains {
                domains.insert(d);
            }
        }
        domains
    }

    pub fn match_targets(&self, domain: u32, topic: &str) -> Vec<RouteTarget> {
        let mut out = Vec::new();
        for rule in &self.rules {
            if let Some(targets) = rule.match_and_rewrite(domain, topic) {
                for t in targets {
                    if !out.contains(&t) {
                        out.push(t);
                    }
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_and_wildcard_rewriting() {
        let cfg = BridgeConfig {
            node_name: "bridge".into(),
            zenoh_connect: None,
            zenoh_mode: "peer".into(),
            express: false,
            shm: false,
            service_timeout_ms: 600_000,
            rules: vec![
                RouteRule {
                    from_domain: 0,
                    to_domains: vec![11, 12],
                    from_topic: "/clock".into(),
                    to_topic: "/clock".into(),
                },
                RouteRule {
                    from_domain: 0,
                    to_domains: vec![11],
                    from_topic: "/robot11/*".into(),
                    to_topic: "/*".into(),
                },
                RouteRule {
                    from_domain: 11,
                    to_domains: vec![0],
                    from_topic: "/fake_motion/*".into(),
                    to_topic: "/robot11/fake_motion/*".into(),
                },
            ],
        };

        assert_eq!(
            cfg.match_targets(0, "/clock"),
            vec![
                RouteTarget {
                    domain: 11,
                    topic: "/clock".into()
                },
                RouteTarget {
                    domain: 12,
                    topic: "/clock".into()
                },
            ]
        );
        assert_eq!(
            cfg.match_targets(0, "/robot11/ground_truth/pose"),
            vec![RouteTarget {
                domain: 11,
                topic: "/ground_truth/pose".into()
            }]
        );
        assert_eq!(
            cfg.match_targets(11, "/fake_motion/cmd_vel"),
            vec![RouteTarget {
                domain: 0,
                topic: "/robot11/fake_motion/cmd_vel".into()
            }]
        );
        assert!(cfg.match_targets(12, "/fake_motion/cmd_vel").is_empty());
    }
}
