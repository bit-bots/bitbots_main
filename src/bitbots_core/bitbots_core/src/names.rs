//! Name resolution (namespaces, private names, remapping) and the zenoh key expression layout.
//!
//! Key layout (all below `bb/<domain>`):
//!
//! | Key                                   | Purpose                                         |
//! |---------------------------------------|-------------------------------------------------|
//! | `t/<topic>`                           | Topic samples                                   |
//! | `s/<service>`                         | Service queryable                               |
//! | `a/<action>/goal`, `a/<action>/cancel`| Action queryables                               |
//! | `p/<node>/{list,get,set}`             | Node parameter queryables                       |
//! | `pe/<node>`                           | Parameter change events                         |
//! | `@/<kind>/<node>/<name>/<type>[/<id>]`| Liveliness tokens for graph discovery           |

use std::collections::HashMap;

use anyhow::{Result, bail};

/// Validates and normalizes an absolute name (`/a/b`)
pub fn validate(name: &str) -> Result<()> {
    if !name.starts_with('/') {
        bail!("Name '{name}' is not absolute");
    }
    if name.len() > 1 {
        for chunk in name[1..].split('/') {
            if chunk.is_empty() {
                bail!("Name '{name}' contains an empty segment");
            }
            if !chunk.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-' || c == '.') {
                bail!("Name '{name}' contains invalid characters (allowed: a-z A-Z 0-9 _ - .)");
            }
        }
    }
    Ok(())
}

/// Joins a namespace and a name
pub fn join(namespace: &str, name: &str) -> String {
    let ns = namespace.trim_end_matches('/');
    format!("{ns}/{}", name.trim_start_matches('/'))
}

/// Resolves names of a node to absolute names and applies remappings
#[derive(Debug, Clone)]
pub struct Resolver {
    pub namespace: String,
    pub node_name: String,
    remaps: HashMap<String, String>,
}

impl Resolver {
    pub fn new(namespace: &str, node_name: &str, remaps: &[(String, String)]) -> Result<Self> {
        let namespace = if namespace.is_empty() { "/".to_string() } else { namespace.to_string() };
        let namespace = if namespace.starts_with('/') { namespace } else { format!("/{namespace}") };
        let namespace = if namespace.len() > 1 { namespace.trim_end_matches('/').to_string() } else { namespace };
        validate(&namespace)?;
        let mut resolver = Self { namespace, node_name: node_name.to_string(), remaps: HashMap::new() };
        for (from, to) in remaps {
            let from = resolver.expand(from)?;
            let to = resolver.expand(to)?;
            resolver.remaps.insert(from, to);
        }
        Ok(resolver)
    }

    /// Fully qualified name of the node (`/ns/name`)
    pub fn node_fqn(&self) -> String {
        join(&self.namespace, &self.node_name)
    }

    fn expand(&self, name: &str) -> Result<String> {
        let resolved = if name.starts_with('/') {
            name.to_string()
        } else if let Some(private) = name.strip_prefix("~/") {
            join(&self.node_fqn(), private)
        } else if name == "~" {
            self.node_fqn()
        } else {
            join(&self.namespace, name)
        };
        validate(&resolved)?;
        Ok(resolved)
    }

    /// Resolves a (relative, private `~/` or absolute) name and applies remappings
    pub fn resolve(&self, name: &str) -> Result<String> {
        let expanded = self.expand(name)?;
        Ok(self.remaps.get(&expanded).cloned().unwrap_or(expanded))
    }
}

/// Encodes a name as a single key expression chunk (graph tokens)
pub fn encode_chunk(name: &str) -> String {
    let s = name.replace('%', "%25").replace('/', "%2F");
    if s.is_empty() { "%".to_string() } else { s }
}

pub fn decode_chunk(chunk: &str) -> String {
    if chunk == "%" { String::new() } else { chunk.replace("%2F", "/").replace("%25", "%") }
}

/// Key expression builder for one domain
#[derive(Debug, Clone)]
pub struct Keys {
    prefix: String,
}

impl Keys {
    pub fn new(domain: u32) -> Self {
        Self { prefix: format!("bb/{domain}") }
    }

    pub fn prefix(&self) -> &str {
        &self.prefix
    }

    pub fn topic(&self, topic: &str) -> String {
        format!("{}/t{topic}", self.prefix)
    }

    /// Topic name from a topic key (inverse of [`Keys::topic`])
    pub fn topic_from_key<'a>(&self, key: &'a str) -> Option<&'a str> {
        key.strip_prefix(&self.prefix)?.strip_prefix("/t")
    }

    pub fn all_topics(&self) -> String {
        format!("{}/t/**", self.prefix)
    }

    pub fn service(&self, service: &str) -> String {
        format!("{}/s{service}", self.prefix)
    }

    pub fn action_goal(&self, action: &str) -> String {
        format!("{}/a{action}/goal", self.prefix)
    }

    pub fn action_cancel(&self, action: &str) -> String {
        format!("{}/a{action}/cancel", self.prefix)
    }

    pub fn params(&self, node_fqn: &str, op: &str) -> String {
        format!("{}/p{node_fqn}/{op}", self.prefix)
    }

    pub fn param_events(&self, node_fqn: &str) -> String {
        format!("{}/pe{node_fqn}", self.prefix)
    }

    /// Liveliness token of a graph entity
    pub fn token(&self, kind: &str, node_fqn: &str, name: &str, type_name: &str, id: Option<u64>) -> String {
        let mut key = format!(
            "{}/@/{kind}/{}/{}/{}",
            self.prefix,
            encode_chunk(node_fqn),
            encode_chunk(name),
            encode_chunk(type_name)
        );
        if let Some(id) = id {
            key.push_str(&format!("/{id:016x}"));
        }
        key
    }

    pub fn all_tokens(&self) -> String {
        format!("{}/@/**", self.prefix)
    }

    /// Parses a liveliness token into a graph entity
    pub fn parse_token(&self, key: &str) -> Option<GraphEntity> {
        let rest = key.strip_prefix(&self.prefix)?.strip_prefix("/@/")?;
        let mut parts = rest.split('/');
        let kind = parts.next()?.to_string();
        let node = decode_chunk(parts.next()?);
        let name = decode_chunk(parts.next()?);
        let type_name = decode_chunk(parts.next()?);
        let id = parts.next().and_then(|id| u64::from_str_radix(id, 16).ok());
        Some(GraphEntity { kind, node, name, type_name, id })
    }
}

/// An entity of the communication graph, discovered via liveliness tokens
#[derive(Debug, Clone, PartialEq, Eq, Hash, serde::Serialize)]
pub struct GraphEntity {
    /// `node`, `pub`, `sub`, `srv`, `cli`, `act`
    pub kind: String,
    pub node: String,
    pub name: String,
    pub type_name: String,
    pub id: Option<u64>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resolution() {
        let r = Resolver::new("/robot", "loc", &[("lines".into(), "/vision/lines".into())]).unwrap();
        assert_eq!(r.resolve("pose").unwrap(), "/robot/pose");
        assert_eq!(r.resolve("/tf").unwrap(), "/tf");
        assert_eq!(r.resolve("~/debug").unwrap(), "/robot/loc/debug");
        assert_eq!(r.resolve("lines").unwrap(), "/vision/lines");
        assert!(r.resolve("a//b").is_err());
        let root = Resolver::new("", "n", &[]).unwrap();
        assert_eq!(root.resolve("x").unwrap(), "/x");
        assert_eq!(root.node_fqn(), "/n");
    }

    #[test]
    fn tokens_roundtrip() {
        let keys = Keys::new(3);
        let key = keys.token("pub", "/robot/loc", "/robot/pose", "geometry_msgs.Pose", Some(42));
        let e = keys.parse_token(&key).unwrap();
        assert_eq!(
            (e.kind.as_str(), e.node.as_str(), e.name.as_str(), e.id),
            ("pub", "/robot/loc", "/robot/pose", Some(42))
        );
        assert_eq!(keys.topic_from_key(&keys.topic("/a/b")), Some("/a/b"));
    }
}
