//! Client for the global parameter blackboard (and the parameters of other nodes).
//!
//! The blackboard is a node (`bitbots_blackboard_server`, default name `/blackboard`) that holds the global
//! configuration (field dimensions, team settings, robot type, ...) loaded from YAML files. It speaks the
//! same parameter protocol as every node, but accepts undeclared values.
//!
//! ```ignore
//! let field: FieldConfig = node.blackboard().get_params("field").await?;
//! let mut field_rx = node.blackboard().watch_params::<FieldConfig>("field").await?; // follows changes
//! ```

use std::{collections::BTreeMap, sync::Arc, time::Duration};

use anyhow::{Result, anyhow, bail};
use serde::de::DeserializeOwned;
use tokio::sync::watch;
use zenoh::Wait;

use crate::{
    Node,
    params::{ParamDescriptor, Params, SetResults, Value, tree_get},
};

/// Default name of the blackboard node
pub const BLACKBOARD_NODE: &str = "/parameter_blackboard";
const TIMEOUT: Duration = Duration::from_secs(5);

/// Parameter client of a (remote) node
#[derive(Clone)]
pub struct Blackboard {
    node: Node,
    target: String,
}

impl Blackboard {
    pub(crate) fn new(node: &Node) -> Self {
        let target = std::env::var("BB_BLACKBOARD").unwrap_or_else(|_| BLACKBOARD_NODE.to_string());
        Self::for_node(node, &target)
    }

    pub(crate) fn for_node(node: &Node, target: &str) -> Self {
        Self { node: node.clone(), target: target.to_string() }
    }

    pub fn target(&self) -> &str {
        &self.target
    }

    async fn query(&self, op: &str, request: Value) -> Result<Value> {
        let ctx = self.node.context();
        let replies = ctx
            .session()
            .get(ctx.keys().params(&self.target, op))
            .payload(serde_json::to_vec(&request)?)
            .timeout(TIMEOUT)
            .await
            .map_err(|e| anyhow!("Parameter request to {} failed: {e}", self.target))?;
        let reply = replies
            .recv_async()
            .await
            .map_err(|_| anyhow!("{} is not available (no reply to parameter request)", self.target))?;
        let sample = reply
            .result()
            .map_err(|e| anyhow!("{}: {}", self.target, String::from_utf8_lossy(&e.payload().to_bytes())))?;
        Ok(serde_json::from_slice(&sample.payload().to_bytes())?)
    }

    /// Descriptors and the full value tree
    pub async fn list(&self) -> Result<(Vec<ParamDescriptor>, Value)> {
        let response = self.query("list", Value::Null).await?;
        let descriptors =
            serde_json::from_value(response.get("descriptors").cloned().unwrap_or_default()).unwrap_or_default();
        Ok((descriptors, response.get("values").cloned().unwrap_or(Value::Null)))
    }

    /// Value (or subtree) at a dotted path
    pub async fn get_value(&self, path: &str) -> Result<Value> {
        let response = self.query("get", serde_json::json!({ "paths": [path] })).await?;
        response
            .get("values")
            .and_then(|v| v.get(path))
            .cloned()
            .ok_or_else(|| anyhow!("Parameter '{path}' does not exist on {}", self.target))
    }

    /// Typed value at a dotted path
    pub async fn get<T: DeserializeOwned>(&self, path: &str) -> Result<T> {
        let value = self.get_value(path).await?;
        serde_json::from_value(value)
            .map_err(|e| anyhow!("Parameter '{path}' of {} has an unexpected type: {e}", self.target))
    }

    /// Subtree as parameter struct
    pub async fn get_params<P: Params>(&self, prefix: &str) -> Result<P> {
        let value = self.get_value(prefix).await?;
        P::from_value(&value).map_err(|e| anyhow!("Invalid parameters '{prefix}' on {}: {e}", self.target))
    }

    pub async fn set(&self, path: &str, value: impl Into<Value>) -> Result<()> {
        let results = self.set_many(BTreeMap::from([(path.to_string(), value.into())])).await?;
        match results.get(path) {
            Some(None) => Ok(()),
            Some(Some(e)) => bail!("Setting '{path}' on {} failed: {e}", self.target),
            None => bail!("Setting '{path}' on {} failed", self.target),
        }
    }

    pub async fn set_many(&self, values: BTreeMap<String, Value>) -> Result<SetResults> {
        let response = self.query("set", serde_json::json!({ "values": values })).await?;
        Ok(serde_json::from_value(response.get("results").cloned().unwrap_or_default())?)
    }

    /// Waits (wall time) until the node answers parameter requests
    #[allow(clippy::disallowed_methods)]
    pub async fn wait_available(&self, timeout: Duration) -> Result<()> {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            if self.query("get", serde_json::json!({ "paths": [] })).await.is_ok() {
                return Ok(());
            }
            if std::time::Instant::now() >= deadline {
                bail!("{} is not available after {timeout:?}", self.target);
            }
            tokio::time::sleep(Duration::from_millis(200)).await;
        }
    }

    /// Typed view of a subtree that follows changes
    pub async fn watch_params<P: Params>(&self, prefix: &str) -> Result<watch::Receiver<Arc<P>>> {
        let (tx, rx) = watch::channel(Arc::new(self.get_params::<P>(prefix).await?));
        let this = self.clone();
        let prefix = prefix.to_string();
        let ctx = self.node.context();
        let (event_tx, mut event_rx) = tokio::sync::mpsc::unbounded_channel::<()>();
        let prefix_dot = format!("{prefix}.");
        let p2 = prefix.clone();
        let sub = ctx
            .session()
            .declare_subscriber(ctx.keys().param_events(&self.target))
            .callback(move |sample| {
                let Ok(event) = serde_json::from_slice::<Value>(&sample.payload().to_bytes()) else { return };
                let affected = event
                    .get("values")
                    .and_then(Value::as_object)
                    .is_some_and(|v| v.keys().any(|k| p2.is_empty() || k == &p2 || k.starts_with(&prefix_dot)));
                if affected {
                    let _ = event_tx.send(());
                }
            })
            .wait()
            .map_err(|e| anyhow!("{e}"))?;
        tokio::spawn(async move {
            let _sub = sub;
            while event_rx.recv().await.is_some() {
                match this.get_params::<P>(&prefix).await {
                    Ok(p) => {
                        if tx.send(Arc::new(p)).is_err() {
                            break;
                        }
                    }
                    Err(e) => tracing::warn!("{e}"),
                }
            }
        });
        Ok(rx)
    }

    /// Value tree of the whole node
    pub async fn tree(&self) -> Result<Value> {
        Ok(self.list().await?.1)
    }

    /// Reads a dotted path from a fetched tree (helper for batch reads)
    pub fn lookup<'a>(tree: &'a Value, path: &str) -> Option<&'a Value> {
        tree_get(tree, path)
    }
}
