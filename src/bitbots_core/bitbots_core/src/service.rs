//! Services (request/response) on top of zenoh queryables.
//!
//! Servers receive requests in their own task (`recv().await` in a `select!` loop, keeping the node
//! single-threaded and lock-free) or through [`Node::serve`] with an async handler.
//! Service timeouts are measured in wall time, as they guard against unreachable servers.

use std::{marker::PhantomData, time::Duration};

use anyhow::{Result, anyhow, bail};
use bitbots_msgs::Service;
use prost::Message as _;
use tokio::sync::mpsc;
use zenoh::{Wait, liveliness::LivelinessToken, query::Query};

use crate::Node;

pub const DEFAULT_TIMEOUT: Duration = Duration::from_secs(10);
const QUEUE: usize = 64;

/// A service server. Requests are queued until taken with [`ServiceServer::recv`].
pub struct ServiceServer<S: Service> {
    rx: mpsc::Receiver<Query>,
    name: String,
    _queryable: zenoh::query::Queryable<()>,
    _token: LivelinessToken,
    _type: PhantomData<fn() -> S>,
}

/// A request that must be answered with [`ServiceRequest::respond`] (or [`ServiceRequest::error`])
pub struct ServiceRequest<S: Service> {
    pub request: S::Request,
    query: Query,
}

impl<S: Service> ServiceRequest<S> {
    pub fn respond(self, response: &S::Response) -> Result<()> {
        self.query
            .reply(self.query.key_expr().clone(), response.encode_to_vec())
            .wait()
            .map_err(|e| anyhow!("Failed to reply: {e}"))
    }

    pub fn error(self, message: &str) -> Result<()> {
        self.query.reply_err(message.to_string()).wait().map_err(|e| anyhow!("Failed to reply: {e}"))
    }
}

/// Declares a queryable whose queries are queued into a channel (used by servers and language bindings)
pub async fn declare_queue(
    node: &Node,
    key: String,
    name: &str,
) -> Result<(mpsc::Receiver<Query>, zenoh::query::Queryable<()>)> {
    let (tx, rx) = mpsc::channel(QUEUE);
    let name_owned = name.to_string();
    let queryable = node
        .context()
        .session()
        .declare_queryable(key)
        .complete(true)
        .callback(move |query| {
            if let Err(mpsc::error::TrySendError::Full(query)) = tx.try_send(query) {
                tracing::warn!("Request queue of {name_owned} is full, rejecting request");
                let _ = query.reply_err("server busy").wait();
            }
        })
        .await
        .map_err(|e| anyhow!("Failed to declare {name}: {e}"))?;
    Ok((rx, queryable))
}

impl<S: Service> ServiceServer<S> {
    pub(crate) async fn declare(node: &Node, name: &str) -> Result<Self> {
        let name = node.resolve(name)?;
        let key = node.context().keys().service(&name);
        let (rx, queryable) = declare_queue(node, key, &name).await?;
        let token = node.declare_token("srv", &name, S::TYPE_NAME, None).await?;
        Ok(Self { rx, name, _queryable: queryable, _token: token, _type: PhantomData })
    }

    /// Waits for the next request. Invalid requests are answered with an error and skipped.
    pub async fn recv(&mut self) -> Option<ServiceRequest<S>> {
        loop {
            let query = self.rx.recv().await?;
            let payload = query.payload().map(|p| p.to_bytes().into_owned()).unwrap_or_default();
            match S::Request::decode(payload.as_slice()) {
                Ok(request) => return Some(ServiceRequest { request, query }),
                Err(e) => {
                    let _ = query.reply_err(format!("Invalid request: {e}")).wait();
                }
            }
        }
    }

    pub fn name(&self) -> &str {
        &self.name
    }
}

/// A service client
#[derive(Clone)]
pub struct ServiceClient<S: Service> {
    node: Node,
    name: String,
    key: String,
    timeout: Duration,
    _type: PhantomData<fn() -> S>,
}

impl<S: Service> ServiceClient<S> {
    pub(crate) fn new(node: &Node, name: &str) -> Result<Self> {
        let name = node.resolve(name)?;
        let key = node.context().keys().service(&name);
        Ok(Self { node: node.clone(), name, key, timeout: DEFAULT_TIMEOUT, _type: PhantomData })
    }

    /// Sets the default timeout of [`ServiceClient::call`]
    pub fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    pub async fn call(&self, request: &S::Request) -> Result<S::Response> {
        self.call_timeout(request, self.timeout).await
    }

    pub async fn call_timeout(&self, request: &S::Request, timeout: Duration) -> Result<S::Response> {
        let replies = self
            .node
            .context()
            .session()
            .get(&self.key)
            .payload(request.encode_to_vec())
            .timeout(timeout)
            .target(zenoh::query::QueryTarget::BestMatching)
            .await
            .map_err(|e| anyhow!("Calling {} failed: {e}", self.name))?;
        let Ok(reply) = replies.recv_async().await else {
            bail!("Service {} is not available (no reply within {timeout:?})", self.name);
        };
        match reply.result() {
            Ok(sample) => S::Response::decode(sample.payload().to_bytes().as_ref())
                .map_err(|e| anyhow!("Invalid response from {}: {e}", self.name)),
            Err(err) => bail!("Service {} failed: {}", self.name, String::from_utf8_lossy(&err.payload().to_bytes())),
        }
    }

    /// Whether a server is currently available
    pub async fn is_available(&self) -> bool {
        self.node.graph_has("srv", &self.name).await
    }

    /// Waits (wall time) until a server is available
    pub async fn wait_for_service(&self, timeout: Duration) -> bool {
        self.node.wait_for_graph("srv", &self.name, timeout).await
    }

    pub fn name(&self) -> &str {
        &self.name
    }
}
