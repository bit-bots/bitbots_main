//! Actions: long running goals with feedback, a result and cancellation.
//!
//! Protocol: a goal is one zenoh query on `a/<name>/goal` (payload: goal, attachment: goal id).
//! The server answers the same query with a stream of replies, each tagged in the attachment:
//! `ACCEPTED`/`REJECTED` first, then any number of `FEEDBACK`, then exactly one final status
//! (`SUCCEEDED`, `ABORTED`, `CANCELED`). Cancellation is a query on `a/<name>/cancel` with the goal id.

use std::{
    collections::HashMap,
    marker::PhantomData,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    time::Duration,
};

use anyhow::{Result, anyhow, bail};
use bitbots_msgs::{Action, Msg};
use parking_lot::Mutex;
use prost::Message as _;
use tokio::sync::{mpsc, oneshot, watch};
use zenoh::{Wait, bytes::ZBytes, liveliness::LivelinessToken, query::Query};

use crate::Node;

/// Status of a goal
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum GoalStatus {
    Accepted = 0,
    Feedback = 1,
    Succeeded = 2,
    Aborted = 3,
    Canceled = 4,
    Rejected = 5,
}

impl GoalStatus {
    fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            0 => Self::Accepted,
            1 => Self::Feedback,
            2 => Self::Succeeded,
            3 => Self::Aborted,
            4 => Self::Canceled,
            5 => Self::Rejected,
            _ => return None,
        })
    }

    pub fn is_final(self) -> bool {
        matches!(self, Self::Succeeded | Self::Aborted | Self::Canceled | Self::Rejected)
    }
}

/// Default maximum duration of a goal (the query is closed afterwards)
pub const DEFAULT_GOAL_TIMEOUT: Duration = Duration::from_secs(3600);

type CancelMap = Arc<Mutex<HashMap<u64, watch::Sender<bool>>>>;
type ResultReceiver<R> = oneshot::Receiver<Result<(GoalStatus, R)>>;

/// Server side of an action
pub struct ActionServer<A: Action> {
    rx: mpsc::Receiver<Query>,
    cancels: CancelMap,
    name: String,
    _goal_queryable: zenoh::query::Queryable<()>,
    _cancel_queryable: zenoh::query::Queryable<()>,
    _token: LivelinessToken,
    _type: PhantomData<fn() -> A>,
}

/// A goal that was received but not yet accepted or rejected
pub struct PendingGoal<A: Action> {
    pub goal: A::Goal,
    pub id: u64,
    query: Query,
    cancels: CancelMap,
}

/// An accepted goal. Dropping it without a final status aborts the goal.
pub struct GoalHandle<A: Action> {
    pub goal: A::Goal,
    pub id: u64,
    query: Option<Query>,
    cancel_rx: watch::Receiver<bool>,
    cancels: CancelMap,
    _type: PhantomData<fn() -> A>,
}

fn reply(query: &Query, status: GoalStatus, payload: Vec<u8>) -> Result<()> {
    query
        .reply(query.key_expr().clone(), payload)
        .attachment(ZBytes::from(vec![status as u8]))
        .wait()
        .map_err(|e| anyhow!("Failed to reply to goal: {e}"))
}

impl<A: Action> PendingGoal<A> {
    pub fn accept(self) -> Result<GoalHandle<A>> {
        reply(&self.query, GoalStatus::Accepted, Vec::new())?;
        let (tx, rx) = watch::channel(false);
        self.cancels.lock().insert(self.id, tx);
        Ok(GoalHandle {
            goal: self.goal,
            id: self.id,
            query: Some(self.query),
            cancel_rx: rx,
            cancels: self.cancels,
            _type: PhantomData,
        })
    }

    pub fn reject(self) -> Result<()> {
        reply(&self.query, GoalStatus::Rejected, Vec::new())
    }
}

impl<A: Action> GoalHandle<A> {
    pub fn feedback(&self, feedback: &A::Feedback) -> Result<()> {
        match &self.query {
            Some(q) => reply(q, GoalStatus::Feedback, feedback.encode_to_vec()),
            None => Ok(()),
        }
    }

    fn finish(&mut self, status: GoalStatus, result: &A::Result) -> Result<()> {
        self.cancels.lock().remove(&self.id);
        match self.query.take() {
            Some(q) => reply(&q, status, result.encode_to_vec()),
            None => Ok(()),
        }
    }

    pub fn succeed(mut self, result: &A::Result) -> Result<()> {
        self.finish(GoalStatus::Succeeded, result)
    }

    pub fn abort(mut self, result: &A::Result) -> Result<()> {
        self.finish(GoalStatus::Aborted, result)
    }

    pub fn canceled(mut self, result: &A::Result) -> Result<()> {
        self.finish(GoalStatus::Canceled, result)
    }

    /// Whether the client requested cancellation
    pub fn is_cancel_requested(&self) -> bool {
        *self.cancel_rx.borrow()
    }

    /// Completes when the client requests cancellation
    pub async fn cancel_requested(&mut self) {
        let _ = self.cancel_rx.wait_for(|c| *c).await;
    }
}

impl<A: Action> Drop for GoalHandle<A> {
    fn drop(&mut self) {
        if self.query.is_some() {
            tracing::warn!("Goal {} was dropped without a result, aborting it", self.id);
            let _ = self.finish(GoalStatus::Aborted, &A::Result::new());
        }
    }
}

impl<A: Action> ActionServer<A> {
    pub(crate) async fn declare(node: &Node, name: &str) -> Result<Self> {
        let name = node.resolve(name)?;
        let keys = node.context().keys().clone();
        let (rx, goal_queryable) = crate::service::declare_queue(node, keys.action_goal(&name), &name).await?;
        let cancels: CancelMap = Arc::default();
        let c = cancels.clone();
        let cancel_queryable = node
            .context()
            .session()
            .declare_queryable(keys.action_cancel(&name))
            .callback(move |query| {
                let id = query
                    .payload()
                    .and_then(|p| p.to_bytes().get(..8).map(|b| u64::from_le_bytes(b.try_into().unwrap())));
                let found = id.and_then(|id| c.lock().get(&id).map(|tx| tx.send_replace(true))).is_some();
                let _ = query.reply(query.key_expr().clone(), vec![u8::from(found)]).wait();
            })
            .await
            .map_err(|e| anyhow!("Failed to declare action {name}: {e}"))?;
        let token = node.declare_token("act", &name, A::TYPE_NAME, None).await?;
        Ok(Self {
            rx,
            cancels,
            name,
            _goal_queryable: goal_queryable,
            _cancel_queryable: cancel_queryable,
            _token: token,
            _type: PhantomData,
        })
    }

    /// Waits for the next goal (to be accepted or rejected)
    pub async fn recv_pending(&mut self) -> Option<PendingGoal<A>> {
        loop {
            let query = self.rx.recv().await?;
            let id = query
                .attachment()
                .and_then(|a| a.to_bytes().get(..8).map(|b| u64::from_le_bytes(b.try_into().unwrap())));
            let payload = query.payload().map(|p| p.to_bytes().into_owned()).unwrap_or_default();
            match (id, A::Goal::decode(payload.as_slice())) {
                (Some(id), Ok(goal)) => return Some(PendingGoal { goal, id, query, cancels: self.cancels.clone() }),
                _ => {
                    let _ = query.reply_err("Invalid goal").wait();
                }
            }
        }
    }

    /// Waits for the next goal and accepts it
    pub async fn recv(&mut self) -> Option<GoalHandle<A>> {
        loop {
            let pending = self.recv_pending().await?;
            match pending.accept() {
                Ok(handle) => return Some(handle),
                Err(e) => tracing::warn!("{e}"),
            }
        }
    }

    pub fn name(&self) -> &str {
        &self.name
    }
}

/// Client side of an action
#[derive(Clone)]
pub struct ActionClient<A: Action> {
    node: Node,
    name: String,
    goal_timeout: Duration,
    _type: PhantomData<fn() -> A>,
}

/// Client side handle of a sent goal
pub struct GoalClient<A: Action> {
    pub id: u64,
    feedback_rx: mpsc::UnboundedReceiver<A::Feedback>,
    result_rx: Option<ResultReceiver<A::Result>>,
    node: Node,
    name: String,
}

static GOAL_COUNTER: AtomicU64 = AtomicU64::new(1);

impl<A: Action> ActionClient<A> {
    pub(crate) fn new(node: &Node, name: &str) -> Result<Self> {
        Ok(Self {
            node: node.clone(),
            name: node.resolve(name)?,
            goal_timeout: DEFAULT_GOAL_TIMEOUT,
            _type: PhantomData,
        })
    }

    pub fn with_goal_timeout(mut self, timeout: Duration) -> Self {
        self.goal_timeout = timeout;
        self
    }

    /// Sends a goal and waits until the server accepted or rejected it
    pub async fn send_goal(&self, goal: &A::Goal) -> Result<GoalClient<A>> {
        let id = crate::meta::publisher_id(self.node.fqn(), &self.name, GOAL_COUNTER.fetch_add(1, Ordering::Relaxed))
            ^ (crate::time::wall_now().as_nanos() as u64);
        let ctx = self.node.context();
        let replies = ctx
            .session()
            .get(ctx.keys().action_goal(&self.name))
            .payload(goal.encode_to_vec())
            .attachment(ZBytes::from(id.to_le_bytes().to_vec()))
            .consolidation(zenoh::query::ConsolidationMode::None)
            .target(zenoh::query::QueryTarget::BestMatching)
            .timeout(self.goal_timeout)
            .await
            .map_err(|e| anyhow!("Sending goal to {} failed: {e}", self.name))?;

        let (accept_tx, accept_rx) = oneshot::channel::<Result<bool>>();
        let (feedback_tx, feedback_rx) = mpsc::unbounded_channel();
        let (result_tx, result_rx) = oneshot::channel();
        let name = self.name.clone();
        tokio::spawn(async move {
            let mut accept_tx = Some(accept_tx);
            let mut result_tx = Some(result_tx);
            while let Ok(reply) = replies.recv_async().await {
                let sample = match reply.result() {
                    Ok(s) => s,
                    Err(e) => {
                        let msg = anyhow!("Action {name} failed: {}", String::from_utf8_lossy(&e.payload().to_bytes()));
                        if let Some(tx) = accept_tx.take() {
                            let _ = tx.send(Err(msg));
                        } else if let Some(tx) = result_tx.take() {
                            let _ = tx.send(Err(msg));
                        }
                        return;
                    }
                };
                let status =
                    sample.attachment().and_then(|a| a.to_bytes().first().copied()).and_then(GoalStatus::from_u8);
                let payload = sample.payload().to_bytes();
                match status {
                    Some(GoalStatus::Accepted) => {
                        if let Some(tx) = accept_tx.take() {
                            let _ = tx.send(Ok(true));
                        }
                    }
                    Some(GoalStatus::Rejected) => {
                        if let Some(tx) = accept_tx.take() {
                            let _ = tx.send(Ok(false));
                        }
                        return;
                    }
                    Some(GoalStatus::Feedback) => {
                        if let Ok(fb) = A::Feedback::decode(payload.as_ref()) {
                            let _ = feedback_tx.send(fb);
                        }
                    }
                    Some(status) => {
                        let result = A::Result::decode(payload.as_ref())
                            .map(|r| (status, r))
                            .map_err(|e| anyhow!("Invalid result of {name}: {e}"));
                        if let Some(tx) = result_tx.take() {
                            let _ = tx.send(result);
                        }
                        return;
                    }
                    None => tracing::warn!("Invalid reply of action {name}"),
                }
            }
            let err = || anyhow!("Action server {name} is not available or the goal timed out");
            if let Some(tx) = accept_tx.take() {
                let _ = tx.send(Err(err()));
            } else if let Some(tx) = result_tx.take() {
                let _ = tx.send(Err(err()));
            }
        });

        match accept_rx.await {
            Ok(Ok(true)) => Ok(GoalClient {
                id,
                feedback_rx,
                result_rx: Some(result_rx),
                node: self.node.clone(),
                name: self.name.clone(),
            }),
            Ok(Ok(false)) => bail!("Goal was rejected by {}", self.name),
            Ok(Err(e)) => Err(e),
            Err(_) => bail!("Action {} closed unexpectedly", self.name),
        }
    }

    pub async fn wait_for_server(&self, timeout: Duration) -> bool {
        self.node.wait_for_graph("act", &self.name, timeout).await
    }

    pub async fn is_available(&self) -> bool {
        self.node.graph_has("act", &self.name).await
    }

    pub fn name(&self) -> &str {
        &self.name
    }
}

impl<A: Action> GoalClient<A> {
    /// Next feedback, `None` once the goal finished
    pub async fn feedback(&mut self) -> Option<A::Feedback> {
        self.feedback_rx.recv().await
    }

    /// Waits for the final status and result
    pub async fn result(&mut self) -> Result<(GoalStatus, A::Result)> {
        let rx = self.result_rx.take().ok_or_else(|| anyhow!("Result was already taken"))?;
        rx.await.map_err(|_| anyhow!("Action {} closed unexpectedly", self.name))?
    }

    /// Requests cancellation. Returns whether the server knew the goal.
    pub async fn cancel(&self) -> Result<bool> {
        let ctx = self.node.context();
        let replies = ctx
            .session()
            .get(ctx.keys().action_cancel(&self.name))
            .payload(self.id.to_le_bytes().to_vec())
            .timeout(crate::service::DEFAULT_TIMEOUT)
            .await
            .map_err(|e| anyhow!("Canceling goal failed: {e}"))?;
        let mut found = false;
        while let Ok(reply) = replies.recv_async().await {
            if let Ok(sample) = reply.result() {
                found |= sample.payload().to_bytes().first() == Some(&1);
            }
        }
        Ok(found)
    }
}
