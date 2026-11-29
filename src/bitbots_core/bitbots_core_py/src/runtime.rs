//! Native runtime bindings: nodes, topics, timers, services, actions, parameters, tf and logging.
//!
//! Execution model: all middleware work happens on a process wide tokio runtime. Python callbacks are
//! never called from runtime threads. Instead, readiness events are queued and executed by the thread(s)
//! calling `spin`, like the rclpy executors. Samples stay in the (keep-last) subscriber queue until the
//! callback runs, so slow Python callbacks drop old samples instead of building up latency.

use std::{
    collections::{BTreeMap, HashMap, VecDeque},
    sync::{
        Arc, OnceLock,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::Duration,
};

use bitbots_core::{
    Context, Node, NodeOptions, Qos, Time,
    context::ContextOptions,
    params::{ParamDescriptor, Value},
    pubsub::{RawPublisher, RawSubscriber},
    tf::{StaticTfBroadcaster, TfBroadcaster, TfBuffer},
};
use bitbots_msgs::{geometry_msgs, py as msgpy};
use crossbeam_channel::{Receiver, Sender};
use parking_lot::Mutex;
use pyo3::{
    exceptions::{PyRuntimeError, PyTimeoutError, PyValueError},
    prelude::*,
    types::{PyBytes, PyDict, PyList},
};
use pyo3_stub_gen::derive::{gen_stub_pyclass, gen_stub_pyfunction, gen_stub_pymethods};
use zenoh::{Wait, bytes::ZBytes, query::Query};

// ------------------------------------------------------------------------------------------ process globals

fn runtime() -> &'static tokio::runtime::Runtime {
    static RT: OnceLock<tokio::runtime::Runtime> = OnceLock::new();
    RT.get_or_init(|| {
        tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .thread_name("bb-rt")
            .enable_all()
            .build()
            .expect("Failed to build the tokio runtime")
    })
}

static CONTEXT: OnceLock<Context> = OnceLock::new();

fn context(use_sim_time: Option<bool>) -> PyResult<Context> {
    if let Some(ctx) = CONTEXT.get() {
        return Ok(ctx.clone());
    }
    let ctx =
        runtime().block_on(Context::new(ContextOptions { use_sim_time, ..Default::default() })).map_err(to_py_err)?;
    Ok(CONTEXT.get_or_init(|| ctx).clone())
}

fn to_py_err(e: impl std::fmt::Display) -> PyErr {
    PyRuntimeError::new_err(e.to_string())
}

/// Runs a future on the runtime while releasing the GIL
fn block_on<F>(py: Python<'_>, fut: F) -> F::Output
where
    F: std::future::Future + Send,
    F::Output: Send,
{
    py.detach(|| runtime().block_on(fut))
}

fn qos_from(depth: usize, reliable: bool, latched: bool, priority: u8, express: bool) -> Qos {
    let priority = match priority {
        1 => zenoh::qos::Priority::RealTime,
        2 => zenoh::qos::Priority::InteractiveHigh,
        3 => zenoh::qos::Priority::InteractiveLow,
        4 => zenoh::qos::Priority::DataHigh,
        6 => zenoh::qos::Priority::DataLow,
        7 => zenoh::qos::Priority::Background,
        _ => zenoh::qos::Priority::Data,
    };
    Qos { depth: depth.max(1), reliable, priority, express, latched, block_when_congested: latched }
}

// ------------------------------------------------------------------------------------------ executor

enum Event {
    Ready(u64),
    Call(Py<PyAny>, Py<PyAny>),
    Params(String, Value),
}

enum Handler {
    Subscription { sub: Arc<RawSubscriber>, callback: Py<PyAny>, pending: Arc<AtomicBool>, raw: bool },
    Timer { callback: Py<PyAny>, pending: Arc<AtomicBool> },
    Service { queue: Arc<Mutex<VecDeque<Query>>>, pending: Arc<AtomicBool>, callback: Py<PyAny>, request_type: String },
}

/// How callbacks are executed
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Mode {
    /// All callbacks on the thread calling `spin` (like the rclpy single threaded executor)
    Single,
    /// One thread per subscription/timer/service (callbacks of one entity run sequentially, different
    /// entities concurrently). Futures, feedback and parameter callbacks run on an extra thread.
    Threaded,
    /// Callbacks run on an asyncio event loop, which is woken through `waker`
    Async,
}

struct Executor {
    mode: Mode,
    /// Shared queue: all events (single/async) or only calls and parameter events (threaded)
    tx: Sender<Event>,
    rx: Receiver<Event>,
    /// Threaded mode: queue of each handler's worker thread
    handler_tx: Mutex<HashMap<u64, Sender<Event>>>,
    handlers: Mutex<HashMap<u64, Arc<Handler>>>,
    next_id: AtomicU64,
    param_callbacks: Mutex<HashMap<String, Py<PyAny>>>,
    waker: Mutex<Option<Py<PyAny>>>,
    stop: AtomicBool,
    /// First error raised by a callback on a worker thread (re-raised by `spin`)
    error: Mutex<Option<PyErr>>,
}

impl Executor {
    fn new(mode: Mode) -> Arc<Self> {
        let (tx, rx) = crossbeam_channel::unbounded();
        let exec = Arc::new(Self {
            mode,
            tx,
            rx: rx.clone(),
            handler_tx: Mutex::default(),
            handlers: Mutex::default(),
            next_id: AtomicU64::new(1),
            param_callbacks: Mutex::default(),
            waker: Mutex::default(),
            stop: AtomicBool::new(false),
            error: Mutex::default(),
        });
        if mode == Mode::Threaded {
            exec.spawn_worker(rx, "bb-callbacks".into());
        }
        exec
    }

    /// Python thread executing the events of one queue (threaded mode)
    fn spawn_worker(self: &Arc<Self>, rx: Receiver<Event>, name: String) {
        let exec = self.clone();
        let _ = std::thread::Builder::new().name(name).spawn(move || {
            Python::attach(|py| {
                loop {
                    if exec.stop.load(Ordering::Acquire) {
                        break;
                    }
                    match py.detach(|| rx.recv_timeout(Duration::from_millis(100))) {
                        Ok(event) => {
                            if let Err(err) = exec.dispatch(py, event) {
                                err.print(py);
                                let mut first = exec.error.lock();
                                if first.is_none() {
                                    *first = Some(err);
                                }
                                exec.stop.store(true, Ordering::Release);
                            }
                        }
                        Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
                        Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
                    }
                }
            });
        });
    }

    fn add(self: &Arc<Self>, handler: Handler) -> u64 {
        let id = self.next_id.fetch_add(1, Ordering::Relaxed);
        self.handlers.lock().insert(id, Arc::new(handler));
        if self.mode == Mode::Threaded {
            let (tx, rx) = crossbeam_channel::unbounded();
            self.handler_tx.lock().insert(id, tx);
            self.spawn_worker(rx, format!("bb-cb-{id}"));
        }
        id
    }

    fn remove(&self, id: u64) {
        self.handlers.lock().remove(&id);
        // Dropping the sender ends the worker thread
        self.handler_tx.lock().remove(&id);
    }

    /// Queues an event for a handler (`Some(id)`) or a general call (`None`)
    fn send(&self, id: Option<u64>, event: Event) {
        match (self.mode, id) {
            (Mode::Threaded, Some(id)) => {
                if let Some(tx) = self.handler_tx.lock().get(&id) {
                    let _ = tx.send(event);
                }
            }
            _ => {
                let _ = self.tx.send(event);
            }
        }
        if self.mode == Mode::Async {
            self.wake();
        }
    }

    fn wake(&self) {
        Python::attach(|py| {
            let waker = self.waker.lock().as_ref().map(|w| w.clone_ref(py));
            if let Some(w) = waker
                && let Err(e) = w.call0(py)
            {
                e.print(py);
            }
        });
    }

    fn notify(&self, id: u64, pending: &AtomicBool) {
        // Coalesce: one queued event per handler at most
        if !pending.swap(true, Ordering::AcqRel) {
            self.send(Some(id), Event::Ready(id));
        }
    }

    fn dispatch(&self, py: Python<'_>, event: Event) -> PyResult<()> {
        match event {
            Event::Call(callback, arg) => {
                callback.call1(py, (arg,))?;
            }
            Event::Params(prefix, tree) => {
                let cb = self.param_callbacks.lock().get(&prefix).map(|c| c.clone_ref(py));
                if let Some(cb) = cb {
                    let json = serde_json::to_string(&tree).map_err(to_py_err)?;
                    cb.call1(py, (json,))?;
                }
            }
            Event::Ready(id) => {
                let Some(handler) = self.handlers.lock().get(&id).cloned() else { return Ok(()) };
                match &*handler {
                    Handler::Subscription { sub, callback, pending, raw } => {
                        pending.store(false, Ordering::Release);
                        while let Some(sample) = sub.try_recv() {
                            let Some(type_name) = sample.type_name.as_deref() else { continue };
                            let bytes = sample.bytes();
                            if *raw {
                                let info = PyDict::new(py);
                                info.set_item("topic", &sample.topic)?;
                                info.set_item("type_name", type_name)?;
                                info.set_item("recv_time_ns", sample.recv_time.as_nanos())?;
                                info.set_item("transport_latency_ns", sample.transport_latency_ns())?;
                                info.set_item("age_ns", sample.age_ns())?;
                                callback.call1(py, (PyBytes::new(py, &bytes), info))?;
                            } else {
                                match msgpy::decode_any(py, type_name, &bytes) {
                                    Ok(msg) => {
                                        callback.call1(py, (msg,))?;
                                    }
                                    Err(e) => tracing::warn!("Cannot decode {type_name} on {}: {e}", sample.topic),
                                }
                            }
                        }
                    }
                    Handler::Timer { callback, pending } => {
                        pending.store(false, Ordering::Release);
                        callback.call0(py)?;
                    }
                    Handler::Service { queue, pending, callback, request_type } => {
                        pending.store(false, Ordering::Release);
                        loop {
                            let Some(query) = queue.lock().pop_front() else { break };
                            let payload = query.payload().map(|p| p.to_bytes().into_owned()).unwrap_or_default();
                            let result = msgpy::decode_any(py, request_type, &payload)
                                .and_then(|req| callback.call1(py, (req,)))
                                .and_then(|resp| msgpy::encode_any(resp.bind(py)));
                            match result {
                                Ok((_, bytes, _)) => {
                                    let _ = query.reply(query.key_expr().clone(), bytes).wait();
                                }
                                Err(e) => {
                                    let _ = query.reply_err(e.to_string()).wait();
                                    e.print(py);
                                }
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }
}

// ------------------------------------------------------------------------------------------ node

/// Native node (use `bitbots_core.Node`)
#[gen_stub_pyclass]
#[pyclass(module = "bitbots_core._native", frozen)]
pub struct NativeNode {
    node: Node,
    exec: Arc<Executor>,
    tasks: Mutex<Vec<tokio::task::JoinHandle<()>>>,
    publishers: Mutex<Vec<RawPublisher>>,
    stopped: AtomicBool,
    keepalive: Mutex<Vec<Box<dyn std::any::Any + Send>>>,
}

#[gen_stub_pymethods]
#[pymethods]
impl NativeNode {
    /// Creates a node. `args` are command line arguments (`--name`, `--namespace`, `--params-file`,
    /// `-p name:=value`, `--remap from:=to`, `--use-sim-time`, `--log-level`).
    /// `mode`: `threaded` (thread per subscription/timer/service), `single` (all callbacks in `spin`) or
    /// `async` (callbacks on an asyncio loop, see `set_waker`).
    /// `allow_undeclared_params`: parameters from files and overrides are available without declaration.
    #[new]
    #[pyo3(signature = (name, args = Vec::new(), mode = "threaded", allow_undeclared_params = false))]
    fn new(py: Python<'_>, name: &str, args: Vec<String>, mode: &str, allow_undeclared_params: bool) -> PyResult<Self> {
        let mode = match mode {
            "threaded" => Mode::Threaded,
            "single" => Mode::Single,
            "async" => Mode::Async,
            other => return Err(PyValueError::new_err(format!("Unknown executor mode '{other}'"))),
        };
        use clap::Parser;
        #[derive(clap::Parser)]
        #[command(ignore_errors = true)]
        struct Cli {
            #[command(flatten)]
            node: bitbots_core::NodeArgs,
        }
        let cli = Cli::try_parse_from(std::iter::once("node".to_string()).chain(args))
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let ctx = context(cli.node.use_sim_time)?;
        let mut options = NodeOptions::from_args(name, &cli.node);
        options.language = "python";
        options.allow_undeclared_params |= allow_undeclared_params;
        let _guard = runtime().enter();
        let node = block_on(py, Node::new(&ctx, options)).map_err(to_py_err)?;
        bitbots_core::log::init(&node, cli.node.log_level.as_deref());
        Ok(Self {
            node,
            exec: Executor::new(mode),
            tasks: Mutex::default(),
            publishers: Mutex::default(),
            stopped: AtomicBool::new(false),
            keepalive: Mutex::default(),
        })
    }

    #[getter]
    fn name(&self) -> String {
        self.node.name().to_string()
    }

    #[getter]
    fn namespace(&self) -> String {
        self.node.namespace().to_string()
    }

    #[getter]
    fn fqn(&self) -> String {
        self.node.fqn().to_string()
    }

    fn resolve(&self, name: &str) -> PyResult<String> {
        self.node.resolve(name).map_err(to_py_err)
    }

    /// Current time of the node clock in nanoseconds (simulation time if enabled)
    fn now_ns(&self) -> i64 {
        self.node.clock().now().as_nanos()
    }

    fn is_sim_time(&self) -> bool {
        self.node.clock().is_sim()
    }

    /// Sleeps in clock time (releases the GIL)
    fn sleep(&self, py: Python<'_>, seconds: f64) {
        let clock = self.node.clock().clone();
        block_on(py, async move { clock.sleep(Duration::from_secs_f64(seconds.max(0.0))).await });
    }

    /// Creates a publisher and returns its index
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (topic, type_name, depth = 10, reliable = true, latched = false, priority = 5, express = false))]
    fn create_publisher(
        &self,
        py: Python<'_>,
        topic: &str,
        type_name: &str,
        depth: usize,
        reliable: bool,
        latched: bool,
        priority: u8,
        express: bool,
    ) -> PyResult<NativePublisher> {
        let qos = qos_from(depth, reliable, latched, priority, express);
        let _guard = runtime().enter();
        let publisher = block_on(py, self.node.raw_publisher(topic, type_name, qos)).map_err(to_py_err)?;
        self.publishers.lock().push(publisher.clone());
        Ok(NativePublisher { publisher })
    }

    /// Subscribes to a topic. `callback(msg)` is called by `spin` (`callback(bytes, info)` if `raw`).
    #[pyo3(signature = (topic, type_name, callback, depth = 10, reliable = true, latched = false, raw = false))]
    #[allow(clippy::too_many_arguments)]
    fn create_subscription(
        &self,
        py: Python<'_>,
        topic: &str,
        type_name: Option<&str>,
        callback: Py<PyAny>,
        depth: usize,
        reliable: bool,
        latched: bool,
        raw: bool,
    ) -> PyResult<u64> {
        let qos = qos_from(depth, reliable, latched, 5, false);
        let _guard = runtime().enter();
        let sub = Arc::new(block_on(py, self.node.raw_subscriber(topic, type_name, qos)).map_err(to_py_err)?);
        let pending = Arc::new(AtomicBool::new(false));
        let id = self.exec.add(Handler::Subscription { sub: sub.clone(), callback, pending: pending.clone(), raw });
        let exec = self.exec.clone();
        let task = runtime().spawn(async move {
            loop {
                sub.wait_push().await;
                exec.notify(id, &pending);
                tokio::task::yield_now().await;
            }
        });
        self.tasks.lock().push(task);
        Ok(id)
    }

    /// Calls `callback()` periodically (period in clock time)
    fn create_timer(&self, period: f64, callback: Py<PyAny>) -> PyResult<u64> {
        if period <= 0.0 {
            return Err(PyValueError::new_err("Timer period must be > 0"));
        }
        let pending = Arc::new(AtomicBool::new(false));
        let id = self.exec.add(Handler::Timer { callback, pending: pending.clone() });
        let exec = self.exec.clone();
        let clock = self.node.clock().clone();
        let task = runtime().spawn(async move {
            let mut interval = clock.interval(Duration::from_secs_f64(period));
            interval.tick().await;
            loop {
                interval.tick().await;
                exec.notify(id, &pending);
            }
        });
        self.tasks.lock().push(task);
        Ok(id)
    }

    /// Removes a subscription or timer
    fn destroy(&self, id: u64) {
        self.exec.remove(id);
    }

    /// Serves a service: `callback(request) -> response` is called by `spin`
    fn create_service(&self, py: Python<'_>, name: &str, type_name: &str, callback: Py<PyAny>) -> PyResult<u64> {
        let name = self.node.resolve(name).map_err(to_py_err)?;
        let key = self.node.context().keys().service(&name);
        let queue: Arc<Mutex<VecDeque<Query>>> = Arc::default();
        let pending = Arc::new(AtomicBool::new(false));
        let id = self.exec.add(Handler::Service {
            queue: queue.clone(),
            pending: pending.clone(),
            callback,
            request_type: format!("{type_name}.Request"),
        });
        let exec = self.exec.clone();
        let node = self.node.clone();
        let type_name = type_name.to_string();
        let _guard = runtime().enter();
        let (queryable, token) = block_on(py, async move {
            let (mut rx, queryable) = bitbots_core::service::declare_queue(&node, key, &name).await?;
            let token = node.declare_graph_token("srv", &name, &type_name).await?;
            tokio::spawn(async move {
                while let Some(query) = rx.recv().await {
                    queue.lock().push_back(query);
                    exec.notify(id, &pending);
                }
            });
            Ok::<_, anyhow::Error>((queryable, token))
        })
        .map_err(to_py_err)?;
        self.keepalive.lock().push(Box::new((queryable, token)));
        Ok(id)
    }

    /// Calls a service and waits for the response (releases the GIL)
    #[pyo3(signature = (name, type_name, request, timeout = 10.0))]
    fn call_service(
        &self,
        py: Python<'_>,
        name: &str,
        type_name: &str,
        request: &Bound<'_, PyAny>,
        timeout: f64,
    ) -> PyResult<Py<PyAny>> {
        let (_, payload, _) = msgpy::encode_any(request)?;
        let name = self.node.resolve(name).map_err(to_py_err)?;
        let session = self.node.context().session().clone();
        let key = self.node.context().keys().service(&name);
        let bytes = block_on(py, query_once(session, key, payload, None, timeout)).map_err(|e| match e {
            QueryError::Timeout => PyTimeoutError::new_err(format!("Service {name} did not answer within {timeout} s")),
            QueryError::Failed(msg) => PyRuntimeError::new_err(format!("Service {name} failed: {msg}")),
        })?;
        msgpy::decode_any(py, &format!("{type_name}.Response"), &bytes)
    }

    /// Calls a service asynchronously. `done(response_or_exception)` is called by `spin`.
    #[pyo3(signature = (name, type_name, request, done, timeout = 10.0))]
    fn call_service_async(
        &self,
        name: &str,
        type_name: &str,
        request: &Bound<'_, PyAny>,
        done: Py<PyAny>,
        timeout: f64,
    ) -> PyResult<()> {
        let (_, payload, _) = msgpy::encode_any(request)?;
        let name = self.node.resolve(name).map_err(to_py_err)?;
        let session = self.node.context().session().clone();
        let key = self.node.context().keys().service(&name);
        let exec = self.exec.clone();
        let response_type = format!("{type_name}.Response");
        runtime().spawn(async move {
            let result = query_once(session, key, payload, None, timeout).await;
            Python::attach(|py| {
                let arg = match result {
                    Ok(bytes) => {
                        msgpy::decode_any(py, &response_type, &bytes).unwrap_or_else(|e| e.into_value(py).into_any())
                    }
                    Err(QueryError::Timeout) => {
                        PyTimeoutError::new_err(format!("Service {name} did not answer")).into_value(py).into_any()
                    }
                    Err(QueryError::Failed(m)) => PyRuntimeError::new_err(m).into_value(py).into_any(),
                };
                exec.send(None, Event::Call(done, arg));
            });
        });
        Ok(())
    }

    /// Whether a service, action or topic publisher (`kind`: srv, act, pub, sub) is available
    fn graph_has(&self, py: Python<'_>, kind: &str, name: &str) -> PyResult<bool> {
        let name = self.node.resolve(name).map_err(to_py_err)?;
        let node = self.node.clone();
        let kind = kind.to_string();
        Ok(block_on(py, async move { node.graph_contains(&kind, &name).await }))
    }

    /// All graph entities (nodes, publishers, subscribers, services, actions) as JSON list
    fn graph_entities(&self, py: Python<'_>) -> PyResult<String> {
        let ctx = self.node.context().clone();
        let entities = block_on(py, async move { bitbots_core::graph::snapshot(&ctx).await }).map_err(to_py_err)?;
        serde_json::to_string(&entities).map_err(to_py_err)
    }

    /// Waits (wall time) until an entity is available
    fn wait_for_graph(&self, py: Python<'_>, kind: &str, name: &str, timeout: f64) -> PyResult<bool> {
        let name = self.node.resolve(name).map_err(to_py_err)?;
        let node = self.node.clone();
        let kind = kind.to_string();
        Ok(block_on(
            py,
            async move { node.wait_for_graph_entity(&kind, &name, Duration::from_secs_f64(timeout)).await },
        ))
    }

    /// Sends an action goal. Returns a goal handle. Feedback/result callbacks are called by `spin`.
    #[pyo3(signature = (name, type_name, goal, feedback_callback = None, timeout = 3600.0))]
    fn send_goal(
        &self,
        py: Python<'_>,
        name: &str,
        type_name: &str,
        goal: &Bound<'_, PyAny>,
        feedback_callback: Option<Py<PyAny>>,
        timeout: f64,
    ) -> PyResult<NativeGoalClient> {
        let (_, payload, _) = msgpy::encode_any(goal)?;
        let name = self.node.resolve(name).map_err(to_py_err)?;
        let ctx = self.node.context().clone();
        let id = rand_id();
        let state = Arc::new(GoalState::default());
        let st = state.clone();
        let exec = self.exec.clone();
        let feedback_type = format!("{type_name}.Feedback");
        let result_type = format!("{type_name}.Result");
        let key = ctx.keys().action_goal(&name);
        let accepted = block_on(py, async move {
            let replies = ctx
                .session()
                .get(key)
                .payload(payload)
                .attachment(ZBytes::from(id.to_le_bytes().to_vec()))
                .consolidation(zenoh::query::ConsolidationMode::None)
                .target(zenoh::query::QueryTarget::BestMatching)
                .timeout(Duration::from_secs_f64(timeout))
                .await
                .map_err(|e| e.to_string())?;
            let (accept_tx, accept_rx) = tokio::sync::oneshot::channel::<Result<bool, String>>();
            tokio::spawn(async move {
                let mut accept_tx = Some(accept_tx);
                while let Ok(reply) = replies.recv_async().await {
                    let sample = match reply.result() {
                        Ok(s) => s.clone(),
                        Err(e) => {
                            let msg = String::from_utf8_lossy(&e.payload().to_bytes()).to_string();
                            if let Some(t) = accept_tx.take() {
                                let _ = t.send(Err(msg));
                            } else {
                                st.finish(4, None, Some(msg));
                            }
                            return;
                        }
                    };
                    let status = sample.attachment().and_then(|a| a.to_bytes().first().copied()).unwrap_or(255);
                    let payload = sample.payload().to_bytes().into_owned();
                    match status {
                        0 => {
                            if let Some(t) = accept_tx.take() {
                                let _ = t.send(Ok(true));
                            }
                        }
                        5 => {
                            if let Some(t) = accept_tx.take() {
                                let _ = t.send(Ok(false));
                            }
                            st.finish(5, None, None);
                            return;
                        }
                        1 => {
                            if let Some(cb) = &feedback_callback {
                                Python::attach(|py| {
                                    if let Ok(fb) = msgpy::decode_any(py, &feedback_type, &payload) {
                                        exec.send(None, Event::Call(cb.clone_ref(py), fb));
                                    }
                                });
                            }
                        }
                        s => {
                            st.finish(s, Some(payload), None);
                            return;
                        }
                    }
                }
                if let Some(t) = accept_tx.take() {
                    let _ = t.send(Err("Action server not available".into()));
                } else {
                    st.finish(3, None, Some("Action server disappeared or the goal timed out".into()));
                }
            });
            accept_rx.await.map_err(|_| "Action client closed".to_string())?
        })
        .map_err(PyRuntimeError::new_err)?;
        Ok(NativeGoalClient {
            accepted,
            id,
            state,
            result_type,
            cancel_key: self.node.context().keys().action_cancel(&name),
            session: self.node.context().session().clone(),
        })
    }

    /// Serves an action. `execute(goal_handle)` runs in a new Python thread per goal.
    /// `goal_callback(goal) -> bool` (optional) decides whether a goal is accepted.
    #[pyo3(signature = (name, type_name, execute, goal_callback = None))]
    fn create_action_server(
        &self,
        py: Python<'_>,
        name: &str,
        type_name: &str,
        execute: Py<PyAny>,
        goal_callback: Option<Py<PyAny>>,
    ) -> PyResult<()> {
        let goal_callback = goal_callback.map(Arc::new);
        let name = self.node.resolve(name).map_err(to_py_err)?;
        let node = self.node.clone();
        let keys = node.context().keys().clone();
        let type_name = type_name.to_string();
        let tn = type_name.clone();
        let cancels: Arc<Mutex<HashMap<u64, Arc<AtomicBool>>>> = Arc::default();
        let c2 = cancels.clone();
        let _guard = runtime().enter();
        let keep = block_on(py, async move {
            let (mut rx, goal_q) = bitbots_core::service::declare_queue(&node, keys.action_goal(&name), &name).await?;
            let cancel_q = node
                .context()
                .session()
                .declare_queryable(keys.action_cancel(&name))
                .callback(move |query| {
                    let id = query
                        .payload()
                        .and_then(|p| p.to_bytes().get(..8).map(|b| u64::from_le_bytes(b.try_into().unwrap())));
                    let found =
                        id.and_then(|id| c2.lock().get(&id).map(|f| f.store(true, Ordering::Release))).is_some();
                    let _ = query.reply(query.key_expr().clone(), vec![u8::from(found)]).wait();
                })
                .await
                .map_err(|e| anyhow::anyhow!("{e}"))?;
            let token = node.declare_graph_token("act", &name, &tn).await?;
            tokio::spawn(async move {
                while let Some(query) = rx.recv().await {
                    let Some(id) = query
                        .attachment()
                        .and_then(|a| a.to_bytes().get(..8).map(|b| u64::from_le_bytes(b.try_into().unwrap())))
                    else {
                        let _ = query.reply_err("Invalid goal").wait();
                        continue;
                    };
                    let cancel = Arc::new(AtomicBool::new(false));
                    cancels.lock().insert(id, cancel.clone());
                    let payload = query.payload().map(|p| p.to_bytes().into_owned()).unwrap_or_default();
                    let cancels = cancels.clone();
                    let goal_type = format!("{type_name}.Goal");
                    let execute = Python::attach(|py| execute.clone_ref(py));
                    let goal_callback = goal_callback.clone();
                    let feedback_type = type_name.clone();
                    std::thread::spawn(move || {
                        Python::attach(|py| {
                            let goal = match msgpy::decode_any(py, &goal_type, &payload) {
                                Ok(g) => g,
                                Err(e) => {
                                    let _ = query.reply_err(e.to_string()).wait();
                                    return;
                                }
                            };
                            if let Some(gcb) = &goal_callback {
                                match gcb.call1(py, (goal.clone_ref(py),)).and_then(|r| r.is_truthy(py)) {
                                    Ok(true) => {}
                                    Ok(false) => {
                                        let _ = reply_status(&query, 5, Vec::new());
                                        return;
                                    }
                                    Err(e) => {
                                        e.print(py);
                                        let _ = reply_status(&query, 5, Vec::new());
                                        return;
                                    }
                                }
                            }
                            let _ = reply_status(&query, 0, Vec::new());
                            let handle = Py::new(
                                py,
                                NativeGoalHandle {
                                    query: Mutex::new(Some(query)),
                                    goal,
                                    cancel,
                                    id,
                                    type_name: feedback_type,
                                },
                            )
                            .unwrap();
                            if let Err(e) = execute.call1(py, (handle.clone_ref(py),)) {
                                e.print(py);
                            }
                            handle.get().finish(3, None);
                        });
                        cancels.lock().remove(&id);
                    });
                }
            });
            Ok::<_, anyhow::Error>((goal_q, cancel_q, token))
        })
        .map_err(to_py_err)?;
        self.keepalive.lock().push(Box::new(keep));
        Ok(())
    }

    /// Runs at most one queued callback (single and async mode). Returns whether one ran.
    #[pyo3(signature = (timeout = None))]
    fn spin_once(&self, py: Python<'_>, timeout: Option<f64>) -> PyResult<bool> {
        if self.exec.mode == Mode::Threaded {
            return Err(PyRuntimeError::new_err(
                "spin_once is not available in threaded mode, callbacks run on their own threads",
            ));
        }
        let rx = self.exec.rx.clone();
        let wait = Duration::from_secs_f64(timeout.unwrap_or(0.1).max(0.0));
        let event = py.detach(|| rx.recv_timeout(wait).ok());
        match event {
            Some(e) => {
                self.exec.dispatch(py, e)?;
                Ok(true)
            }
            None => {
                py.check_signals()?;
                Ok(false)
            }
        }
    }

    /// Runs all queued callbacks without waiting (async mode: called by the event loop after a wake up)
    fn drain(&self, py: Python<'_>) -> PyResult<usize> {
        let mut n = 0;
        while let Ok(e) = self.exec.rx.try_recv() {
            self.exec.dispatch(py, e)?;
            n += 1;
        }
        Ok(n)
    }

    /// Async mode: `waker()` is called (from any thread) whenever events are queued
    fn set_waker(&self, waker: Py<PyAny>) {
        *self.exec.waker.lock() = Some(waker);
    }

    /// Runs callbacks until Ctrl+C or `shutdown()`. In threaded mode this only waits, callbacks run on
    /// their own threads; the first exception raised by a callback is re-raised here.
    fn spin(&self, py: Python<'_>) -> PyResult<()> {
        match self.exec.mode {
            Mode::Async => {
                Err(PyRuntimeError::new_err("Async nodes are driven by the asyncio loop, use `await node.run()`"))
            }
            Mode::Threaded => loop {
                // Waiting only, the callbacks run on their own threads (wall time is fine here)
                #[allow(clippy::disallowed_methods)]
                py.detach(|| std::thread::sleep(Duration::from_millis(50)));
                py.check_signals()?;
                if let Some(err) = self.exec.error.lock().take() {
                    return Err(err);
                }
                if self.is_shutdown() {
                    return Ok(());
                }
            },
            Mode::Single => {
                let rx = self.exec.rx.clone();
                loop {
                    match py.detach(|| rx.recv_timeout(Duration::from_millis(100))) {
                        // Like rclpy: errors in callbacks end the spin
                        Ok(e) => self.exec.dispatch(py, e)?,
                        Err(crossbeam_channel::RecvTimeoutError::Timeout) => {
                            py.check_signals()?;
                            if self.is_shutdown() {
                                return Ok(());
                            }
                        }
                        Err(_) => return Ok(()),
                    }
                }
            }
        }
    }

    /// Schedules `callback(arg)` to be called by the executor (thread safe)
    fn call_soon(&self, callback: Py<PyAny>, arg: Py<PyAny>) {
        self.exec.send(None, Event::Call(callback, arg));
    }

    fn shutdown(&self) {
        self.stopped.store(true, Ordering::Release);
        self.exec.stop.store(true, Ordering::Release);
        self.node.shutdown();
        for t in self.tasks.lock().drain(..) {
            t.abort();
        }
    }

    fn is_shutdown(&self) -> bool {
        self.stopped.load(Ordering::Acquire)
    }

    #[getter]
    fn mode(&self) -> &'static str {
        match self.exec.mode {
            Mode::Single => "single",
            Mode::Threaded => "threaded",
            Mode::Async => "async",
        }
    }

    // -------------------------------------------------------------- parameters

    /// Declares parameters below `prefix`. `descriptors_json` is a list of descriptors, `defaults_json` the
    /// default tree. Returns the effective tree (JSON). `on_change(tree_json)` is called by `spin`.
    fn declare_params(
        &self,
        prefix: &str,
        descriptors_json: &str,
        defaults_json: &str,
        on_change: Py<PyAny>,
    ) -> PyResult<String> {
        let descriptors: Vec<ParamDescriptor> =
            serde_json::from_str(descriptors_json).map_err(|e| PyValueError::new_err(e.to_string()))?;
        let defaults: Value = serde_json::from_str(defaults_json).map_err(|e| PyValueError::new_err(e.to_string()))?;
        self.exec.param_callbacks.lock().insert(prefix.to_string(), on_change);
        let exec = self.exec.clone();
        let p = prefix.to_string();
        let initialized = Arc::new(AtomicBool::new(false));
        let init = initialized.clone();
        let tree = self
            .node
            .param_store()
            .declare(
                prefix,
                descriptors,
                defaults,
                Box::new(move |v| {
                    if init.load(Ordering::Acquire) {
                        exec.send(None, Event::Params(p.clone(), v.clone()));
                    }
                    Ok(())
                }),
            )
            .map_err(|e| PyValueError::new_err(format!("{e:#}")))?;
        initialized.store(true, Ordering::Release);
        for unknown in self.node.param_store().unknown_startup_values() {
            tracing::warn!("Parameter '{unknown}' of {} is set but not declared (yet)", self.node.fqn());
        }
        self.node.param_store().mark_initialized();
        serde_json::to_string(&tree).map_err(to_py_err)
    }

    /// Sets parameters of this node. Returns a dict path -> error message (None on success).
    fn set_params(&self, values_json: &str) -> PyResult<String> {
        let values: BTreeMap<String, Value> =
            serde_json::from_str(values_json).map_err(|e| PyValueError::new_err(e.to_string()))?;
        serde_json::to_string(&self.node.param_store().set(values)).map_err(to_py_err)
    }

    /// Value of a parameter (JSON) of this node
    fn get_param(&self, path: &str) -> Option<String> {
        self.node.param_store().get(path).map(|v| v.to_string())
    }

    /// Parameter request to another node or the blackboard (`op`: list, get, set). Returns JSON.
    #[pyo3(signature = (target, op, request_json, timeout = 5.0))]
    fn remote_params(
        &self,
        py: Python<'_>,
        target: &str,
        op: &str,
        request_json: &str,
        timeout: f64,
    ) -> PyResult<String> {
        let session = self.node.context().session().clone();
        let key = self.node.context().keys().params(target, op);
        let payload = request_json.as_bytes().to_vec();
        let target = target.to_string();
        let bytes = block_on(py, query_once(session, key, payload, None, timeout)).map_err(|e| match e {
            QueryError::Timeout => PyTimeoutError::new_err(format!("{target} is not available")),
            QueryError::Failed(m) => PyRuntimeError::new_err(m),
        })?;
        String::from_utf8(bytes).map_err(to_py_err)
    }

    /// Subscribes to parameter change events of another node. `callback(values_json)` is called by `spin`.
    fn subscribe_param_events(&self, py: Python<'_>, target: &str, callback: Py<PyAny>) -> PyResult<()> {
        let exec = self.exec.clone();
        let key = self.node.context().keys().param_events(target);
        let session = self.node.context().session().clone();
        let sub = block_on(py, async move {
            session
                .declare_subscriber(key)
                .callback(move |sample| {
                    let text = String::from_utf8_lossy(&sample.payload().to_bytes()).to_string();
                    Python::attach(|py| {
                        exec.send(
                            None,
                            Event::Call(callback.clone_ref(py), text.into_pyobject(py).unwrap().into_any().unbind()),
                        );
                    });
                })
                .await
                .map_err(|e| e.to_string())
        })
        .map_err(PyRuntimeError::new_err)?;
        self.keepalive.lock().push(Box::new(sub));
        Ok(())
    }

    // -------------------------------------------------------------- tf

    fn tf_buffer(&self, py: Python<'_>) -> PyResult<NativeTf> {
        let node = self.node.clone();
        let _guard = runtime().enter();
        let buffer = block_on(py, async move { node.tf().await }).map_err(to_py_err)?;
        Ok(NativeTf { buffer, clock: self.node.clock().clone() })
    }

    #[pyo3(signature = (is_static = false))]
    fn tf_broadcaster(&self, py: Python<'_>, is_static: bool) -> PyResult<NativeTfBroadcaster> {
        let node = self.node.clone();
        let _guard = runtime().enter();
        if is_static {
            let b = block_on(py, async move { node.static_tf_broadcaster().await }).map_err(to_py_err)?;
            Ok(NativeTfBroadcaster { dynamic: None, statics: Some(b) })
        } else {
            let b = block_on(py, async move { node.tf_broadcaster().await }).map_err(to_py_err)?;
            Ok(NativeTfBroadcaster { dynamic: Some(b), statics: None })
        }
    }

    // -------------------------------------------------------------- logging

    /// Logs a message (stderr and /log). `level`: 10 debug, 20 info, 30 warn, 40 error.
    #[pyo3(signature = (level, message, file = String::new(), line = 0))]
    fn log(&self, level: i32, message: &str, file: String, line: u32) {
        let level = match level {
            l if l >= 40 => tracing::Level::ERROR,
            l if l >= 30 => tracing::Level::WARN,
            l if l >= 20 => tracing::Level::INFO,
            l if l >= 10 => tracing::Level::DEBUG,
            _ => tracing::Level::TRACE,
        };
        bitbots_core::log::emit(level, self.node.fqn(), message, &file, line);
    }
}

#[derive(Debug)]
enum QueryError {
    Timeout,
    Failed(String),
}

async fn query_once(
    session: zenoh::Session,
    key: String,
    payload: Vec<u8>,
    attachment: Option<Vec<u8>>,
    timeout: f64,
) -> Result<Vec<u8>, QueryError> {
    let mut get = session
        .get(key)
        .payload(payload)
        .timeout(Duration::from_secs_f64(timeout))
        .target(zenoh::query::QueryTarget::BestMatching);
    if let Some(a) = attachment {
        get = get.attachment(ZBytes::from(a));
    }
    let replies = get.await.map_err(|e| QueryError::Failed(e.to_string()))?;
    let reply = replies.recv_async().await.map_err(|_| QueryError::Timeout)?;
    match reply.result() {
        Ok(sample) => Ok(sample.payload().to_bytes().into_owned()),
        Err(e) => Err(QueryError::Failed(String::from_utf8_lossy(&e.payload().to_bytes()).to_string())),
    }
}

fn rand_id() -> u64 {
    static COUNTER: AtomicU64 = AtomicU64::new(1);
    bitbots_core::meta::publisher_id("python", "goal", COUNTER.fetch_add(1, Ordering::Relaxed))
}

fn reply_status(query: &Query, status: u8, payload: Vec<u8>) -> Result<(), String> {
    query
        .reply(query.key_expr().clone(), payload)
        .attachment(ZBytes::from(vec![status]))
        .wait()
        .map_err(|e| e.to_string())
}

// ------------------------------------------------------------------------------------------ publisher

/// Native publisher
#[gen_stub_pyclass]
#[pyclass(module = "bitbots_core._native", frozen)]
pub struct NativePublisher {
    publisher: RawPublisher,
}

#[gen_stub_pymethods]
#[pymethods]
impl NativePublisher {
    /// Publishes a message (encoded in Rust, without copying the message)
    fn publish(&self, msg: &Bound<'_, PyAny>) -> PyResult<()> {
        let (type_name, bytes, stamp) = msgpy::encode_any(msg)?;
        if type_name != self.publisher.type_name() {
            return Err(PyValueError::new_err(format!(
                "Publisher on {} expects {}, got {type_name}",
                self.publisher.topic(),
                self.publisher.type_name()
            )));
        }
        self.publisher.publish_bytes(bytes, stamp).map_err(to_py_err)
    }

    /// Publishes an already encoded message
    #[pyo3(signature = (data, stamp_ns = None))]
    fn publish_bytes(&self, data: &Bound<'_, PyBytes>, stamp_ns: Option<i64>) -> PyResult<()> {
        self.publisher.publish_bytes(data.as_bytes().to_vec(), stamp_ns).map_err(to_py_err)
    }

    /// Whether any subscriber currently matches this publisher
    fn has_subscribers(&self) -> bool {
        self.publisher.has_subscribers()
    }

    #[getter]
    fn topic(&self) -> String {
        self.publisher.topic().to_string()
    }

    #[getter]
    fn type_name(&self) -> String {
        self.publisher.type_name().to_string()
    }
}

// ------------------------------------------------------------------------------------------ actions

/// Final status, result payload and error of a goal
type GoalOutcome = (u8, Option<Vec<u8>>, Option<String>);

#[derive(Default)]
struct GoalState {
    done: Mutex<Option<GoalOutcome>>,
    cv: parking_lot::Condvar,
}

impl GoalState {
    fn finish(&self, status: u8, payload: Option<Vec<u8>>, error: Option<String>) {
        let mut done = self.done.lock();
        if done.is_none() {
            *done = Some((status, payload, error));
        }
        self.cv.notify_all();
    }
}

/// Client side handle of a goal
#[gen_stub_pyclass]
#[pyclass(module = "bitbots_core._native", frozen)]
pub struct NativeGoalClient {
    #[pyo3(get)]
    accepted: bool,
    #[pyo3(get)]
    id: u64,
    state: Arc<GoalState>,
    result_type: String,
    cancel_key: String,
    session: zenoh::Session,
}

#[gen_stub_pymethods]
#[pymethods]
impl NativeGoalClient {
    /// Whether the goal finished
    fn done(&self) -> bool {
        self.state.done.lock().is_some()
    }

    /// Waits for the result. Returns (status, result) with status 2 succeeded, 3 aborted, 4 canceled, 5 rejected.
    #[pyo3(signature = (timeout = None))]
    fn result(&self, py: Python<'_>, timeout: Option<f64>) -> PyResult<(u8, Option<Py<PyAny>>)> {
        let state = self.state.clone();
        let finished = py.detach(|| {
            let mut done = state.done.lock();
            let deadline = timeout.map(Duration::from_secs_f64);
            while done.is_none() {
                match deadline {
                    Some(d) => {
                        if state.cv.wait_for(&mut done, d).timed_out() {
                            break;
                        }
                    }
                    None => {
                        state.cv.wait_for(&mut done, Duration::from_millis(100));
                    }
                }
            }
            done.clone()
        });
        let Some((status, payload, error)) = finished else {
            return Err(PyTimeoutError::new_err("Goal did not finish in time"));
        };
        if let Some(e) = error {
            return Err(PyRuntimeError::new_err(e));
        }
        let result = payload.map(|p| msgpy::decode_any(py, &self.result_type, &p)).transpose()?;
        Ok((status, result))
    }

    /// Requests cancellation of the goal
    fn cancel(&self, py: Python<'_>) -> PyResult<bool> {
        let session = self.session.clone();
        let key = self.cancel_key.clone();
        let id = self.id;
        let r = block_on(py, query_once(session, key, id.to_le_bytes().to_vec(), None, 5.0));
        Ok(r.map(|b| b.first() == Some(&1)).unwrap_or(false))
    }
}

/// Server side handle of a goal
#[gen_stub_pyclass]
#[pyclass(module = "bitbots_core._native", frozen)]
pub struct NativeGoalHandle {
    query: Mutex<Option<Query>>,
    #[pyo3(get)]
    goal: Py<PyAny>,
    cancel: Arc<AtomicBool>,
    #[pyo3(get)]
    id: u64,
    type_name: String,
}

impl NativeGoalHandle {
    fn finish(&self, status: u8, result: Option<Vec<u8>>) {
        if let Some(q) = self.query.lock().take() {
            let payload = result.unwrap_or_default();
            if status == 3 && payload.is_empty() {
                tracing::warn!("Goal {} of {} finished without result, aborting it", self.id, self.type_name);
            }
            let _ = reply_status(&q, status, payload);
        }
    }

    fn finish_with(&self, status: u8, result: Option<&Bound<'_, PyAny>>) -> PyResult<()> {
        let bytes = result.map(msgpy::encode_any).transpose()?.map(|(_, b, _)| b);
        self.finish(status, Some(bytes.unwrap_or_default()));
        Ok(())
    }
}

#[gen_stub_pymethods]
#[pymethods]
impl NativeGoalHandle {
    fn publish_feedback(&self, feedback: &Bound<'_, PyAny>) -> PyResult<()> {
        let (_, bytes, _) = msgpy::encode_any(feedback)?;
        if let Some(q) = self.query.lock().as_ref() {
            reply_status(q, 1, bytes).map_err(PyRuntimeError::new_err)?;
        }
        Ok(())
    }

    #[pyo3(signature = (result = None))]
    fn succeed(&self, result: Option<&Bound<'_, PyAny>>) -> PyResult<()> {
        self.finish_with(2, result)
    }

    #[pyo3(signature = (result = None))]
    fn abort(&self, result: Option<&Bound<'_, PyAny>>) -> PyResult<()> {
        self.finish_with(3, result)
    }

    #[pyo3(signature = (result = None))]
    fn canceled(&self, result: Option<&Bound<'_, PyAny>>) -> PyResult<()> {
        self.finish_with(4, result)
    }

    #[getter]
    fn is_cancel_requested(&self) -> bool {
        self.cancel.load(Ordering::Acquire)
    }

    #[getter]
    fn is_active(&self) -> bool {
        self.query.lock().is_some()
    }
}

// ------------------------------------------------------------------------------------------ tf

/// Native transform buffer
#[gen_stub_pyclass]
#[pyclass(module = "bitbots_core._native", frozen)]
pub struct NativeTf {
    buffer: TfBuffer,
    clock: bitbots_core::Clock,
}

fn iso_to_transform_stamped(
    py: Python<'_>,
    iso: &bitbots_core::geometry::Iso3,
    target: &str,
    source: &str,
    stamp: Time,
) -> PyResult<Py<PyAny>> {
    let msg = geometry_msgs::TransformStamped {
        header: Some(stamp.header(target)),
        child_frame_id: source.to_string(),
        transform: Some(bitbots_core::geometry::iso_to_transform(iso)),
    };
    msgpy::wrap_msg(py, msgpy::MsgRef::owned(msg))
}

#[gen_stub_pymethods]
#[pymethods]
impl NativeTf {
    /// Looks up the transform mapping `source` coordinates into `target` at `time_ns` (0 = latest).
    /// Waits up to `timeout` seconds (clock time). Returns a `geometry_msgs.TransformStamped`.
    #[pyo3(signature = (target, source, time_ns = 0, timeout = 0.0))]
    fn lookup_transform(
        &self,
        py: Python<'_>,
        target: &str,
        source: &str,
        time_ns: i64,
        timeout: f64,
    ) -> PyResult<Py<PyAny>> {
        let time = Time::from_nanos(time_ns);
        let buffer = self.buffer.clone();
        let (t, s) = (target.to_string(), source.to_string());
        let result = if timeout > 0.0 {
            block_on(py, async move {
                buffer.wait_for(&t, &s, time, Duration::from_secs_f64(timeout)).await.map_err(|e| e.to_string())
            })
        } else {
            buffer.lookup(target, source, time).map_err(|e| e.to_string())
        };
        let iso = result.map_err(PyLookupError::new_err)?;
        let stamp = if time.is_zero() {
            self.buffer.lookup_latest(target, source).map(|(_, t)| t).unwrap_or(time)
        } else {
            time
        };
        iso_to_transform_stamped(py, &iso, target, source, stamp)
    }

    #[pyo3(signature = (target, source, time_ns = 0))]
    fn can_transform(&self, target: &str, source: &str, time_ns: i64) -> bool {
        self.buffer.can_transform(target, source, Time::from_nanos(time_ns))
    }

    /// Transforms a stamped message (PoseStamped, PointStamped, PoseWithCovarianceStamped) into `target`
    #[pyo3(signature = (msg, target, timeout = 0.0))]
    fn transform(&self, py: Python<'_>, msg: &Bound<'_, PyAny>, target: &str, timeout: f64) -> PyResult<Py<PyAny>> {
        let type_name = msgpy::type_name_of(msg)?;
        // Wait until the needed transform exists
        if timeout > 0.0 {
            let header_type = match type_name.as_str() {
                "geometry_msgs.PoseStamped" => msgpy::extract_msg::<geometry_msgs::PoseStamped>(msg)?.header,
                "geometry_msgs.PointStamped" => msgpy::extract_msg::<geometry_msgs::PointStamped>(msg)?.header,
                "geometry_msgs.PoseWithCovarianceStamped" => {
                    msgpy::extract_msg::<geometry_msgs::PoseWithCovarianceStamped>(msg)?.header
                }
                _ => None,
            };
            if let Some(h) = header_type {
                let time = h.stamp.as_ref().map_or(Time::ZERO, Time::from_msg);
                let buffer = self.buffer.clone();
                let (t, s) = (target.to_string(), h.frame_id.clone());
                let _ =
                    block_on(py, async move { buffer.wait_for(&t, &s, time, Duration::from_secs_f64(timeout)).await });
            }
        }
        let err = |e: bitbots_core::tf::TfError| PyLookupError::new_err(e.to_string());
        match type_name.as_str() {
            "geometry_msgs.PoseStamped" => {
                let m = self.buffer.transform_pose(&msgpy::extract_msg(msg)?, target).map_err(err)?;
                msgpy::wrap_msg(py, msgpy::MsgRef::owned(m))
            }
            "geometry_msgs.PointStamped" => {
                let m = self.buffer.transform_point(&msgpy::extract_msg(msg)?, target).map_err(err)?;
                msgpy::wrap_msg(py, msgpy::MsgRef::owned(m))
            }
            "geometry_msgs.PoseWithCovarianceStamped" => {
                let m = self.buffer.transform_pose_with_covariance(&msgpy::extract_msg(msg)?, target).map_err(err)?;
                msgpy::wrap_msg(py, msgpy::MsgRef::owned(m))
            }
            other => Err(PyValueError::new_err(format!("Cannot transform messages of type {other}"))),
        }
    }

    /// Current clock time in ns (convenience for tf users)
    fn now_ns(&self) -> i64 {
        self.clock.now().as_nanos()
    }
}

pyo3::create_exception!(_native, PyLookupError, pyo3::exceptions::PyException, "Transform not available");

/// Native transform broadcaster
#[gen_stub_pyclass]
#[pyclass(module = "bitbots_core._native", frozen)]
pub struct NativeTfBroadcaster {
    dynamic: Option<TfBroadcaster>,
    statics: Option<StaticTfBroadcaster>,
}

#[gen_stub_pymethods]
#[pymethods]
impl NativeTfBroadcaster {
    /// Sends one or more `geometry_msgs.TransformStamped`
    fn send_transform(&self, transforms: &Bound<'_, PyAny>) -> PyResult<()> {
        let items: Vec<Bound<'_, PyAny>> =
            if let Ok(list) = transforms.cast::<PyList>() { list.iter().collect() } else { vec![transforms.clone()] };
        let mut out = Vec::new();
        for item in items {
            let t: geometry_msgs::TransformStamped = msgpy::extract_msg(&item)?;
            let header = t.header.unwrap_or_default();
            let iso = bitbots_core::geometry::transform_to_iso(&t.transform.unwrap_or_default());
            let stamp = header.stamp.as_ref().map_or(Time::ZERO, Time::from_msg);
            out.push(bitbots_core::geometry::frame_transform(&header.frame_id, &t.child_frame_id, &iso, stamp));
        }
        match (&self.dynamic, &self.statics) {
            (Some(b), _) => b.send_many(out).map_err(to_py_err),
            (_, Some(b)) => b.send_many(out).map_err(to_py_err),
            _ => Ok(()),
        }
    }
}

// ------------------------------------------------------------------------------------------ module

/// Publishes the simulation time (for simulators)
#[gen_stub_pyfunction]
#[pyfunction]
fn publish_clock(time_ns: i64) -> PyResult<()> {
    context(None)?.publish_clock(Time::from_nanos(time_ns)).map_err(to_py_err)
}

/// Protobuf type names of all known messages
#[gen_stub_pyfunction]
#[pyfunction]
fn message_types() -> Vec<String> {
    bitbots_msgs::descriptor_pool().all_messages().map(|m| m.full_name().to_string()).collect()
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<NativeNode>()?;
    m.add_class::<NativePublisher>()?;
    m.add_class::<NativeGoalClient>()?;
    m.add_class::<NativeGoalHandle>()?;
    m.add_class::<NativeTf>()?;
    m.add_class::<NativeTfBroadcaster>()?;
    m.add("LookupError", m.py().get_type::<PyLookupError>())?;
    m.add_function(wrap_pyfunction!(publish_clock, m)?)?;
    m.add_function(wrap_pyfunction!(message_types, m)?)?;
    Ok(())
}
