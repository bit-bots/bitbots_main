//! Runtime and scheduling helpers.
//!
//! Latency considerations:
//! - Each node process has a small tokio runtime (by default two worker threads). Node logic should run in
//!   one task (a `select!` loop over subscriptions, timers and services), which avoids locks and keeps
//!   the processing order deterministic.
//! - CPU heavy work (e.g. scoring particles) must not block the runtime. Use [`compute`], which runs the
//!   closure on the rayon thread pool (where it can use parallel iterators) and awaits the result.
//! - Control-loop nodes (motion, hardware) can request real-time scheduling (`--rt-priority`) and be
//!   pinned to dedicated cores (`--cpus`), so they are not disturbed by perception or behavior.
//! - Control topics should use [`crate::Qos::control`] (real-time transport priority, express sending).

use std::future::Future;

use anyhow::{Context as _, Result};

/// Default size of the compute (rayon) pool, override with `BB_RAYON_THREADS`
pub const DEFAULT_COMPUTE_THREADS: usize = 4;

/// Builds the tokio runtime of a node process
pub fn build_runtime(
    name: &str,
    worker_threads: Option<usize>,
    rt_priority: Option<i32>,
    cpus: &[usize],
) -> Result<tokio::runtime::Runtime> {
    let cpus = cpus.to_vec();
    let short: String = name.chars().take(12).collect();
    configure_rayon(&cpus);
    let mut builder = tokio::runtime::Builder::new_multi_thread();
    builder.worker_threads(worker_threads.unwrap_or(2).max(1)).thread_name(short).enable_all();
    builder.on_thread_start(move || {
        if !cpus.is_empty()
            && let Err(e) = set_affinity(&cpus)
        {
            eprintln!("Failed to set CPU affinity: {e}");
        }
        if let Some(priority) = rt_priority
            && let Err(e) = set_realtime_priority(priority)
        {
            eprintln!("Failed to set real-time priority {priority}: {e} (missing CAP_SYS_NICE / rtprio limit?)");
        }
    });
    builder.build().context("Failed to build the tokio runtime")
}

fn configure_rayon(cpus: &[usize]) {
    // A few threads are enough for the per-cycle work of our nodes. More threads mostly burn CPU in rayon's
    // spin waits between the short parallel sections, which takes time from other nodes on the robot.
    let default_threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(DEFAULT_COMPUTE_THREADS);
    let threads = std::env::var("BB_RAYON_THREADS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(if cpus.is_empty() { default_threads } else { cpus.len() });

    let cpus = cpus.to_vec();
    let _ = rayon::ThreadPoolBuilder::new()
        .num_threads(threads)
        .thread_name(|i| format!("compute-{i}"))
        .start_handler(move |_| {
            if !cpus.is_empty() {
                let _ = set_affinity(&cpus);
            }
        })
        .build_global();
}

/// Runs CPU heavy work on the rayon pool without blocking the async runtime
pub async fn compute<F, R>(f: F) -> R
where
    F: FnOnce() -> R + Send + 'static,
    R: Send + 'static,
{
    let (tx, rx) = tokio::sync::oneshot::channel();
    rayon::spawn(move || {
        let _ = tx.send(f());
    });
    rx.await.expect("compute task panicked")
}

/// Pins the calling thread to the given CPU cores
pub fn set_affinity(cpus: &[usize]) -> std::io::Result<()> {
    #[cfg(target_os = "linux")]
    unsafe {
        let mut set: libc::cpu_set_t = std::mem::zeroed();
        for &cpu in cpus {
            libc::CPU_SET(cpu, &mut set);
        }
        if libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &raw const set) != 0 {
            return Err(std::io::Error::last_os_error());
        }
    }
    Ok(())
}

/// Sets SCHED_FIFO with the given priority for the calling thread
pub fn set_realtime_priority(priority: i32) -> std::io::Result<()> {
    #[cfg(target_os = "linux")]
    unsafe {
        let param = libc::sched_param { sched_priority: priority.clamp(1, 99) };
        if libc::sched_setscheduler(0, libc::SCHED_FIFO, &raw const param) != 0 {
            return Err(std::io::Error::last_os_error());
        }
    }
    Ok(())
}

/// Completes on SIGINT or SIGTERM
pub async fn shutdown_signal() {
    let ctrl_c = tokio::signal::ctrl_c();
    #[cfg(unix)]
    {
        let mut term = match tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate()) {
            Ok(s) => s,
            Err(_) => {
                let _ = ctrl_c.await;
                return;
            }
        };
        tokio::select! {
            _ = ctrl_c => {}
            _ = term.recv() => {}
        }
    }
    #[cfg(not(unix))]
    let _ = ctrl_c.await;
}

/// Runs `fut` until completion or a shutdown signal
pub async fn until_shutdown<F: Future>(fut: F) -> Option<F::Output> {
    tokio::select! {
        out = fut => Some(out),
        () = shutdown_signal() => None,
    }
}
