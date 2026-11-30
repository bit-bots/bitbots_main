"""Supervised multiprocessing worker pool with per-worker RSS memory watchdog and automatic recycling."""

from __future__ import annotations

import multiprocessing as mp
import os
import queue
import sys
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import Any, TypeVar

T_Item = TypeVar("T_Item")
T_Result = TypeVar("T_Result")

DEFAULT_MAX_WORKER_RSS_MB = 2048.0


def get_process_rss_mb(pid: int | None = None) -> float:
    """Return current resident set size (VmRSS) in MiB for `pid` (or the current process), or 0.0 if unavailable."""
    status_path = Path(f"/proc/{'self' if pid is None else int(pid)}/status")
    try:
        for line in status_path.read_text(encoding="utf-8").splitlines():
            if line.startswith("VmRSS:"):
                parts = line.split()
                if len(parts) >= 2:
                    return int(parts[1]) / 1024.0
    except (OSError, ValueError):
        return 0.0
    return 0.0


def _worker_main(
    slot_id: int,
    task_queue: Any,
    result_queue: Any,
    initializer: Callable[..., None] | None,
    initargs: tuple[Any, ...],
    worker_fn: Callable[[Any], Any],
    max_worker_rss_mb: float | None,
) -> None:
    """Entry point executed inside each spawned worker process."""
    try:
        if initializer is not None:
            initializer(*initargs)
    except BaseException as exc:
        result_queue.put((slot_id, "init_error", f"{type(exc).__name__}: {exc}", 0.0, False))
        return

    while True:
        item = task_queue.get()
        if item is None:
            return
        try:
            res = worker_fn(item)
        except BaseException as exc:
            result_queue.put((slot_id, "task_error", f"{type(exc).__name__}: {exc}", get_process_rss_mb(), False))
            return

        rss_mb = get_process_rss_mb()
        needs_recycle = max_worker_rss_mb is not None and rss_mb >= max_worker_rss_mb
        result_queue.put((slot_id, "ok", res, rss_mb, needs_recycle))
        if needs_recycle:
            return


def run_tasks_with_memory_watchdog(
    items: Sequence[T_Item],
    worker_fn: Callable[[T_Item], T_Result],
    *,
    initializer: Callable[..., None] | None = None,
    initargs: tuple[Any, ...] = (),
    max_workers: int = 1,
    max_worker_rss_mb: float | None = DEFAULT_MAX_WORKER_RSS_MB,
    on_result: Callable[[T_Result], None] | None = None,
    on_worker_recycle: Callable[[int, float, float], None] | None = None,
) -> list[T_Result]:
    """Execute `worker_fn` over `items` in spawned worker processes, recycling any worker exceeding `max_worker_rss_mb`.

    Each worker holds at most one task in flight, keeping parent memory bounded even for sweeps with
    tens of thousands of scenarios. If a worker's RSS reaches `max_worker_rss_mb` after finishing a
    task, it exits cleanly to release all OS memory and a fresh worker process is spawned in its slot.
    """
    if max_workers < 1:
        raise ValueError(f"max_workers must be >= 1, got {max_workers}.")
    if max_worker_rss_mb is not None and max_worker_rss_mb <= 0.0:
        raise ValueError(f"max_worker_rss_mb must be > 0 or None, got {max_worker_rss_mb}.")
    if not items:
        return []

    n_workers = min(max_workers, len(items))
    ctx = mp.get_context("spawn")
    result_queue: Any = ctx.Queue()

    task_queues: list[Any] = [ctx.Queue(maxsize=2) for _ in range(n_workers)]
    procs: list[Any] = []
    busy_slots: set[int] = set()
    results: list[T_Result] = []
    next_idx = 0

    def _spawn_slot(slot_id: int) -> Any:
        proc = ctx.Process(
            target=_worker_main,
            args=(slot_id, task_queues[slot_id], result_queue, initializer, initargs, worker_fn, max_worker_rss_mb),
            daemon=True,
        )
        proc.start()
        return proc

    try:
        for slot_id in range(n_workers):
            procs.append(_spawn_slot(slot_id))
            task_queues[slot_id].put(items[next_idx])
            busy_slots.add(slot_id)
            next_idx += 1

        while busy_slots:
            try:
                slot_id, status, payload, rss_mb, needs_recycle = result_queue.get(timeout=0.5)
            except queue.Empty:
                # Detect unexpected worker termination (e.g. OOM killer / segfault) instead of hanging forever.
                for sid in list(busy_slots):
                    proc = procs[sid]
                    if not proc.is_alive():
                        raise RuntimeError(
                            f"Worker process (slot {sid}, pid={proc.pid}) exited unexpectedly with code "
                            f"{proc.exitcode} while running a task."
                        ) from None
                continue

            busy_slots.discard(slot_id)

            if status != "ok":
                raise RuntimeError(f"Worker process (slot {slot_id}) failed ({status}): {payload}")

            results.append(payload)
            if on_result is not None:
                on_result(payload)

            if needs_recycle:
                old_proc = procs[slot_id]
                old_pid = int(old_proc.pid or 0)
                old_proc.join(timeout=5.0)
                if old_proc.is_alive():
                    old_proc.terminate()
                    old_proc.join(timeout=2.0)
                if max_worker_rss_mb is not None:
                    if on_worker_recycle is not None:
                        on_worker_recycle(old_pid, float(rss_mb), float(max_worker_rss_mb))
                    else:
                        print(
                            f"[watchdog] Restarting worker pid={old_pid} after RSS reached "
                            f"{rss_mb:.0f} MiB (limit {max_worker_rss_mb:.0f} MiB).",
                            file=sys.stderr,
                            flush=True,
                        )
                if next_idx < len(items):
                    # Create a fresh queue for the new process to avoid stale pipe state.
                    task_queues[slot_id] = ctx.Queue(maxsize=2)
                    procs[slot_id] = _spawn_slot(slot_id)

            if next_idx < len(items):
                task_queues[slot_id].put(items[next_idx])
                busy_slots.add(slot_id)
                next_idx += 1
    finally:
        for slot_id, proc in enumerate(procs):
            if proc.is_alive():
                try:
                    task_queues[slot_id].put_nowait(None)
                except Exception:
                    pass
        for proc in procs:
            proc.join(timeout=3.0)
            if proc.is_alive():
                proc.terminate()
                proc.join(timeout=2.0)
            if proc.is_alive() and proc.pid is not None:
                try:
                    os.kill(proc.pid, 9)
                except OSError:
                    pass

    return results
