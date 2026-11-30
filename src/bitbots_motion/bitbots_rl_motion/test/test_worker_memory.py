"""Regression tests for persistence memory leaks, visual-mesh stripping, and the worker RSS watchdog."""

from __future__ import annotations

import gc
import os
import tracemalloc
from pathlib import Path

from bitbots_rl_motion.evaluation.kick_policy import load_kick_policy_config
from bitbots_rl_motion.evaluation.kick_simulator import HeadlessKickSim
from bitbots_rl_motion.evaluation.state import atomic_write_json
from bitbots_rl_motion.evaluation.worker_pool import get_process_rss_mb, run_tasks_with_memory_watchdog

# Intentional worker-side leak buffer used only by test_worker_memory_watchdog_recycles_leaking_worker.
_LEAK_BALLAST: list[bytearray] = []


def _leaking_worker_task(item: int) -> tuple[int, int]:
    """Allocate ~18 MiB inside the worker process per task and return `(item, pid)`."""
    _LEAK_BALLAST.append(bytearray(18 * 1024 * 1024))
    return item, os.getpid()


def test_atomic_write_json_no_closure_memory_leak(tmp_path: Path) -> None:
    """Repeated atomic_write_json calls must not pin serialized strings in beartype closure caches."""
    payload = {"values": list(range(100_000))}
    target = tmp_path / "status.json"

    # Warm up once
    atomic_write_json(target, payload)
    gc.collect()

    tracemalloc.start()
    try:
        before_cur, _ = tracemalloc.get_traced_memory()
        for _ in range(20):
            atomic_write_json(target, payload)
        gc.collect()
        after_cur, _ = tracemalloc.get_traced_memory()
    finally:
        tracemalloc.stop()

    delta_mb = (after_cur - before_cur) / (1024.0 * 1024.0)
    # Previously leaked ~20 x payload_size (>20 MiB); now net growth should be negligible (<1 MiB).
    assert delta_mb < 1.0, f"atomic_write_json leaked {delta_mb:.2f} MiB over 20 writes"


def test_headless_kick_sim_strips_visual_only_meshes() -> None:
    """Headless physics-only simulators should not load high-poly visual STL meshes into worker RAM."""
    cfg = load_kick_policy_config()
    sim = HeadlessKickSim(cfg, intra_op_threads=1)
    assert sim.model.nmesh == 0
    assert sim.model.nmeshvert == 0


def test_worker_memory_watchdog_recycles_leaking_worker() -> None:
    """Watchdog must restart a worker whose RSS crosses max_worker_rss_mb and still complete all tasks."""
    # Spawned Python worker starts around ~35-80 MiB; allocating 18 MiB per task quickly crosses 110 MiB.
    recycled: list[tuple[int, float, float]] = []

    def _on_recycle(pid: int, rss_mb: float, limit_mb: float) -> None:
        recycled.append((pid, rss_mb, limit_mb))

    items = list(range(10))
    results = run_tasks_with_memory_watchdog(
        items,
        _leaking_worker_task,
        max_workers=1,
        max_worker_rss_mb=110.0,
        on_worker_recycle=_on_recycle,
    )

    assert sorted(item for item, _ in results) == items
    pids = {pid for _, pid in results}
    assert len(pids) >= 2, f"Expected worker to recycle across multiple PIDs, saw only {pids}"
    assert len(recycled) >= 1
    assert all(rss >= limit for _, rss, limit in recycled)
    assert get_process_rss_mb() > 0.0
