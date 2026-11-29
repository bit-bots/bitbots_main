"""Tests for crash-safe atomic persistence, resumability, conflict checks, and scenario extension."""

from __future__ import annotations

import json
from pathlib import Path
from unittest.mock import patch

import pytest
from bitbots_rl_motion.evaluation import kick_sweep, sweep
from bitbots_rl_motion.evaluation.cli import main as walk_cli_main
from bitbots_rl_motion.evaluation.kick_cli import main as kick_cli_main
from bitbots_rl_motion.evaluation.kick_policy import load_kick_policy_config
from bitbots_rl_motion.evaluation.kick_sweep import KickScenario, KickSweepConfig, run_kick_benchmark
from bitbots_rl_motion.evaluation.policy import load_walk_policy_config
from bitbots_rl_motion.evaluation.simulator import StanceSpec
from bitbots_rl_motion.evaluation.state import (
    STATUS_FILENAME,
    ConflictingStatusError,
    CorruptStatusError,
    atomic_write_json,
    atomic_write_via_temp,
    load_status_file,
)
from bitbots_rl_motion.evaluation.sweep import RaySpec, SweepConfig, run_walk_range_benchmark

PACKAGE_DIR = Path(__file__).resolve().parent.parent
PLAYGROUND_CONFIG = PACKAGE_DIR / "configs" / "playground_walk_model.yaml"
KICK_BALL_CONFIG = PACKAGE_DIR / "configs" / "kick_ball_model.yaml"


def test_atomic_write_preserves_existing_file_on_failure(tmp_path: Path) -> None:
    target = tmp_path / "data.json"
    atomic_write_json(target, {"ok": True, "count": 1})

    def _failing_writer(tmp_file: Path) -> None:
        tmp_file.write_text('{"corrupt": ', encoding="utf-8")
        raise RuntimeError("simulated crash during write")

    with pytest.raises(RuntimeError, match="simulated crash"):
        atomic_write_via_temp(target, _failing_writer)

    # Original file must remain intact and no temp files left behind.
    assert json.loads(target.read_text(encoding="utf-8")) == {"ok": True, "count": 1}
    assert [p.name for p in tmp_path.iterdir()] == ["data.json"]


def test_walk_startup_status_interrupt_resume_and_extend(tmp_path: Path) -> None:
    out_dir = tmp_path / "walk_run"
    cfg = load_walk_policy_config(PLAYGROUND_CONFIG)
    rays = [
        RaySpec("+vx", (1.0, 0.0, 0.0), max_bound=0.4, coarse_step=0.4, tolerance=0.1, units="m/s"),
        RaySpec("-vx", (-1.0, 0.0, 0.0), max_bound=0.4, coarse_step=0.4, tolerance=0.1, units="m/s"),
    ]
    stance = StanceSpec(name="walkready", settle_duration=0.6)
    sweep_cfg = SweepConfig(eval_duration=1.0, warmup_duration=0.3, workers=1)

    # Simulate an interruption right after the first ray completes.
    def _interrupt_after_first(done: int, total: int, _res: sweep.RayResult) -> None:
        # Status and incremental results must already be on disk and valid JSON.
        status_now = load_status_file(out_dir)
        assert status_now["state"] == "running"
        assert status_now["completed_count"] == done
        assert status_now["total_count"] == total
        results_now = json.loads((out_dir / "results.json").read_text(encoding="utf-8"))
        assert len(results_now["rays"]) == done
        if done == 1:
            raise KeyboardInterrupt()

    with pytest.raises(KeyboardInterrupt):
        run_walk_range_benchmark(
            cfg,
            rays,
            stance=stance,
            sweep_config=sweep_cfg,
            output_dir=out_dir,
            progress_callback=_interrupt_after_first,
        )

    status_mid = load_status_file(out_dir)
    assert status_mid["state"] == "running"
    assert status_mid["completed_count"] == 1
    assert status_mid["total_count"] == 2

    # Resume via CLI WITHOUT repeating config, stance, eval/warmup durations, or rays!
    with patch.object(sweep, "sweep_ray", wraps=sweep.sweep_ray) as spy_sweep:
        rc = walk_cli_main(["--resume", str(out_dir), "--workers", "1", "--quiet"])
        assert rc == 0
        # Only the 1 remaining ray should have been executed.
        assert spy_sweep.call_count == 1

    status_done = load_status_file(out_dir)
    assert status_done["state"] == "completed"
    assert status_done["completed_count"] == 2
    assert status_done["total_count"] == 2
    results_done = json.loads((out_dir / "results.json").read_text(encoding="utf-8"))
    assert [r["name"] for r in results_done["rays"]] == ["+vx", "-vx"]

    # Re-running --resume on an already-completed folder executes 0 rays.
    with patch.object(sweep, "sweep_ray", wraps=sweep.sweep_ray) as spy_sweep:
        rc = walk_cli_main(["--resume", str(out_dir), "--workers", "1", "--quiet"])
        assert rc == 0
        assert spy_sweep.call_count == 0

    # Add a brand new ray to the same folder without repeating base parameters!
    with patch.object(sweep, "sweep_ray", wraps=sweep.sweep_ray) as spy_sweep:
        rc = walk_cli_main(
            [
                "--resume",
                str(out_dir),
                "--ray",
                "diag:1,1,0",
                "--linear-max",
                "0.4",
                "--linear-step",
                "0.4",
                "--linear-tol",
                "0.1",
                "--workers",
                "1",
                "--quiet",
            ]
        )
        assert rc == 0
        assert spy_sweep.call_count == 1

    results_extended = json.loads((out_dir / "results.json").read_text(encoding="utf-8"))
    assert [r["name"] for r in results_extended["rays"]] == ["+vx", "-vx", "diag"]


def test_walk_refuses_conflicting_or_corrupt_status(tmp_path: Path) -> None:
    out_dir = tmp_path / "walk_conflict"
    rc = walk_cli_main(
        [
            "--config",
            str(PLAYGROUND_CONFIG),
            "--ray",
            "+vx:1,0,0",
            "--linear-max",
            "0.4",
            "--linear-step",
            "0.4",
            "--linear-tol",
            "0.1",
            "--settle-duration",
            "0.5",
            "--eval-duration",
            "1.0",
            "--warmup-duration",
            "0.3",
            "--workers",
            "1",
            "--no-plots",
            "--quiet",
            "-o",
            str(out_dir),
        ]
    )
    assert rc == 0
    original_status = (out_dir / STATUS_FILENAME).read_text(encoding="utf-8")

    # Conflicting eval_duration without --resume -> refused.
    rc_conflict = walk_cli_main(
        [
            "--config",
            str(PLAYGROUND_CONFIG),
            "--ray",
            "+vx:1,0,0",
            "--linear-max",
            "0.4",
            "--linear-step",
            "0.4",
            "--linear-tol",
            "0.1",
            "--settle-duration",
            "0.5",
            "--eval-duration",
            "2.0",
            "--warmup-duration",
            "0.3",
            "--workers",
            "1",
            "--no-plots",
            "--quiet",
            "-o",
            str(out_dir),
        ]
    )
    assert rc_conflict != 0
    assert (out_dir / STATUS_FILENAME).read_text(encoding="utf-8") == original_status

    # Conflicting parameter explicitly passed alongside --resume -> refused.
    rc_resume_conflict = walk_cli_main(["--resume", str(out_dir), "--eval-duration", "2.0", "--quiet"])
    assert rc_resume_conflict != 0
    assert (out_dir / STATUS_FILENAME).read_text(encoding="utf-8") == original_status

    # Conflicting ray bound on the same ray direction -> refused.
    rc_ray_conflict = walk_cli_main(
        [
            "--resume",
            str(out_dir),
            "--ray",
            "+vx:1,0,0",
            "--linear-max",
            "0.8",
            "--linear-step",
            "0.4",
            "--linear-tol",
            "0.1",
            "--quiet",
        ]
    )
    assert rc_ray_conflict != 0

    # Targeting a walk folder with the kick CLI -> refused.
    rc_wrong_kind = kick_cli_main(["--resume", str(out_dir), "--quiet"])
    assert rc_wrong_kind != 0

    # Direct library call raises ConflictingStatusError.
    with pytest.raises(ConflictingStatusError):
        run_walk_range_benchmark(
            load_walk_policy_config(PLAYGROUND_CONFIG),
            [RaySpec("+vx", (1.0, 0.0, 0.0), max_bound=0.4, coarse_step=0.4, tolerance=0.1, units="m/s")],
            stance=StanceSpec(name="walkready", settle_duration=0.5),
            sweep_config=SweepConfig(eval_duration=2.0, warmup_duration=0.3, workers=1),
            output_dir=out_dir,
        )

    # Corrupt status.json -> refused cleanly.
    (out_dir / STATUS_FILENAME).write_text("{not valid json", encoding="utf-8")
    with pytest.raises(CorruptStatusError):
        load_status_file(out_dir)
    assert walk_cli_main(["--resume", str(out_dir), "--quiet"]) != 0


def test_kick_interrupt_resume_extend_and_conflict(tmp_path: Path) -> None:
    out_dir = tmp_path / "kick_run"
    kick_cfg = load_kick_policy_config()
    scenarios = [
        KickScenario("kick_strength", (0.35, 0.0), 0.0, 2.0),
        KickScenario("kick_strength", (0.35, 0.0), 0.0, 4.0),
        KickScenario("kick_strength", (0.35, 0.0), 0.0, 6.0),
    ]
    stance = StanceSpec(name="walkready", settle_duration=0.0)
    sweep_cfg = KickSweepConfig(max_duration=2.0, post_kick_duration=0.4, workers=1)

    def _interrupt_after_first(done: int, total: int, _res: kick_sweep.KickScenarioSummary) -> None:
        status_now = load_status_file(out_dir)
        assert status_now["state"] == "running"
        assert status_now["completed_unique_count"] == done
        assert status_now["total_unique_count"] == total
        if done == 1:
            raise KeyboardInterrupt()

    with pytest.raises(KeyboardInterrupt):
        run_kick_benchmark(
            kick_cfg,
            scenarios,
            stance=stance,
            sweep_config=sweep_cfg,
            output_dir=out_dir,
            progress_callback=_interrupt_after_first,
        )

    assert load_status_file(out_dir)["completed_unique_count"] == 1

    # Resume via CLI without repeating base parameters; only the remaining 2 scenarios should run.
    with patch.object(kick_sweep, "evaluate_kick_scenario", wraps=kick_sweep.evaluate_kick_scenario) as spy_eval:
        rc = kick_cli_main(["--resume", str(out_dir), "--workers", "1", "--quiet"])
        assert rc == 0
        assert spy_eval.call_count == 2

    status_done = load_status_file(out_dir)
    assert status_done["state"] == "completed"
    assert status_done["completed_unique_count"] == 3

    # Add a new angle sweep to the same folder; (0.35, 0.0, 0.0, 4.0) is already completed and reused!
    with patch.object(kick_sweep, "evaluate_kick_scenario", wraps=kick_sweep.evaluate_kick_scenario) as spy_eval:
        rc = kick_cli_main(
            [
                "--resume",
                str(out_dir),
                "--preset",
                "angles",
                "--angles",
                "-30,0,30",
                "--workers",
                "1",
                "--quiet",
            ]
        )
        assert rc == 0
        # 0 deg at (0.35, 0.0, 4.0) was already run in kick_strength, so only -30 and +30 should execute!
        assert spy_eval.call_count == 2

    results_merged = json.loads((out_dir / "results.json").read_text(encoding="utf-8"))
    assert len(results_merged["scenarios"]) == 6
    assert (out_dir / "kick_strength_curve.png").is_file()
    assert (out_dir / "kick_angle_accuracy.png").is_file()

    # Conflicting model config or max-duration is refused.
    assert kick_cli_main(["--resume", str(out_dir), "--config", str(KICK_BALL_CONFIG), "--quiet"]) != 0
    assert kick_cli_main(["--resume", str(out_dir), "--max-duration", "5.0", "--quiet"]) != 0

    # Targeting a kick folder with the walk CLI is refused.
    assert walk_cli_main(["--resume", str(out_dir), "--quiet"]) != 0
