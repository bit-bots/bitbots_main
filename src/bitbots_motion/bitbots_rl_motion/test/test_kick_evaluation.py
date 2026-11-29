"""Unit and integration tests for the RL kick policy evaluation tooling."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np
import pytest
from bitbots_rl_motion.evaluation.kick_cli import main as kick_cli_main
from bitbots_rl_motion.evaluation.kick_policy import (
    KickPolicyRunner,
    load_kick_policy_config,
)
from bitbots_rl_motion.evaluation.kick_reporting import (
    print_kick_summary,
    save_kick_csvs,
    save_kick_json,
    save_kick_plots,
)
from bitbots_rl_motion.evaluation.kick_simulator import (
    HeadlessKickSim,
    KickRolloutResult,
    KickStanceSnapshot,
)
from bitbots_rl_motion.evaluation.kick_sweep import (
    KickScenario,
    KickSweepConfig,
    build_kick_preset,
    evaluate_kick_scenario,
    parse_float_spec,
    run_kick_benchmark,
)
from bitbots_rl_motion.evaluation.policy import load_walk_policy_config
from bitbots_rl_motion.evaluation.simulator import FallCriteria, StanceSettlingError, StanceSpec
from rich.console import Console

PACKAGE_DIR = Path(__file__).resolve().parent.parent
AMP_KICK_CONFIG = PACKAGE_DIR / "configs" / "piplus_amp_kick_model.yaml"
KICK_BALL_CONFIG = PACKAGE_DIR / "configs" / "kick_ball_model.yaml"


def test_load_kick_configs() -> None:
    default_cfg = load_kick_policy_config()
    assert default_cfg.policy_type == "piplus_amp_kick_node"
    assert default_cfg.config_path.name == AMP_KICK_CONFIG.name
    assert default_cfg.num_joints == 20
    assert default_cfg.expected_obs_dim == 288
    assert default_cfg.expected_action_dim == 20
    assert default_cfg.amp_kick_params is not None
    runner_amp = KickPolicyRunner(default_cfg)
    assert runner_amp.config.expected_action_dim == 20

    kb_cfg = load_kick_policy_config(KICK_BALL_CONFIG)
    assert kb_cfg.policy_type == "kick_ball_node"
    assert kb_cfg.num_joints == 22
    assert kb_cfg.expected_obs_dim == 646
    assert kb_cfg.expected_action_dim == 22
    assert kb_cfg.kick_ball_params is not None
    runner_kb = KickPolicyRunner(kb_cfg)
    assert runner_kb.config.expected_action_dim == 22


def test_parse_float_spec_and_kick_presets() -> None:
    assert parse_float_spec("0.2, 0.4, 0.6") == pytest.approx([0.2, 0.4, 0.6])
    assert parse_float_spec("-60:60:30") == pytest.approx([-60.0, -30.0, 0.0, 30.0, 60.0])

    with pytest.raises(ValueError):
        parse_float_spec("1.0:0.0:0.1")
    with pytest.raises(ValueError):
        parse_float_spec("0.0:1.0:0.0")

    overview = build_kick_preset(
        "overview",
        ball_xs=[0.3, 0.5],
        ball_ys=[-0.1, 0.1],
        kick_angles_deg=[-30.0, 0.0, 30.0],
        kick_strengths=[2.0, 4.0],
    )
    assert len(overview) == 4 + 3 + 2
    assert sum(1 for s in overview if s.group == "ball_position") == 4
    assert sum(1 for s in overview if s.group == "kick_angle") == 3
    assert sum(1 for s in overview if s.group == "kick_strength") == 2

    grid = build_kick_preset(
        "grid",
        ball_xs=[0.3, 0.5],
        ball_ys=[0.0],
        kick_angles_deg=[0.0, 30.0],
        kick_strengths=[2.0, 4.0],
    )
    assert len(grid) == 8


def test_evaluate_kick_scenario_circular_angle_aggregation() -> None:
    """Verify circular mean across +/-180 deg boundary and multi-trial aggregation."""

    class _FakeKickSim:
        def __init__(self) -> None:
            self._calls = 0

        def evaluate(
            self,
            snapshot: KickStanceSnapshot,
            ball_pos_rel: tuple[float, float],
            kick_angle_deg: float,
            kick_strength: float,
            *,
            max_duration: float = 4.0,
            post_kick_duration: float = 1.0,
            kick_speed_threshold: float = 0.5,
            seed: int | None = None,
        ) -> KickRolloutResult:
            self._calls += 1
            # Alternate +175 deg and -175 deg around target 180 deg -> circular mean should be +/-180 deg (error 0).
            launch = 175.0 if self._calls % 2 == 1 else -175.0
            err = -5.0 if self._calls % 2 == 1 else 5.0
            return KickRolloutResult(
                ball_pos_rel=ball_pos_rel,
                kick_angle_deg=kick_angle_deg,
                kick_strength=kick_strength,
                survived=True,
                fall_reason=None,
                time_to_fall=None,
                ball_contacted=True,
                kick_succeeded=True,
                time_to_contact=0.6,
                peak_ball_speed=4.0,
                peak_ball_speed_3d=4.1,
                speed_error=0.0,
                launch_angle_deg=launch,
                angle_error_deg=err,
                ball_displacement=5.0,
                ball_end_pos_rel=(-4.5, 0.0),
                max_ball_height=0.09,
                max_tilt_deg=15.0,
                min_base_z=0.31,
                duration_sec=1.6,
            )

    dummy_snap = KickStanceSnapshot(
        qpos=np.zeros(1),
        qvel=np.zeros(1),
        ctrl=np.zeros(1),
        stance_name="walkready",
        settle_duration=0.0,
        settle_walk_model=None,
        settled_robot_xy=(0.0, 0.0),
        settled_robot_yaw=0.0,
        settled_base_z=0.33,
        settled_tilt_deg=2.0,
    )
    scenario = KickScenario("kick_angle", (0.35, 0.0), 180.0, 4.0)
    summary = evaluate_kick_scenario(_FakeKickSim(), dummy_snap, scenario, KickSweepConfig(trials_per_scenario=2))
    assert summary.kick_succeeded
    assert summary.mean_launch_angle_deg is not None
    assert abs(abs(summary.mean_launch_angle_deg) - 180.0) < 1e-6
    assert summary.mean_angle_error_deg == pytest.approx(0.0, abs=1e-6)
    assert summary.mean_abs_angle_error_deg == pytest.approx(5.0)


def test_amp_kick_headless_sim_determinism_and_kick() -> None:
    kick_cfg = load_kick_policy_config(AMP_KICK_CONFIG)
    walk_cfg = load_walk_policy_config()
    sim = HeadlessKickSim(kick_cfg)
    snapshot = sim.prepare_stance(StanceSpec(name="walkready", settle_duration=0.8), settle_walk_config=walk_cfg)

    assert snapshot.settled_base_z > 0.28
    assert snapshot.settle_walk_model == walk_cfg.model_path.name

    r1 = sim.evaluate(snapshot, (0.35, -0.05), kick_angle_deg=0.0, kick_strength=4.0, max_duration=2.5)
    r2 = sim.evaluate(snapshot, (0.35, -0.05), kick_angle_deg=0.0, kick_strength=4.0, max_duration=2.5)
    assert r1.survived and r1.kick_succeeded
    assert r1.peak_ball_speed == pytest.approx(r2.peak_ball_speed, abs=1e-6)
    assert r1.peak_ball_speed > 2.0
    assert r1.ball_displacement > 1.0


def test_kick_ball_node_headless_sim() -> None:
    kick_cfg = load_kick_policy_config(KICK_BALL_CONFIG)
    sim = HeadlessKickSim(kick_cfg)
    snapshot = sim.prepare_stance(StanceSpec(name="walkready", settle_duration=0.0))

    r = sim.evaluate(snapshot, (0.35, -0.05), kick_angle_deg=0.0, kick_strength=4.0, max_duration=3.5)
    assert r.survived and r.kick_succeeded
    assert r.peak_ball_speed > 2.0


def test_kick_stance_settling_failure_raises() -> None:
    kick_cfg = load_kick_policy_config(AMP_KICK_CONFIG)
    sim = HeadlessKickSim(kick_cfg, fall_criteria=FallCriteria(min_base_height=1.0))
    with pytest.raises(StanceSettlingError):
        sim.prepare_stance(StanceSpec(name="walkready", settle_duration=0.0))


def test_end_to_end_kick_benchmark_and_reporting(tmp_path: Path) -> None:
    kick_cfg = load_kick_policy_config(AMP_KICK_CONFIG)
    scenarios = build_kick_preset(
        "overview",
        ball_xs=[0.30, 0.45],
        ball_ys=[-0.10, 0.10],
        kick_angles_deg=[-30.0, 0.0, 30.0],
        kick_strengths=[2.0, 4.0, 6.0],
    )
    result = run_kick_benchmark(
        kick_cfg,
        scenarios,
        stance=StanceSpec(name="walkready", settle_duration=0.0),
        sweep_config=KickSweepConfig(max_duration=2.5, post_kick_duration=0.5, workers=2),
    )

    assert len(result.scenarios) == 10
    assert result.overall_summary.survival_rate > 0.8
    assert result.overall_summary.kick_success_rate > 0.8

    console = Console(record=True, width=120)
    print_kick_summary(result, console=console)
    rendered = console.export_text()
    assert "RL Kick Policy Evaluation" in rendered
    assert "ball_position" in rendered

    json_path = save_kick_json(result, tmp_path / "results.json")
    data = json.loads(json_path.read_text(encoding="utf-8"))
    assert len(data["scenarios"]) == 10
    assert data["metadata"]["policy_type"] == "piplus_amp_kick_node"

    summary_csv, scenarios_csv = save_kick_csvs(result, tmp_path)
    with open(summary_csv, encoding="utf-8") as f:
        assert len(list(csv.DictReader(f))) == 4  # 3 groups + overall
    with open(scenarios_csv, encoding="utf-8") as f:
        assert len(list(csv.DictReader(f))) == 10

    plot_paths = save_kick_plots(result, tmp_path)
    plot_names = {p.name for p in plot_paths}
    assert plot_names == {"ball_position_heatmap.png", "kick_angle_accuracy.png", "kick_strength_curve.png"}
    for p in plot_paths:
        assert p.stat().st_size > 1000


def test_kick_cli_smoke(tmp_path: Path) -> None:
    rc = kick_cli_main(
        [
            "--preset",
            "strengths",
            "--strengths",
            "2.0,4.0,6.0",
            "--settle-duration",
            "0.5",
            "--max-duration",
            "2.5",
            "--post-kick-duration",
            "0.5",
            "--workers",
            "1",
            "--quiet",
            "--output-dir",
            str(tmp_path / "kick_cli_out"),
        ]
    )
    assert rc == 0
    assert (tmp_path / "kick_cli_out" / "results.json").is_file()
    assert (tmp_path / "kick_cli_out" / "kick_strength_curve.png").is_file()
