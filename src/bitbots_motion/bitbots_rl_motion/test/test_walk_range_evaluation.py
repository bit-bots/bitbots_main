"""Unit and integration tests for the RL walk range evaluation tooling."""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

import numpy as np
import pytest
from bitbots_rl_motion.evaluation.cli import main as cli_main
from bitbots_rl_motion.evaluation.policy import (
    WalkPolicyRunner,
    load_walk_policy_config,
)
from bitbots_rl_motion.evaluation.reporting import (
    print_summary,
    save_csvs,
    save_json,
    save_plots,
)
from bitbots_rl_motion.evaluation.simulator import (
    FallCriteria,
    HeadlessWalkSim,
    RolloutResult,
    SimulationSnapshot,
    StanceSettlingError,
    StanceSpec,
)
from bitbots_rl_motion.evaluation.sweep import (
    RaySpec,
    SweepConfig,
    build_ray_preset,
    parse_custom_ray,
    run_walk_range_benchmark,
    sweep_ray,
)
from rich.console import Console

PACKAGE_DIR = Path(__file__).resolve().parent.parent
AMP_CONFIG = PACKAGE_DIR / "configs" / "piplus_amp_walk_model.yaml"
PLAYGROUND_CONFIG = PACKAGE_DIR / "configs" / "playground_walk_model.yaml"
MJLAB_CONFIG = PACKAGE_DIR / "configs" / "mjlab_walk_model.yaml"


def test_load_all_walk_configs() -> None:
    default_cfg = load_walk_policy_config()
    assert default_cfg.policy_type == "piplus_amp_walk_node"
    assert default_cfg.config_path.name == AMP_CONFIG.name

    amp = load_walk_policy_config(AMP_CONFIG)
    assert amp.policy_type == "piplus_amp_walk_node"
    assert amp.num_joints == 20
    assert amp.expected_obs_dim == 73
    assert amp.expected_action_dim == 21
    assert amp.amp_params is not None
    assert amp.model_path.is_file()
    runner_amp = WalkPolicyRunner(amp)
    assert runner_amp.config.expected_action_dim == 21

    pg = load_walk_policy_config(PLAYGROUND_CONFIG)
    assert pg.policy_type == "walk_node"
    assert pg.num_joints == 12
    assert pg.expected_obs_dim == 50
    assert pg.model_path.is_file()
    runner_pg = WalkPolicyRunner(pg)
    assert runner_pg.config.expected_action_dim == 12

    mj = load_walk_policy_config(MJLAB_CONFIG)
    assert mj.policy_type == "mjlab_walk_node"
    assert mj.num_joints == 20
    assert mj.expected_obs_dim == 69
    assert mj.model_path.is_file()
    runner_mj = WalkPolicyRunner(mj)
    assert runner_mj.config.expected_action_dim == 20


def test_amp_runner_state_snapshot_and_command_clipping() -> None:
    amp = load_walk_policy_config(AMP_CONFIG)
    assert amp.amp_params is not None

    gyro = np.zeros(3, dtype=np.float32)
    grav = np.array([0.0, 0.0, -1.0], dtype=np.float32)
    qpos = amp.walkready_state.copy()
    qvel = np.zeros(amp.num_joints, dtype=np.float32)

    # Verify snapshot/restore reproduces exact sequence (including gait clock and stop-settle state).
    runner = WalkPolicyRunner(amp, clip_command=False)
    for _ in range(5):
        runner.step(gyro, grav, qpos, qvel, (0.6, 0.0, 0.0))
    # Transition into stop-settle phase, then snapshot mid-settle.
    runner.step(gyro, grav, qpos, qvel, (0.0, 0.0, 0.0))
    snap = runner.get_state()
    assert snap.stop_settle_settling
    assert snap.gait_clock_phase is not None

    seq_a = [runner.step(gyro, grav, qpos, qvel, (0.0, 0.0, 0.0)) for _ in range(4)]
    runner.set_state(snap)
    seq_b = [runner.step(gyro, grav, qpos, qvel, (0.0, 0.0, 0.0)) for _ in range(4)]
    for a, b in zip(seq_a, seq_b):
        np.testing.assert_array_equal(a, b)

    # Verify clip_command clips commands outside command.min/max to match the clamped command.
    clipped_runner = WalkPolicyRunner(amp, clip_command=True)
    unclipped_runner = WalkPolicyRunner(amp, clip_command=False)
    max_vy = float(amp.amp_params.command_max[1])
    target_from_excess_clipped = clipped_runner.step(gyro, grav, qpos, qvel, (0.0, max_vy + 1.0, 0.0))
    target_from_bound_unclipped = unclipped_runner.step(gyro, grav, qpos, qvel, (0.0, max_vy, 0.0))
    np.testing.assert_allclose(target_from_excess_clipped, target_from_bound_unclipped, atol=1e-6)

    unclipped_runner.reset()
    target_from_excess_unclipped = unclipped_runner.step(gyro, grav, qpos, qvel, (0.0, max_vy + 1.0, 0.0))
    assert not np.allclose(target_from_excess_unclipped, target_from_bound_unclipped)


def test_amp_headless_sim_settle_determinism_and_velocity() -> None:
    cfg = load_walk_policy_config(AMP_CONFIG)
    sim = HeadlessWalkSim(cfg)
    snapshot = sim.prepare_stance(StanceSpec(name="walkready", settle_duration=1.0))

    assert snapshot.settled_base_z > 0.28
    assert snapshot.settled_tilt_deg < 30.0

    r1 = sim.evaluate(snapshot, (1.0, 0.0, 0.0), eval_duration=2.0, warmup_duration=0.8)
    r2 = sim.evaluate(snapshot, (1.0, 0.0, 0.0), eval_duration=2.0, warmup_duration=0.8)
    assert r1.survived and r2.survived
    assert r1.actual_vel is not None and r2.actual_vel is not None
    assert r1.actual_vel == pytest.approx(r2.actual_vel, abs=1e-6)
    assert r1.actual_vel[0] > 0.6


def test_load_policy_config_validation_errors(tmp_path: Path) -> None:
    bad_yaml = tmp_path / "bad.yaml"
    bad_yaml.write_text(
        """
walk_node:
  ros__parameters:
    model: policy_walk.onnx
    joints:
      ordered_relevant_joint_names: ["r_hip_pitch_joint", "l_hip_pitch_joint"]
      walkready_state: [0.0]
    phase:
      control_dt: 0.02
""",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="walkready_state"):
        load_walk_policy_config(bad_yaml)

    with pytest.raises(FileNotFoundError):
        load_walk_policy_config(tmp_path / "nonexistent.yaml")


def test_ray_presets_and_custom_parser() -> None:
    axes = build_ray_preset("axes")
    assert [r.name for r in axes] == ["+vx", "-vx", "+vy", "-vy", "+vtheta", "-vtheta"]

    planar = build_ray_preset("planar", planar_angles=8)
    assert len(planar) == 10
    assert sum(1 for r in planar if r.is_planar) == 8
    assert sum(1 for r in planar if r.is_pure_angular) == 2

    all_rays = build_ray_preset("all", planar_angles=8)
    assert len(all_rays) == 14

    custom = parse_custom_ray("diag:3,4,0")
    assert custom.name == "diag"
    assert custom.units == "m/s"
    assert custom.direction == pytest.approx((0.6, 0.8, 0.0))

    custom_yaw = parse_custom_ray("0,0,-2")
    assert custom_yaw.units == "rad/s"
    assert custom_yaw.direction == pytest.approx((0.0, 0.0, -1.0))

    with pytest.raises(ValueError):
        parse_custom_ray("1,2")


def test_sweep_ray_binary_search_and_peak_collapse_detection() -> None:
    """Verify binary search precision and peak-vs-stability separation with a synthetic simulator."""

    class _FakeSim:
        def evaluate(
            self,
            snapshot: SimulationSnapshot,
            cmd_vel: tuple[float, float, float],
            eval_duration: float = 4.0,
            warmup_duration: float = 1.5,
            stop_signal: bool = False,
            seed: int | None = None,
        ) -> RolloutResult:
            vx = cmd_vel[0]
            # Survives up to 1.24, but velocity collapses to 0.05 above 0.95.
            if vx > 1.24:
                return RolloutResult(
                    cmd_vel=cmd_vel,
                    survived=False,
                    fall_reason="tilt",
                    time_to_fall=1.2,
                    eval_duration=eval_duration,
                    warmup_duration=warmup_duration,
                    actual_vel=None,
                    actual_vel_std=None,
                    tracking_error=None,
                    max_tilt_deg=70.0,
                    min_base_z=0.12,
                    mean_base_z=0.25,
                    final_position_xy=(0.0, 0.0),
                )
            actual_vx = vx * 0.9 if vx <= 0.95 else 0.05
            return RolloutResult(
                cmd_vel=cmd_vel,
                survived=True,
                fall_reason=None,
                time_to_fall=None,
                eval_duration=eval_duration,
                warmup_duration=warmup_duration,
                actual_vel=(actual_vx, 0.0, 0.0),
                actual_vel_std=(0.02, 0.01, 0.01),
                tracking_error=(actual_vx - vx, 0.0, 0.0),
                max_tilt_deg=12.0,
                min_base_z=0.31,
                mean_base_z=0.32,
                final_position_xy=(actual_vx * eval_duration, 0.0),
            )

    ray = RaySpec("+vx", (1.0, 0.0, 0.0), max_bound=2.0, coarse_step=0.2, tolerance=0.02, units="m/s")
    dummy_snapshot = SimulationSnapshot(
        qpos=np.zeros(1),
        qvel=np.zeros(1),
        ctrl=np.zeros(1),
        policy_state=WalkPolicyRunner(load_walk_policy_config(PLAYGROUND_CONFIG)).get_state(),
        stance_name="walkready",
        settle_duration=1.0,
        settled_base_z=0.32,
        settled_tilt_deg=3.0,
    )
    res = sweep_ray(_FakeSim(), dummy_snapshot, ray, SweepConfig())

    assert not res.hit_max_bound
    assert 1.22 <= res.max_stable_magnitude <= 1.24
    assert res.first_fall_magnitude is not None
    assert res.first_fall_magnitude - res.max_stable_magnitude <= ray.tolerance + 1e-9
    assert res.first_fall_reason == "tilt"
    # Peak achieved velocity and max valid magnitude should both refine right up to the 0.95 collapse boundary,
    # well below max_stable (~1.24).
    assert res.cmd_magnitude_at_peak_achieved is not None
    assert 0.93 <= res.cmd_magnitude_at_peak_achieved <= 0.95 + 1e-9
    assert res.peak_achieved_speed == pytest.approx(res.cmd_magnitude_at_peak_achieved * 0.9)
    assert 0.93 <= res.max_valid_magnitude <= 0.95 + 1e-9


def test_headless_sim_settle_determinism_and_velocity() -> None:
    cfg = load_walk_policy_config(PLAYGROUND_CONFIG)
    sim = HeadlessWalkSim(cfg)
    snapshot = sim.prepare_stance(StanceSpec(name="walkready", settle_duration=1.0))

    assert snapshot.settled_base_z > 0.25
    assert snapshot.settled_tilt_deg < 30.0

    r1 = sim.evaluate(snapshot, (0.5, 0.0, 0.0), eval_duration=2.0, warmup_duration=0.8)
    r2 = sim.evaluate(snapshot, (0.5, 0.0, 0.0), eval_duration=2.0, warmup_duration=0.8)
    assert r1.survived and r2.survived
    assert r1.actual_vel is not None and r2.actual_vel is not None
    assert r1.actual_vel == pytest.approx(r2.actual_vel, abs=1e-6)
    assert r1.actual_vel[0] > 0.25


def test_stance_settling_failure_raises() -> None:
    cfg = load_walk_policy_config(PLAYGROUND_CONFIG)
    sim = HeadlessWalkSim(cfg, fall_criteria=FallCriteria(min_base_height=1.0))
    with pytest.raises(StanceSettlingError):
        sim.prepare_stance(StanceSpec(name="walkready", settle_duration=0.5))


def test_end_to_end_benchmark_and_reporting(tmp_path: Path) -> None:
    cfg = load_walk_policy_config(PLAYGROUND_CONFIG)
    rays = build_ray_preset(
        "planar",
        planar_angles=4,
        linear_max=0.6,
        linear_step=0.3,
        linear_tol=0.1,
        angular_max=1.0,
        angular_step=0.5,
        angular_tol=0.2,
    )
    result = run_walk_range_benchmark(
        cfg,
        rays,
        stance=StanceSpec(name="walkready", settle_duration=1.0),
        sweep_config=SweepConfig(eval_duration=1.5, warmup_duration=0.5, workers=2),
    )

    assert len(result.rays) == 6
    by_name = {r.ray.name: r for r in result.rays}
    assert by_name["+vx"].max_stable_magnitude == pytest.approx(0.6)
    assert by_name["+vx"].actual_vel_at_max_stable is not None
    assert by_name["+vx"].actual_vel_at_max_stable[0] > 0.3

    # Verify terminal summary rendering does not fail.
    console = Console(record=True, width=120)
    print_summary(result, console=console)
    rendered = console.export_text()
    assert "+vx" in rendered
    assert "RL Walk Range Measurement" in rendered

    # Verify JSON, CSV, and matplotlib plot outputs.
    json_path = save_json(result, tmp_path / "results.json")
    data = json.loads(json_path.read_text(encoding="utf-8"))
    assert len(data["rays"]) == 6
    assert data["stance"]["name"] == "walkready"

    summary_csv, samples_csv = save_csvs(result, tmp_path)
    with open(summary_csv, encoding="utf-8") as f:
        summary_rows = list(csv.DictReader(f))
    assert len(summary_rows) == 6
    with open(samples_csv, encoding="utf-8") as f:
        sample_rows = list(csv.DictReader(f))
    assert len(sample_rows) >= 12

    plot_paths = save_plots(result, tmp_path)
    plot_names = {p.name for p in plot_paths}
    assert "axis_velocity_curves.png" in plot_names
    assert "planar_envelope.png" in plot_names
    for p in plot_paths:
        assert p.stat().st_size > 1000


def test_cli_smoke(tmp_path: Path) -> None:
    rc = cli_main(
        [
            "--preset",
            "axes",
            "--settle-duration",
            "0.8",
            "--eval-duration",
            "1.2",
            "--warmup-duration",
            "0.4",
            "--linear-max",
            "0.4",
            "--linear-step",
            "0.4",
            "--angular-max",
            "0.5",
            "--angular-step",
            "0.5",
            "--workers",
            "1",
            "--quiet",
            "--output-dir",
            str(tmp_path / "cli_out"),
        ]
    )
    assert rc == 0
    assert (tmp_path / "cli_out" / "results.json").is_file()
    assert (tmp_path / "cli_out" / "axis_velocity_curves.png").is_file()
    assert not math.isnan(json.loads((tmp_path / "cli_out" / "results.json").read_text())["stance"]["settled_base_z"])
