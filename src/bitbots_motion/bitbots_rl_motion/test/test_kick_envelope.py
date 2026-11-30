"""Unit and end-to-end tests for KickEnvelope, ball roll-out to rest, and inverse kick mapping."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest
from bitbots_rl_motion.evaluation.kick_cli import main as kick_cli_main
from bitbots_rl_motion.evaluation.kick_envelope import (
    KICK_ENVELOPE_FILENAME,
    KickEnvelope,
    KickValidityCriteria,
)
from bitbots_rl_motion.evaluation.kick_reporting import (
    print_kick_envelope_summary,
    reanalyze_kick_results,
    save_kick_envelope,
    save_kick_envelope_plots,
)
from bitbots_rl_motion.evaluation.kick_simulator import BALL_RADIUS, BallRolloutSim
from bitbots_rl_motion.evaluation.kick_sweep import KickScenario, KickScenarioSummary, build_kick_preset
from rich.console import Console


def _synthetic_rest_pos(
    ball_xy: tuple[float, float],
    kick_angle_deg: float,
    kick_strength: float,
) -> tuple[float, float]:
    """Smooth nonlinear forward model with ball_y-dependent angle bias and quadratic roll-out distance."""
    # Systematic deflection depending on lateral ball position (e.g. +12 deg at y=+0.2, -12 deg at y=-0.2)
    angle_bias_deg = 60.0 * ball_xy[1]
    actual_angle_rad = math.radians(kick_angle_deg + angle_bias_deg)
    # Distance grows monotonically with strength and slightly depends on ball_x
    dist = (0.30 + 0.10 * ball_xy[0]) * (kick_strength**2)
    return (ball_xy[0] + dist * math.cos(actual_angle_rad), ball_xy[1] + dist * math.sin(actual_angle_rad))


def _make_synthetic_scenarios(
    ball_xs: tuple[float, ...] = (0.25, 0.45, 0.65),
    ball_ys: tuple[float, ...] = (-0.20, 0.0, 0.20),
    angles: tuple[float, ...] = (-150.0, -120.0, -90.0, -60.0, -30.0, 0.0, 30.0, 60.0, 90.0, 120.0, 150.0, 180.0),
    strengths: tuple[float, ...] = (1.5, 2.5, 4.0, 6.0),
    invalid_predicate=None,
) -> list[KickScenarioSummary]:
    out: list[KickScenarioSummary] = []
    for bx in ball_xs:
        for by in ball_ys:
            for ang in angles:
                for st in strengths:
                    is_bad = bool(invalid_predicate(bx, by, ang, st)) if invalid_predicate is not None else False
                    rest_xy = _synthetic_rest_pos((bx, by), ang, st)
                    disp = math.hypot(rest_xy[0] - bx, rest_xy[1] - by)
                    out.append(
                        KickScenarioSummary(
                            scenario=KickScenario("envelope", (bx, by), ang, st),
                            num_trials=3,
                            survived=not is_bad,
                            survival_rate=0.0 if is_bad else 1.0,
                            contact_rate=0.0 if is_bad else 1.0,
                            kick_succeeded=not is_bad,
                            kick_success_rate=0.0 if is_bad else 1.0,
                            mean_time_to_contact=None if is_bad else 0.5,
                            mean_peak_ball_speed=0.0 if is_bad else st,
                            std_peak_ball_speed=0.05,
                            mean_peak_ball_speed_3d=0.0 if is_bad else st,
                            mean_speed_error=0.0,
                            mean_launch_angle_deg=ang + 60.0 * by,
                            mean_angle_error_deg=60.0 * by,
                            mean_abs_angle_error_deg=abs(60.0 * by),
                            mean_ball_displacement=disp * 0.5,
                            mean_max_ball_height=0.10,
                            max_tilt_deg=15.0,
                            min_base_z=0.35,
                            fall_reasons=("tilt",) if is_bad else (),
                            min_time_to_fall=0.8 if is_bad else None,
                            mean_ball_rest_pos_rel=rest_xy,
                            std_ball_rest_pos_m=0.08,
                            mean_ball_rest_displacement=disp,
                            std_ball_rest_displacement=0.06,
                        )
                    )
    return out


def test_ball_rollout_sim_physics() -> None:
    sim = BallRolloutSim()
    # Stationary ball returns immediately
    qpos0 = np.array([1.2, -0.3, BALL_RADIUS, 1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    qvel0 = np.zeros(6, dtype=np.float64)
    rx, ry, t = sim.roll_to_rest(qpos0, qvel0)
    assert rx == pytest.approx(1.2)
    assert ry == pytest.approx(-0.3)
    assert t == pytest.approx(0.0)

    # Faster initial rolling kick travels strictly farther in the launch direction
    dists: list[float] = []
    for spd in (1.5, 3.0, 5.0):
        vx, vy = spd * math.cos(0.4), spd * math.sin(0.4)
        qv = np.array([vx, vy, 0.0, -vy / BALL_RADIUS, vx / BALL_RADIUS, 0.0], dtype=np.float64)
        rx, ry, dt = sim.roll_to_rest(qpos0, qv)
        assert dt > 0.5
        dx, dy = rx - 1.2, ry - (-0.3)
        dists.append(math.hypot(dx, dy))
        assert math.atan2(dy, dx) == pytest.approx(0.4, abs=0.05)
    assert dists[0] < dists[1] < dists[2]


def test_kick_envelope_preset_generation() -> None:
    scs = build_kick_preset(
        "envelope",
        ball_xs=[0.25, 0.45],
        ball_ys=[-0.1, 0.1],
        kick_angles_deg=[-30.0, 0.0, 30.0],
        kick_strengths=[2.0, 4.0],
    )
    assert len(scs) == 2 * 2 * 3 * 2
    assert all(s.group == "envelope" for s in scs)


def test_kick_envelope_inverse_mapping_bias_and_wraparound() -> None:
    scenarios = _make_synthetic_scenarios()
    env = KickEnvelope.from_scenarios(scenarios)
    assert env.num_valid_scenarios == len(scenarios)

    # Check continuous intermediate ball position (not on grid!) and non-grid target, including bias compensation
    ball_xy = (0.35, 0.10)  # +6 deg systematic bias
    true_strength = 3.2
    for true_angle in (-175.0, -45.0, 12.0, 172.0):
        target_xy = _synthetic_rest_pos(ball_xy, true_angle, true_strength)
        res = env.query(target_xy, ball_xy, clamp=False)
        assert res.in_envelope is True
        assert res.ball_in_workspace is True
        assert res.clamped is False
        assert res.kick_strength is not None
        assert res.kick_angle_deg is not None
        assert res.kick_strength == pytest.approx(true_strength, abs=0.25)
        ang_diff = math.degrees(
            math.atan2(
                math.sin(math.radians(res.kick_angle_deg - true_angle)),
                math.cos(math.radians(res.kick_angle_deg - true_angle)),
            )
        )
        assert abs(ang_diff) < 3.0

        # Curried mapper & forward model check
        cmd = env.for_ball(ball_xy)(target_xy)
        assert cmd == (res.kick_strength, res.kick_angle_deg)
        fwd = env.forward(ball_xy, res.kick_strength, res.kick_angle_deg)
        assert fwd is not None
        assert math.hypot(fwd[0] - target_xy[0], fwd[1] - target_xy[1]) < 0.25

    rt = env.evaluate_roundtrip_accuracy()
    assert rt["recovery_rate"] == pytest.approx(1.0)
    assert rt["mean_position_error_m"] is not None
    assert float(rt["mean_position_error_m"]) < 0.05


def test_kick_envelope_out_of_bounds_and_clamping() -> None:
    # Non-cyclic forward fan: angles -60..+60 deg, strengths 2.0..5.0 m/s
    scenarios = _make_synthetic_scenarios(
        ball_xs=(0.30, 0.50),
        ball_ys=(-0.15, 0.15),
        angles=(-60.0, -30.0, 0.0, 30.0, 60.0),
        strengths=(2.0, 3.5, 5.0),
    )
    env = KickEnvelope.from_scenarios(scenarios)
    ball_xy = (0.40, 0.0)

    # 1. Ball outside workspace -> returns None even with clamp=True
    assert env.is_ball_kickable((1.5, 0.0)) is False
    assert env.map_kick((3.0, 0.0), (1.5, 0.0), clamp=False) is None
    res_ball_out = env.query((3.0, 0.0), (1.5, 0.0), clamp=True)
    assert res_ball_out.ball_in_workspace is False
    assert res_ball_out.clamp_reason == "ball_out_of_workspace"
    assert res_ball_out.kick_strength is None

    # 2. Target too far along valid direction (0 deg)
    far_target = (25.0, 0.0)
    res_far_strict = env.query(far_target, ball_xy, clamp=False)
    assert res_far_strict.in_envelope is False
    assert res_far_strict.clamp_reason == "target_too_far"
    assert res_far_strict.kick_strength is None

    res_far_clamped = env.query(far_target, ball_xy, clamp=True)
    assert res_far_clamped.clamped is True
    assert res_far_clamped.clamp_reason == "target_too_far"
    assert res_far_clamped.kick_strength == pytest.approx(5.0, abs=0.1)
    assert res_far_clamped.kick_angle_deg == pytest.approx(0.0, abs=2.0)

    # 3. Target too close along valid direction (inside inner min-strength ring)
    near_target = (0.60, 0.0)
    res_near_strict = env.query(near_target, ball_xy, clamp=False)
    assert res_near_strict.in_envelope is False
    assert res_near_strict.clamp_reason == "target_too_close"

    res_near_clamped = env.query(near_target, ball_xy, clamp=True)
    assert res_near_clamped.clamped is True
    assert res_near_clamped.kick_strength == pytest.approx(2.0, abs=0.1)
    assert res_near_clamped.kick_angle_deg == pytest.approx(0.0, abs=2.0)

    # 4. Target in unreachable backward direction -> clamps to nearest boundary point
    back_target = (-3.0, 0.5)
    res_back_strict = env.query(back_target, ball_xy, clamp=False)
    assert res_back_strict.clamp_reason == "target_direction_unreachable"
    res_back_clamped = env.query(back_target, ball_xy, clamp=True)
    assert res_back_clamped.clamped is True
    assert res_back_clamped.kick_strength is not None
    assert res_back_clamped.kick_angle_deg is not None
    assert res_back_clamped.kick_angle_deg > 45.0  # nearest boundary is the +60 deg left edge

    # 5. Reachable range query along 0 deg
    rng = env.reachable_range(ball_xy, 0.0)
    assert rng is not None
    r_min, r_max = rng
    assert 0.5 < r_min < r_max


def test_kick_envelope_validity_filtering_and_partial_corner_workspace() -> None:
    # Make corner (0.50, 0.15) completely invalid (robot falls)
    scenarios = _make_synthetic_scenarios(
        ball_xs=(0.30, 0.50),
        ball_ys=(-0.15, 0.15),
        angles=(-30.0, 0.0, 30.0),
        strengths=(2.0, 4.0),
        invalid_predicate=lambda bx, by, ang, st: bx > 0.45 and by > 0.10,
    )
    env = KickEnvelope.from_scenarios(scenarios)
    # Near the valid corner (0.32, -0.12) inside the 3-valid-corner triangle -> kickable
    assert env.is_ball_kickable((0.32, -0.12)) is True
    # Near the invalid corner (0.48, 0.12) outside the 3-valid-corner triangle -> not kickable
    assert env.is_ball_kickable((0.48, 0.12)) is False

    # Tightening atol/rtol below 0.08 rejects all scenarios
    strict_env = KickEnvelope.from_scenarios(
        scenarios,
        criteria=KickValidityCriteria(max_landing_std_atol=0.05, max_landing_std_rtol=0.0),
    )
    assert strict_env.num_valid_scenarios == 0
    assert strict_env.is_ball_kickable((0.32, -0.12)) is False

    # Distance-scaled tolerance accepts 0.8 m scatter at 10 m (limit 1.35 m) but rejects it at 1 m (limit 0.45 m).
    default_crit = KickValidityCriteria()
    assert default_crit.is_valid_point(
        survival_rate=1.0,
        kick_success_rate=1.0,
        rest_pos_rel=(10.3, 0.0),
        rest_displacement=10.0,
        landing_std_m=0.80,
    )
    assert not default_crit.is_valid_point(
        survival_rate=1.0,
        kick_success_rate=1.0,
        rest_pos_rel=(1.3, 0.0),
        rest_displacement=1.0,
        landing_std_m=0.80,
    )

    # Legacy max_landing_std_m serialization remains readable.
    legacy = KickValidityCriteria.from_dict({"max_landing_std_m": 0.75})
    assert legacy.max_landing_std_atol == pytest.approx(0.75)
    assert legacy.max_landing_std_rtol == pytest.approx(0.0)


def test_kick_envelope_save_load_plots_and_reanalyze(tmp_path: Path) -> None:
    scenarios = _make_synthetic_scenarios(
        ball_xs=(0.30, 0.50),
        ball_ys=(-0.15, 0.15),
        angles=(-60.0, 0.0, 60.0),
        strengths=(2.0, 4.0),
    )
    env = KickEnvelope.from_scenarios(scenarios, metadata={"model_path": "amp_kick.onnx"})
    saved = save_kick_envelope(env, tmp_path)
    assert saved.name == KICK_ENVELOPE_FILENAME
    loaded = KickEnvelope.load(saved)
    assert loaded.ball_xs == env.ball_xs
    assert loaded.ball_ys == env.ball_ys
    assert loaded.num_valid_scenarios == env.num_valid_scenarios

    console = Console(record=True, width=140)
    print_kick_envelope_summary(loaded, console=console)
    assert "Kick Envelope & Inverse Mapper" in console.export_text()

    plots = save_kick_envelope_plots(loaded, tmp_path)
    assert {p.name for p in plots} == {"kick_envelope_workspace.png", "kick_envelope_mapping.png"}
    for p in plots:
        assert p.stat().st_size > 1000

    # Also test reanalyze_kick_results from a results.json payload
    results_json = tmp_path / "results.json"
    results_json.write_text(
        json.dumps(
            {
                "metadata": {"model_path": "amp_kick.onnx"},
                "scenarios": [
                    {
                        "group": s.scenario.group,
                        "ball_pos_rel": list(s.scenario.ball_pos_rel),
                        "kick_angle_deg": s.scenario.kick_angle_deg,
                        "kick_strength": s.scenario.kick_strength,
                        "survival_rate": s.survival_rate,
                        "kick_success_rate": s.kick_success_rate,
                        "mean_peak_ball_speed": s.mean_peak_ball_speed,
                        "mean_launch_angle_deg": s.mean_launch_angle_deg,
                        "mean_abs_angle_error_deg": s.mean_abs_angle_error_deg,
                        "mean_ball_displacement": s.mean_ball_displacement,
                        "mean_ball_rest_pos_rel": list(s.mean_ball_rest_pos_rel or (0.0, 0.0)),
                        "std_ball_rest_pos_m": s.std_ball_rest_pos_m,
                        "mean_ball_rest_displacement": s.mean_ball_rest_displacement,
                    }
                    for s in scenarios
                ],
            }
        ),
        encoding="utf-8",
    )
    re_dir = tmp_path / "reanalyzed"
    re_env, written = reanalyze_kick_results(results_json, re_dir)
    assert re_env.num_valid_scenarios == len(scenarios)
    assert {p.name for p in written} == {
        KICK_ENVELOPE_FILENAME,
        "kick_envelope_workspace.png",
        "kick_envelope_mapping.png",
    }


def test_measure_kick_range_envelope_preset_end_to_end(tmp_path: Path) -> None:
    """Run real headless MuJoCo measure_kick_range --preset envelope and verify KickEnvelope output."""
    out_dir = tmp_path / "kick_env_run"
    rc = kick_cli_main(
        [
            "--preset",
            "envelope",
            "--ball-x",
            "0.30,0.45",
            "--ball-y",
            "-0.10,0.10",
            "--angles",
            "-30,0,30",
            "--strengths",
            "2.0,4.5",
            "--settle-duration",
            "0.4",
            "--max-duration",
            "2.5",
            "--post-kick-duration",
            "0.4",
            "--workers",
            "2",
            "--output-dir",
            str(out_dir),
            "--quiet",
        ]
    )
    assert rc == 0
    env_path = out_dir / KICK_ENVELOPE_FILENAME
    assert env_path.is_file()
    assert (out_dir / "kick_envelope_workspace.png").is_file()
    assert (out_dir / "kick_envelope_mapping.png").is_file()

    env = KickEnvelope.load(env_path)
    assert env.num_total_scenarios == 2 * 2 * 3 * 2
    assert env.num_valid_scenarios > 0
    assert env.is_ball_kickable((0.375, 0.0))

    # Query a target inside the measured reachable range along 0 deg at the midpoint ball position
    rng = env.reachable_range((0.375, 0.0), 0.0)
    assert rng is not None
    mid_dist = 0.5 * (rng[0] + rng[1])
    cmd = env.map_kick((0.375 + mid_dist, 0.0), (0.375, 0.0), clamp=False)
    assert cmd is not None
    strength, angle_deg = cmd
    assert 2.0 <= strength <= 4.5
    assert -30.0 <= angle_deg <= 30.0
