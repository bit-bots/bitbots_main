"""Unit and integration tests for random off-grid KickEnvelope probing and headless-to-vision transferability."""

from __future__ import annotations

import io
import json
import math
import subprocess
import sys
from pathlib import Path

import pytest
from bitbots_rl_motion.evaluation.kick_envelope import (
    KICK_ENVELOPE_FILENAME,
    KickEnvelope,
    KickValidityCriteria,
)
from bitbots_rl_motion.evaluation.kick_policy import load_kick_policy_config
from bitbots_rl_motion.evaluation.kick_probe import (
    KickProbeEvaluationResult,
    KickProbeOutcome,
    KickProbeSpec,
    aggregate_probe_rollouts,
    compare_headless_vs_vision_probes,
    sample_random_kick_probes,
    summarize_probe_outcomes,
)
from bitbots_rl_motion.evaluation.kick_probe_cli import main as kick_probe_cli_main
from bitbots_rl_motion.evaluation.kick_probe_reporting import (
    print_probe_summary,
    print_transfer_comparison,
    save_probe_csv,
    save_probe_json,
    save_probe_plots,
    save_transfer_json,
)
from bitbots_rl_motion.evaluation.kick_simulator import KickRolloutResult
from bitbots_rl_motion.evaluation.kick_vision_simulator import VisionKickRolloutResult
from bitbots_rl_motion.evaluation.simulator import StanceSpec
from rich.console import Console


def _make_synthetic_envelope(
    *,
    ball_xs: tuple[float, ...] = (0.30, 0.45),
    ball_ys: tuple[float, ...] = (-0.08, 0.08),
    angles: tuple[float, ...] = (-60.0, -30.0, 0.0, 30.0, 60.0),
    strengths: tuple[float, ...] = (1.5, 3.0, 4.5, 6.0),
    metadata: dict[str, object] | None = None,
) -> KickEnvelope:
    scenarios = []
    for bx in ball_xs:
        for by in ball_ys:
            for ang in angles:
                for st in strengths:
                    dist = 0.5 + 1.4 * st
                    rad = math.radians(ang + 4.0)  # small systematic bias
                    rx = bx + dist * math.cos(rad)
                    ry = by + dist * math.sin(rad)
                    scenarios.append(
                        {
                            "group": "kick_envelope",
                            "ball_pos_rel": [bx, by],
                            "kick_angle_deg": ang,
                            "kick_strength": st,
                            "survival_rate": 1.0,
                            "kick_success_rate": 1.0,
                            "mean_ball_rest_pos_rel": [rx, ry],
                            "mean_ball_rest_displacement": dist,
                            "std_ball_rest_pos_m": 0.12,
                            "mean_peak_ball_speed": st,
                            "mean_launch_angle_deg": ang + 4.0,
                        }
                    )
    return KickEnvelope.from_scenarios(
        scenarios,
        criteria=KickValidityCriteria(),
        metadata=metadata or {},
    )


def _make_headless_rollout(
    probe: KickProbeSpec,
    rest_xy: tuple[float, float],
    *,
    survived: bool = True,
    kick_succeeded: bool = True,
    fall_reason: str | None = None,
) -> KickRolloutResult:
    bx, by = probe.ball_pos_rel
    disp = math.hypot(rest_xy[0] - bx, rest_xy[1] - by)
    return KickRolloutResult(
        ball_pos_rel=probe.ball_pos_rel,
        kick_angle_deg=probe.gt_cmd_angle_deg,
        kick_strength=probe.gt_cmd_strength,
        survived=survived,
        fall_reason=fall_reason,
        time_to_fall=None if survived else 0.7,
        ball_contacted=kick_succeeded,
        kick_succeeded=kick_succeeded,
        time_to_contact=0.45 if kick_succeeded else None,
        peak_ball_speed=probe.gt_cmd_strength if kick_succeeded else 0.0,
        peak_ball_speed_3d=probe.gt_cmd_strength if kick_succeeded else 0.0,
        speed_error=0.0 if kick_succeeded else None,
        launch_angle_deg=probe.target_direction_deg if kick_succeeded else None,
        angle_error_deg=0.0 if kick_succeeded else None,
        ball_displacement=disp,
        ball_end_pos_rel=rest_xy,
        max_ball_height=0.08,
        max_tilt_deg=12.0,
        min_base_z=0.35,
        duration_sec=1.5,
        ball_rest_pos_rel=rest_xy,
        ball_rest_displacement=disp,
    )


def _make_vision_rollout(
    probe: KickProbeSpec,
    rest_xy: tuple[float, float],
    *,
    cmd_strength: float | None = None,
    cmd_angle_deg: float | None = None,
    survived: bool = True,
    ball_acquired: bool = True,
    kick_succeeded: bool = True,
    pre_kick_error_m: float | None = 0.025,
    mean_ipm_error_m: float | None = 0.030,
    mean_filter_error_m: float | None = 0.020,
    kick_abort_reason: str | None = None,
) -> VisionKickRolloutResult:
    bx, by = probe.ball_pos_rel
    disp = math.hypot(rest_xy[0] - bx, rest_xy[1] - by)
    return VisionKickRolloutResult(
        ball_pos_rel=probe.ball_pos_rel,
        kick_angle_deg=probe.gt_cmd_angle_deg if cmd_angle_deg is None else cmd_angle_deg,
        kick_strength=probe.gt_cmd_strength if cmd_strength is None else cmd_strength,
        survived=survived,
        fall_reason=None if survived else "tilt",
        time_to_fall=None if survived else 0.7,
        ball_contacted=kick_succeeded,
        kick_succeeded=kick_succeeded,
        time_to_contact=0.45 if kick_succeeded else None,
        peak_ball_speed=probe.gt_cmd_strength if kick_succeeded else 0.0,
        peak_ball_speed_3d=probe.gt_cmd_strength if kick_succeeded else 0.0,
        speed_error=0.0 if kick_succeeded else None,
        launch_angle_deg=probe.target_direction_deg if kick_succeeded else None,
        angle_error_deg=0.0 if kick_succeeded else None,
        ball_displacement=disp,
        ball_end_pos_rel=rest_xy,
        max_ball_height=0.08,
        max_tilt_deg=14.0,
        min_base_z=0.34,
        duration_sec=1.5,
        ball_acquired=ball_acquired,
        kick_abort_reason=kick_abort_reason,
        ball_lost_during_kick=False,
        vision_frames=12,
        vision_detections=11 if ball_acquired else 0,
        ipm_projections=11 if ball_acquired else 0,
        vision_detection_rate=(11.0 / 12.0) if ball_acquired else 0.0,
        ipm_projection_rate=(11.0 / 12.0) if ball_acquired else 0.0,
        pre_kick_error_m=pre_kick_error_m,
        mean_ipm_error_m=mean_ipm_error_m,
        max_ipm_error_m=None if mean_ipm_error_m is None else mean_ipm_error_m * 1.5,
        mean_ipm_bias_x_m=0.01 if mean_ipm_error_m is not None else None,
        mean_ipm_bias_y_m=-0.01 if mean_ipm_error_m is not None else None,
        mean_filter_error_m=mean_filter_error_m,
        max_filter_error_m=None if mean_filter_error_m is None else mean_filter_error_m * 1.4,
        ball_rest_pos_rel=rest_xy,
        ball_rest_displacement=disp,
        perceived_ball_xy=(bx + 0.015, by - 0.01) if ball_acquired else None,
    )


def test_sample_random_kick_probes_polar_and_area_and_filters() -> None:
    env = _make_synthetic_envelope()

    p_polar_1 = sample_random_kick_probes(env, 20, seed=123, sampling="uniform_polar", max_distance_m=7.5)
    p_polar_2 = sample_random_kick_probes(env, 20, seed=123, sampling="uniform_polar", max_distance_m=7.5)
    p_polar_3 = sample_random_kick_probes(env, 20, seed=456, sampling="uniform_polar", max_distance_m=7.5)

    assert p_polar_1 == p_polar_2
    assert p_polar_1 != p_polar_3
    assert len(p_polar_1) == 20
    for idx, probe in enumerate(p_polar_1):
        assert probe.probe_id == idx
        assert probe.target_distance_m <= 7.5 + 1e-6
        q = env.query(probe.target_pos_rel, probe.ball_pos_rel, clamp=False)
        assert q.in_envelope is True
        assert q.kick_strength == pytest.approx(probe.gt_cmd_strength)
        assert q.kick_angle_deg == pytest.approx(probe.gt_cmd_angle_deg)

    p_area = sample_random_kick_probes(
        env,
        15,
        seed=7,
        sampling="uniform_area",
        min_distance_m=3.0,
        max_distance_m=6.5,
        max_target_angle_deg=35.0,
        ball_x_range=(0.32, 0.42),
        ball_y_range=(-0.05, 0.05),
    )
    assert len(p_area) == 15
    for probe in p_area:
        assert 3.0 - 1e-6 <= probe.target_distance_m <= 6.5 + 1e-6
        assert abs(probe.target_direction_deg) <= 35.0 + 1e-5
        assert 0.32 <= probe.ball_pos_rel[0] <= 0.42
        assert -0.05 <= probe.ball_pos_rel[1] <= 0.05
        assert env.query(probe.target_pos_rel, probe.ball_pos_rel, clamp=False).in_envelope

    empty_env = KickEnvelope(
        criteria=KickValidityCriteria(), ball_xs=[], ball_ys=[], angles_deg=[], strengths=[], slices=[]
    )
    with pytest.raises(ValueError, match="empty"):
        sample_random_kick_probes(empty_env, 5)
    with pytest.raises(ValueError, match="does not intersect"):
        sample_random_kick_probes(env, 5, ball_x_range=(1.0, 2.0))


def test_aggregate_summarize_and_transfer_comparison() -> None:
    p_short = KickProbeSpec(0, (0.35, 0.0), (1.85, 0.0), 1.5, 0.0, 1.5, 0.0, 0.1)
    p_mid = KickProbeSpec(1, (0.35, 0.0), (4.35, 0.0), 4.0, 0.0, 3.0, 0.0, 0.2)
    p_long = KickProbeSpec(2, (0.35, 0.0), (7.35, 0.0), 7.0, 0.0, 5.0, 0.0, 0.3)

    # Headless: small overshoot + lateral offset
    h0 = aggregate_probe_rollouts(p_short, "headless", [_make_headless_rollout(p_short, (1.95, 0.10))])
    assert h0.mean_longitudinal_error_m == pytest.approx(0.10)
    assert h0.mean_lateral_error_m == pytest.approx(0.10)
    assert h0.mean_landing_error_m == pytest.approx(math.hypot(0.10, 0.10))
    assert h0.acquisition_rate is None

    h1 = aggregate_probe_rollouts(p_mid, "headless", [_make_headless_rollout(p_mid, (4.55, -0.20))])
    h2 = aggregate_probe_rollouts(p_long, "headless", [_make_headless_rollout(p_long, (7.05, 0.40))])

    # Vision: slightly larger errors on p0 & p1, abort on p2
    v0 = aggregate_probe_rollouts(
        p_short, "vision", [_make_vision_rollout(p_short, (2.05, 0.15), pre_kick_error_m=0.02)]
    )
    v1 = aggregate_probe_rollouts(p_mid, "vision", [_make_vision_rollout(p_mid, (4.85, -0.30), pre_kick_error_m=0.04)])
    v2 = aggregate_probe_rollouts(
        p_long,
        "vision",
        [
            _make_vision_rollout(
                p_long,
                (0.35, 0.0),
                ball_acquired=True,
                kick_succeeded=False,
                kick_abort_reason="command_out_of_envelope",
            )
        ],
    )
    assert v2.executed_cmd_strength is None
    assert v2.abort_reasons == ("command_out_of_envelope",)
    assert v2.mean_landing_error_m is None

    h_overall, h_bands = summarize_probe_outcomes([h0, h1, h2])
    v_overall, v_bands = summarize_probe_outcomes([v0, v1, v2])
    assert [b.label for b in h_bands] == ["<2m", "2-5m", "5-9m"]
    assert h_overall.num_succeeded_probes == 3
    assert v_overall.num_succeeded_probes == 2
    assert v_overall.kick_success_rate == pytest.approx(2.0 / 3.0)

    stance = StanceSpec(name="walkready", settle_duration=0.0)
    h_res = KickProbeEvaluationResult(
        backend="headless",
        envelope_path=None,
        policy_type="piplus_amp_kick_node",
        model_path=Path("model.onnx"),
        config_path=Path("cfg.yaml"),
        stance=stance,
        settle_walk_model=None,
        settled_base_z=0.37,
        settled_tilt_deg=1.0,
        command_from_perceived_ball=False,
        trials_per_probe=1,
        seed=0,
        sampling="uniform_polar",
        outcomes=(h0, h1, h2),
        overall=h_overall,
        distance_bands=h_bands,
        elapsed_wall_sec=1.2,
    )
    v_res = KickProbeEvaluationResult(
        backend="vision",
        envelope_path=None,
        policy_type="piplus_amp_kick_node",
        model_path=Path("model.onnx"),
        config_path=Path("cfg.yaml"),
        stance=stance,
        settle_walk_model=None,
        settled_base_z=0.37,
        settled_tilt_deg=1.0,
        command_from_perceived_ball=True,
        trials_per_probe=1,
        seed=0,
        sampling="uniform_polar",
        outcomes=(v0, v1, v2),
        overall=v_overall,
        distance_bands=v_bands,
        elapsed_wall_sec=5.5,
    )

    comp = compare_headless_vs_vision_probes(h_res, v_res)
    assert comp.num_paired_both_succeeded == 2
    assert comp.mean_paired_error_diff_m is not None and comp.mean_paired_error_diff_m > 0.0
    assert comp.mean_paired_rest_pos_shift_m is not None and comp.mean_paired_rest_pos_shift_m > 0.0
    assert comp.delta_kick_success_rate == pytest.approx(-1.0 / 3.0)


def test_probe_reporting_json_csv_and_plots(tmp_path: Path) -> None:
    p0 = KickProbeSpec(0, (0.35, 0.0), (2.35, 0.0), 2.0, 0.0, 2.0, 0.0, 0.1)
    p1 = KickProbeSpec(1, (0.35, 0.05), (5.35, 1.05), 5.1, 11.3, 4.0, 10.0, 0.2)
    h_outcomes: list[KickProbeOutcome] = [
        aggregate_probe_rollouts(p0, "headless", [_make_headless_rollout(p0, (2.45, 0.05))]),
        aggregate_probe_rollouts(p1, "headless", [_make_headless_rollout(p1, (5.10, 1.25))]),
    ]
    v_outcomes: list[KickProbeOutcome] = [
        aggregate_probe_rollouts(p0, "vision", [_make_vision_rollout(p0, (2.55, -0.10))]),
        aggregate_probe_rollouts(p1, "vision", [_make_vision_rollout(p1, (4.90, 1.40))]),
    ]
    h_ov, h_bd = summarize_probe_outcomes(h_outcomes)
    v_ov, v_bd = summarize_probe_outcomes(v_outcomes)
    stance = StanceSpec(name="walkready", settle_duration=0.0)

    h_res = KickProbeEvaluationResult(
        backend="headless",
        envelope_path=tmp_path / KICK_ENVELOPE_FILENAME,
        policy_type="piplus_amp_kick_node",
        model_path=Path("model.onnx"),
        config_path=Path("cfg.yaml"),
        stance=stance,
        settle_walk_model=None,
        settled_base_z=0.37,
        settled_tilt_deg=1.0,
        command_from_perceived_ball=False,
        trials_per_probe=1,
        seed=0,
        sampling="uniform_polar",
        outcomes=tuple(h_outcomes),
        overall=h_ov,
        distance_bands=h_bd,
        elapsed_wall_sec=0.5,
    )
    v_res = KickProbeEvaluationResult(
        backend="vision",
        envelope_path=tmp_path / KICK_ENVELOPE_FILENAME,
        policy_type="piplus_amp_kick_node",
        model_path=Path("model.onnx"),
        config_path=Path("cfg.yaml"),
        stance=stance,
        settle_walk_model=None,
        settled_base_z=0.37,
        settled_tilt_deg=1.0,
        command_from_perceived_ball=True,
        trials_per_probe=1,
        seed=0,
        sampling="uniform_polar",
        outcomes=tuple(v_outcomes),
        overall=v_ov,
        distance_bands=v_bd,
        elapsed_wall_sec=3.0,
    )
    comp = compare_headless_vs_vision_probes(h_res, v_res)

    buf = io.StringIO()
    con = Console(file=buf, force_terminal=False, width=140)
    print_probe_summary(h_res, console=con)
    print_probe_summary(v_res, console=con)
    print_transfer_comparison(comp, console=con)
    out_text = buf.getvalue()
    assert "Headless" in out_text
    assert "Vision Stack" in out_text
    assert "Transferability" in out_text

    hj = save_probe_json(h_res, tmp_path / "h.json")
    hc = save_probe_csv(h_res, tmp_path / "h.csv")
    tj = save_transfer_json(comp, tmp_path / "transfer.json")
    assert json.loads(hj.read_text(encoding="utf-8"))["overall"]["num_probes"] == 2
    assert len(hc.read_text(encoding="utf-8").strip().splitlines()) == 3
    assert json.loads(tj.read_text(encoding="utf-8"))["summary"]["num_paired_both_succeeded"] == 2

    plots = save_probe_plots(h_res, tmp_path / "plots", comparison=comp)
    assert {p.name for p in plots} == {
        "probe_error_vectors.png",
        "probe_error_distributions.png",
        "probe_transfer_comparison.png",
    }
    for p in plots:
        assert p.is_file() and p.stat().st_size > 1000


def test_cli_headless_end_to_end(tmp_path: Path) -> None:
    kick_cfg = load_kick_policy_config()
    env = _make_synthetic_envelope(
        ball_xs=(0.32, 0.42),
        ball_ys=(-0.05, 0.05),
        angles=(-30.0, 0.0, 30.0),
        strengths=(2.5, 4.0),
        metadata={
            "policy_type": kick_cfg.policy_type,
            "config_path": str(kick_cfg.config_path),
            "model_path": str(kick_cfg.model_path),
            "stance": "walkready",
        },
    )
    env_path = tmp_path / KICK_ENVELOPE_FILENAME
    env.save(env_path)

    out_dir = tmp_path / "probe_headless"
    rc = kick_probe_cli_main(
        [
            str(env_path),
            "--backend",
            "headless",
            "-n",
            "3",
            "--seed",
            "11",
            "--settle-duration",
            "0.2",
            "--max-duration",
            "2.5",
            "--post-kick-duration",
            "0.4",
            "-o",
            str(out_dir),
            "--quiet",
        ]
    )
    assert rc == 0
    assert (out_dir / "probe_results_headless.json").is_file()
    assert (out_dir / "probes_headless.csv").is_file()
    assert (out_dir / "probe_error_vectors.png").is_file()
    assert (out_dir / "probe_error_distributions.png").is_file()

    payload = json.loads((out_dir / "probe_results_headless.json").read_text(encoding="utf-8"))
    assert len(payload["outcomes"]) == 3
    assert payload["overall"]["num_probes"] == 3


def _perception_stack_available() -> bool:
    try:
        from ament_index_python.packages import get_package_share_directory

        for pkg in (
            "bitbots_vision",
            "soccer_ipm",
            "bitbots_ball_filter",
            "humanoid_base_footprint",
            "bitbots_odometry",
        ):
            get_package_share_directory(pkg)
        return True
    except Exception:
        return False


@pytest.mark.skipif(not _perception_stack_available(), reason="Full ROS 2 perception stack not installed.")
def test_cli_both_backends_live_vision_transfer(tmp_path: Path) -> None:
    """Run paired headless + live vision stack probes in a fresh subprocess to test transferability CLI end-to-end."""
    kick_cfg = load_kick_policy_config()
    env = _make_synthetic_envelope(
        ball_xs=(0.33, 0.42),
        ball_ys=(-0.05, 0.05),
        angles=(-25.0, 0.0, 25.0),
        strengths=(2.5, 4.0),
        metadata={
            "policy_type": kick_cfg.policy_type,
            "config_path": str(kick_cfg.config_path),
            "model_path": str(kick_cfg.model_path),
            "stance": "walkready",
        },
    )
    env_path = tmp_path / KICK_ENVELOPE_FILENAME
    env.save(env_path)

    out_dir = tmp_path / "probe_transfer"
    proc = subprocess.run(
        [
            sys.executable,
            "-m",
            "bitbots_rl_motion.evaluation.kick_probe_cli",
            str(env_path),
            "--backend",
            "both",
            "-n",
            "2",
            "--seed",
            "5",
            "--settle-duration",
            "0.2",
            "--max-duration",
            "2.5",
            "--post-kick-duration",
            "0.4",
            "-o",
            str(out_dir),
            "--quiet",
        ],
        capture_output=True,
        text=True,
        timeout=90.0,
        check=False,
    )
    assert proc.returncode == 0, f"CLI failed (rc={proc.returncode}):\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
    assert (out_dir / "probe_results_headless.json").is_file()
    assert (out_dir / "probe_results_vision.json").is_file()
    assert (out_dir / "probes_headless.csv").is_file()
    assert (out_dir / "probes_vision.csv").is_file()
    assert (out_dir / "transfer_comparison.json").is_file()
    assert (out_dir / "probe_error_vectors.png").is_file()
    assert (out_dir / "probe_error_distributions.png").is_file()
    assert (out_dir / "probe_transfer_comparison.png").is_file()

    vis_data = json.loads((out_dir / "probe_results_vision.json").read_text(encoding="utf-8"))
    assert vis_data["metadata"]["command_from_perceived_ball"] is True
    assert vis_data["overall"]["acquisition_rate"] == pytest.approx(1.0)
    assert len(vis_data["outcomes"]) == 2
    transfer_data = json.loads((out_dir / "transfer_comparison.json").read_text(encoding="utf-8"))
    assert transfer_data["summary"]["num_probes"] == 2
