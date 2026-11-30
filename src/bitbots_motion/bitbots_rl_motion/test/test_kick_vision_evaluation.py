"""Unit and end-to-end integration tests for full-system vision+IPM+ball-filter kick evaluation."""

from __future__ import annotations

import csv
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from bitbots_rl_motion.evaluation.kick_policy import load_kick_policy_config
from bitbots_rl_motion.evaluation.kick_simulator import KickStanceSnapshot
from bitbots_rl_motion.evaluation.kick_sweep import KickScenario, KickSweepConfig
from bitbots_rl_motion.evaluation.kick_vision_cli import main as kick_vision_cli_main
from bitbots_rl_motion.evaluation.kick_vision_reporting import (
    print_vision_kick_summary,
    save_vision_kick_csvs,
    save_vision_kick_json,
    save_vision_kick_plots,
)
from bitbots_rl_motion.evaluation.kick_vision_simulator import (
    HEAD_PITCH_LIMITS,
    HEAD_YAW_LIMITS,
    VisionKickRolloutResult,
    VisionStackConfig,
    _compute_head_angles_for_target,
    resolve_kid_field_xml_path,
)
from bitbots_rl_motion.evaluation.kick_vision_sweep import (
    VisionKickBenchmarkResult,
    VisionKickEvaluator,
    VisionKickScenarioSummary,
    aggregate_vision_kick_trials,
    evaluate_vision_kick_scenario,
    summarize_vision_kick_group,
)
from bitbots_rl_motion.evaluation.simulator import (
    FallCriteria,
    NoiseConfig,
    StanceSpec,
    resolve_robot_xml_path,
)
from bitbots_rl_motion.evaluation.state import (
    STATUS_FILENAME,
    ConflictingStatusError,
    KickStatusStore,
    KickVisionStatusStore,
    kick_base_parameters,
    kick_vision_base_parameters,
    load_status_file,
    vision_stack_config_from_dict,
    vision_stack_config_to_dict,
)
from rich.console import Console


def _make_dummy_snapshot() -> KickStanceSnapshot:
    return KickStanceSnapshot(
        qpos=np.zeros(36, dtype=np.float64),
        qvel=np.zeros(34, dtype=np.float64),
        ctrl=np.zeros(22, dtype=np.float64),
        stance_name="walkready",
        settle_duration=0.0,
        settle_walk_model=None,
        settled_robot_xy=(0.0, 0.0),
        settled_robot_yaw=0.0,
        settled_base_z=0.37,
        settled_tilt_deg=1.5,
    )


def _make_rollout(
    *,
    ball_pos_rel: tuple[float, float] = (0.35, 0.0),
    kick_angle_deg: float = 0.0,
    kick_strength: float = 4.0,
    survived: bool = True,
    ball_acquired: bool = True,
    ball_contacted: bool = True,
    kick_succeeded: bool = True,
    peak_ball_speed: float = 4.1,
    launch_angle_deg: float | None = 2.0,
    angle_error_deg: float | None = 2.0,
    vision_frames: int = 20,
    vision_detections: int = 19,
    ipm_projections: int = 19,
    pre_kick_error_m: float | None = 0.015,
    mean_ipm_error_m: float | None = 0.032,
    max_ipm_error_m: float | None = 0.075,
    mean_ipm_bias_x_m: float | None = -0.008,
    mean_ipm_bias_y_m: float | None = 0.012,
    mean_filter_error_m: float | None = 0.021,
    max_filter_error_m: float | None = 0.055,
    kick_abort_reason: str | None = None,
    ball_lost_during_kick: bool = False,
) -> VisionKickRolloutResult:
    return VisionKickRolloutResult(
        ball_pos_rel=ball_pos_rel,
        kick_angle_deg=kick_angle_deg,
        kick_strength=kick_strength,
        survived=survived,
        fall_reason=None if survived else "tilt",
        time_to_fall=None if survived else 0.9,
        ball_contacted=ball_contacted,
        kick_succeeded=kick_succeeded,
        time_to_contact=0.55 if ball_contacted else None,
        peak_ball_speed=peak_ball_speed,
        peak_ball_speed_3d=peak_ball_speed + 0.1,
        speed_error=(peak_ball_speed - kick_strength) if ball_contacted else None,
        launch_angle_deg=launch_angle_deg,
        angle_error_deg=angle_error_deg,
        ball_displacement=2.5 if kick_succeeded else 0.0,
        ball_end_pos_rel=(ball_pos_rel[0] + (2.5 if kick_succeeded else 0.0), ball_pos_rel[1]),
        max_ball_height=0.12 if kick_succeeded else 0.0765,
        max_tilt_deg=18.0 if survived else 62.0,
        min_base_z=0.33 if survived else 0.16,
        duration_sec=1.2,
        ball_acquired=ball_acquired,
        kick_abort_reason=kick_abort_reason,
        ball_lost_during_kick=ball_lost_during_kick,
        vision_frames=vision_frames,
        vision_detections=vision_detections,
        ipm_projections=ipm_projections,
        vision_detection_rate=vision_detections / vision_frames if vision_frames else 0.0,
        ipm_projection_rate=ipm_projections / vision_frames if vision_frames else 0.0,
        pre_kick_error_m=pre_kick_error_m,
        mean_ipm_error_m=mean_ipm_error_m,
        max_ipm_error_m=max_ipm_error_m,
        mean_ipm_bias_x_m=mean_ipm_bias_x_m,
        mean_ipm_bias_y_m=mean_ipm_bias_y_m,
        mean_filter_error_m=mean_filter_error_m,
        max_filter_error_m=max_filter_error_m,
    )


def test_vision_stack_config_validation_and_roundtrip() -> None:
    cfg = VisionStackConfig(
        ball_diameter=0.153,
        ball_conf_threshold=0.45,
        camera_period_steps=4,
        pre_kick_frames=6,
        head_mode="gt_track",
        head_yaw_rad=0.1,
        head_pitch_rad=0.9,
        head_max_speed_rad_s=2.5,
        abort_on_ball_loss=False,
        robot_spawn_pose=(0.5, -0.25, 0.2),
    )
    raw = vision_stack_config_to_dict(cfg)
    restored = vision_stack_config_from_dict(raw)
    assert restored.ball_diameter == pytest.approx(0.153)
    assert restored.ball_conf_threshold == pytest.approx(0.45)
    assert restored.camera_period_steps == 4
    assert restored.pre_kick_frames == 6
    assert restored.head_mode == "gt_track"
    assert restored.head_yaw_rad == pytest.approx(0.1)
    assert restored.head_pitch_rad == pytest.approx(0.9)
    assert restored.abort_on_ball_loss is False
    assert restored.robot_spawn_pose == pytest.approx((0.5, -0.25, 0.2))

    with pytest.raises(ValueError):
        VisionStackConfig(camera_period_steps=0)
    with pytest.raises(ValueError):
        VisionStackConfig(pre_kick_frames=0)
    with pytest.raises(ValueError):
        VisionStackConfig(ball_diameter=-0.1)
    with pytest.raises(ValueError):
        VisionStackConfig(ball_conf_threshold=1.5)
    with pytest.raises(ValueError):
        VisionStackConfig(head_max_speed_rad_s=0.0)


def test_compute_head_angles_for_target() -> None:
    cam_pos = np.array([0.0, 0.0, 0.6], dtype=np.float64)
    torso_pos = np.array([0.0, 0.0, 0.4], dtype=np.float64)
    torso_rot = np.eye(3, dtype=np.float64)

    # Straight ahead and down: yaw == 0, pitch > 0 (~45 deg)
    yaw_fwd, pitch_fwd = _compute_head_angles_for_target(cam_pos, torso_pos, torso_rot, np.array([0.5, 0.0, 0.1]))
    assert yaw_fwd == pytest.approx(0.0, abs=1e-6)
    assert pitch_fwd == pytest.approx(math.pi / 4.0, abs=1e-6)

    # Ball to robot's left (+y): positive yaw
    yaw_left, _ = _compute_head_angles_for_target(cam_pos, torso_pos, torso_rot, np.array([0.4, 0.4, 0.1]))
    assert yaw_left == pytest.approx(math.pi / 4.0, abs=1e-6)

    # Ball behind/extreme right: clamped to joint limits
    yaw_ext, pitch_ext = _compute_head_angles_for_target(cam_pos, torso_pos, torso_rot, np.array([-0.1, -1.0, -5.0]))
    assert HEAD_YAW_LIMITS[0] <= yaw_ext <= HEAD_YAW_LIMITS[1]
    assert HEAD_PITCH_LIMITS[0] <= pitch_ext <= HEAD_PITCH_LIMITS[1]


def test_aggregate_and_summarize_vision_kick_trials() -> None:
    class _FakeVisionSim:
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
        ) -> VisionKickRolloutResult:
            self._calls += 1
            if self._calls == 1:
                return _make_rollout(
                    ball_pos_rel=ball_pos_rel,
                    kick_angle_deg=kick_angle_deg,
                    kick_strength=kick_strength,
                    mean_ipm_error_m=0.02,
                    max_ipm_error_m=0.04,
                    mean_ipm_bias_x_m=0.01,
                    mean_ipm_bias_y_m=-0.01,
                    mean_filter_error_m=0.015,
                    max_filter_error_m=0.03,
                )
            return _make_rollout(
                ball_pos_rel=ball_pos_rel,
                kick_angle_deg=kick_angle_deg,
                kick_strength=kick_strength,
                ball_acquired=False,
                ball_contacted=False,
                kick_succeeded=False,
                peak_ball_speed=0.0,
                launch_angle_deg=None,
                angle_error_deg=None,
                vision_detections=0,
                ipm_projections=0,
                pre_kick_error_m=None,
                mean_ipm_error_m=None,
                max_ipm_error_m=None,
                mean_ipm_bias_x_m=None,
                mean_ipm_bias_y_m=None,
                mean_filter_error_m=None,
                max_filter_error_m=None,
                kick_abort_reason="ball_not_acquired",
            )

    fake = _FakeVisionSim()
    assert isinstance(fake, VisionKickEvaluator)
    sc = KickScenario("ball_position", (0.4, 0.0), 0.0, 4.0)
    summary = evaluate_vision_kick_scenario(fake, _make_dummy_snapshot(), sc, KickSweepConfig(trials_per_scenario=2))
    assert summary.num_trials == 2
    assert summary.acquisition_rate == pytest.approx(0.5)
    assert summary.kick_success_rate == pytest.approx(0.5)
    assert summary.abort_reasons == ("ball_not_acquired",)
    assert summary.mean_ipm_error_m == pytest.approx(0.02)
    assert summary.max_ipm_error_m == pytest.approx(0.04)
    assert summary.mean_filter_error_m == pytest.approx(0.015)

    grp = summarize_vision_kick_group("ball_position", [summary])
    assert grp.num_scenarios == 1
    assert grp.acquisition_rate == pytest.approx(0.5)
    assert grp.mean_ipm_error_m == pytest.approx(0.02)
    assert grp.mean_ipm_bias_x_m == pytest.approx(0.01)


def test_kick_vision_status_store_resume_conflict_and_extend(tmp_path: Path) -> None:
    kick_cfg = load_kick_policy_config()
    robot_xml = resolve_robot_xml_path()
    world_xml = resolve_kid_field_xml_path()
    stance = StanceSpec(name="walkready", settle_duration=0.0)
    fc = FallCriteria()
    nc = NoiseConfig()
    sw = KickSweepConfig(trials_per_scenario=1)
    vc = VisionStackConfig(head_mode="track_ball")

    bp = kick_vision_base_parameters(
        kick_config=kick_cfg,
        robot_xml_path=robot_xml,
        world_xml_path=world_xml,
        vision_config=vc,
        stance=stance,
        settle_walk_config=None,
        fall_criteria=fc,
        noise_config=nc,
        sweep_config=sw,
    )
    sc1 = KickScenario("kick_angle", (0.35, 0.0), 0.0, 4.0)
    sc2 = KickScenario("kick_angle", (0.35, 0.0), 30.0, 4.0)
    sc3 = KickScenario("kick_angle", (0.35, 0.0), -30.0, 4.0)

    store = KickVisionStatusStore(tmp_path, bp, [sc1, sc2])
    raw = load_status_file(tmp_path)
    assert raw["kind"] == "kick_vision"
    assert len(store.pending_unique_scenarios) == 2

    s1 = aggregate_vision_kick_trials(sc1, [_make_rollout(kick_angle_deg=0.0)])
    store.record_stance_summary(0.37, 1.5, None)
    store.record_scenario_summary(s1, elapsed_wall_sec=2.1)

    # Re-open with same base params + an added scenario: sc1 must stay completed, sc2 & sc3 pending.
    store2 = KickVisionStatusStore(tmp_path, bp, [sc1, sc2, sc3])
    assert [s.kick_angle_deg for s in store2.pending_unique_scenarios] == [30.0, -30.0]
    assert len(store2.ordered_completed_summaries) == 1

    # Conflicting vision_config (different head_mode) must be refused.
    bp_conflict = kick_vision_base_parameters(
        kick_config=kick_cfg,
        robot_xml_path=robot_xml,
        world_xml_path=world_xml,
        vision_config=VisionStackConfig(head_mode="fixed"),
        stance=stance,
        settle_walk_config=None,
        fall_criteria=fc,
        noise_config=nc,
        sweep_config=sw,
    )
    with pytest.raises(ConflictingStatusError):
        KickVisionStatusStore(tmp_path, bp_conflict, [sc1])

    # Ground-truth KickStatusStore targeting a kick_vision folder must also be refused.
    bp_gt = kick_base_parameters(
        kick_config=kick_cfg,
        robot_xml_path=robot_xml,
        stance=stance,
        settle_walk_config=None,
        fall_criteria=fc,
        noise_config=nc,
        sweep_config=sw,
    )
    with pytest.raises(ConflictingStatusError):
        KickStatusStore(tmp_path, bp_gt, [sc1])


def test_vision_kick_reporting_json_csv_and_plots(tmp_path: Path) -> None:
    kick_cfg = load_kick_policy_config()
    summaries: list[VisionKickScenarioSummary] = []

    # 2x2 ball grid
    for bx in (0.30, 0.50):
        for by in (-0.15, 0.15):
            sc = KickScenario("ball_position", (bx, by), 0.0, 4.0)
            summaries.append(
                aggregate_vision_kick_trials(
                    sc,
                    [_make_rollout(ball_pos_rel=(bx, by), mean_ipm_error_m=0.02 + 0.04 * bx, mean_ipm_bias_x_m=0.01)],
                )
            )
    # 3 angles
    for ang in (-30.0, 0.0, 30.0):
        sc = KickScenario("kick_angle", (0.35, 0.0), ang, 4.0)
        summaries.append(
            aggregate_vision_kick_trials(sc, [_make_rollout(kick_angle_deg=ang, launch_angle_deg=ang + 3.0)])
        )
    # 3 strengths
    for st in (2.0, 4.0, 6.0):
        sc = KickScenario("kick_strength", (0.35, 0.0), 0.0, st)
        summaries.append(aggregate_vision_kick_trials(sc, [_make_rollout(kick_strength=st, peak_ball_speed=st * 0.95)]))

    groups = tuple(
        summarize_vision_kick_group(g, [s for s in summaries if s.scenario.group == g])
        for g in ("ball_position", "kick_angle", "kick_strength")
    )
    result = VisionKickBenchmarkResult(
        kick_config=kick_cfg,
        robot_xml_path=resolve_robot_xml_path(),
        world_xml_path=resolve_kid_field_xml_path(),
        vision_config=VisionStackConfig(),
        stance=StanceSpec(name="walkready", settle_duration=0.0),
        settle_walk_model=None,
        settled_base_z=0.37,
        settled_tilt_deg=1.5,
        fall_criteria=FallCriteria(),
        noise_config=NoiseConfig(),
        sweep_config=KickSweepConfig(),
        scenarios=tuple(summaries),
        group_summaries=groups,
        overall_summary=summarize_vision_kick_group("overall", summaries),
        elapsed_wall_sec=12.5,
    )

    console = Console(record=True, width=160)
    print_vision_kick_summary(result, console=console)
    rendered = console.export_text()
    assert "Full-System RL Kick Evaluation" in rendered
    assert "IPM Err" in rendered

    json_path = save_vision_kick_json(result, tmp_path / "results.json")
    payload = json.loads(json_path.read_text(encoding="utf-8"))
    assert payload["metadata"]["kind"] == "kick_vision"
    assert len(payload["scenarios"]) == 10
    assert "mean_ipm_error_m" in payload["scenarios"][0]

    summary_csv, scenarios_csv = save_vision_kick_csvs(result, tmp_path)
    with open(summary_csv, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 4  # 3 groups + overall
    assert "mean_ipm_error_m" in rows[0]

    with open(scenarios_csv, encoding="utf-8") as f:
        sc_rows = list(csv.DictReader(f))
    assert len(sc_rows) == 10
    assert "mean_filter_error_m" in sc_rows[0]

    plots = save_vision_kick_plots(result, tmp_path)
    plot_names = {p.name for p in plots}
    assert plot_names == {
        "ball_position_heatmap.png",
        "vision_ipm_error_map.png",
        "kick_angle_accuracy.png",
        "kick_strength_curve.png",
        "vision_error_vs_kick_accuracy.png",
    }
    for p in plots:
        assert p.stat().st_size > 1000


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
def test_cli_end_to_end_live_vision_and_resume(tmp_path: Path) -> None:
    """Run the real measure_kick_system CLI through bitbots_vision + soccer_ipm + bitbots_ball_filter and test resume."""
    out_dir = tmp_path / "kick_system_run"
    # Invoke in a fresh Python process (matching `ros2 run bitbots_rl_motion measure_kick_system`) so rclpy loads
    # the configured RMW cleanly rather than inheriting an earlier test's RMW in the pytest process.
    proc = subprocess.run(
        [
            sys.executable,
            "-m",
            "bitbots_rl_motion.evaluation.kick_vision_cli",
            "--preset",
            "angles",
            "--angles",
            "0,20",
            "--settle-duration",
            "0.4",
            "--max-duration",
            "2.5",
            "--post-kick-duration",
            "0.4",
            "--output-dir",
            str(out_dir),
            "--quiet",
        ],
        capture_output=True,
        text=True,
        timeout=90.0,
        check=False,
    )
    assert proc.returncode == 0, f"CLI failed (rc={proc.returncode}):\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
    assert (out_dir / STATUS_FILENAME).is_file()
    assert (out_dir / "results.json").is_file()
    assert (out_dir / "summary.csv").is_file()
    assert (out_dir / "scenarios.csv").is_file()
    assert (out_dir / "vision_error_vs_kick_accuracy.png").is_file()

    status = load_status_file(out_dir)
    assert status["kind"] == "kick_vision"
    assert status["state"] == "completed"
    assert status["completed_unique_count"] == 2

    res = json.loads((out_dir / "results.json").read_text(encoding="utf-8"))
    assert len(res["scenarios"]) == 2
    for sc in res["scenarios"]:
        assert sc["acquisition_rate"] == pytest.approx(1.0)
        assert sc["mean_vision_detection_rate"] > 0.5
        assert sc["mean_ipm_error_m"] is not None
        assert sc["mean_filter_error_m"] is not None
        assert sc["kick_succeeded"] is True

    # Resume with no new scenarios should succeed immediately in-process without launching ROS 2.
    rc_resume = kick_vision_cli_main(["--resume", str(out_dir), "--quiet"])
    assert rc_resume == 0

    # Resume with a conflicting head_mode must fail with exit code 2.
    rc_conflict = kick_vision_cli_main(["--resume", str(out_dir), "--head-mode", "fixed", "--quiet"])
    assert rc_conflict == 2
